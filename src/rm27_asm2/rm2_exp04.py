"""Registered R-M2 ``rm2-exp04`` drift-controlled PPO trainer.

The trainer starts from the preserved ``rm2-exp03b`` BC actor, keeps a frozen
copy of that actor as a bounded Gaussian-KL anchor, and changes only the
training-state distribution for large overturns.  The live MuJoCo evaluator
selects the winner after training.  No adopted checkpoint is written.
"""

from __future__ import annotations

import argparse
import csv
import hashlib
import json
import math
from pathlib import Path
import time

import numpy as np
import torch

from simpleflight_lab.ppo import log_prob

from .asset import ROOT
from .flight import FlightProfile, load_profile
from .flight_isaac import rotation_matrix
from .recovery_v2 import INTERFACE_VERSION, preflight_v2
from .recurrent_full_task import HIDDEN, HORIZON_STEPS, RecurrentActor, RecurrentPPO, Settings
from .rm2_training import RecoveryV2Env, actor_checkpoint_state, evaluate_pre_reset_bootstrap, plain


EXP_ID = "rm2-exp04"
SEED = 20261208
RATE_LIMIT_RAD_S = 15.0
BC_CHECKPOINT = ROOT / ".agents/runs/recovery-local-20261130/rm2_training/rm2-exp03b/candidate_v2_bc.pt"
BC_CHECKPOINT_SHA256 = "c8cb9da852da828ad48feebee3977763cac43b8ad5d33012a052d11a1efdf214"
FROZEN_ACTOR_SHA256 = "da3456c8159c53e2998bffe08b8844eb55bf00bf235f1643ee12dbe28e2d591b"
CAD_SUPPORT = ROOT / ".agents/runs/recovery-local-20261130/cad-support.npz"
OUTPUT = ROOT / ".agents/runs/recovery-local-20261130/rm2_training/rm2-exp04"


def digest(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


class Exp04Env(RecoveryV2Env):
    """Recovery collector with a physically reachable overturn curriculum."""

    def _sample_states(self, count: int | None = None):
        n = self.num_envs if count is None else int(count)
        state = np.zeros((n, 13), dtype=np.float64)
        regime = self.rng.integers(0, 4, size=n)
        tilt = np.zeros(n, dtype=np.float64)
        tilt[regime == 0] = self.rng.uniform(0.0, math.radians(25.0), (regime == 0).sum())
        tilt[regime == 1] = self.rng.uniform(math.radians(45.0), math.radians(110.0), (regime == 1).sum())
        tilt[regime >= 2] = self.rng.uniform(math.radians(110.0), math.radians(180.0), (regime >= 2).sum())
        axis = self.rng.normal(size=(n, 3))
        axis[:, 2] *= 0.2
        axis /= np.linalg.norm(axis, axis=1, keepdims=True)

        large = np.flatnonzero(regime >= 2)
        clearance = np.empty(n, dtype=np.float64)
        clearance[regime == 0] = self.rng.uniform(0.25, 1.0, (regime == 0).sum())
        clearance[regime == 1] = self.rng.uniform(0.75, 1.8, (regime == 1).sum())
        clearance[regime >= 2] = self.rng.uniform(1.2, 2.4, (regime >= 2).sum())
        # Keep exact edge witnesses in the training distribution.  These are
        # reference states, not teacher actions or evaluation labels.
        for position, index in enumerate(large):
            if position % 8 == 0:
                tilt[index] = math.pi
                axis[index] = (1.0, 0.0, 0.0)
                clearance[index] = 2.0
            elif position % 8 == 1:
                tilt[index] = math.radians(150.0)
                axis[index] = (1.0, 0.0, 0.0)
                clearance[index] = 2.0

        state[:, 3:7] = np.column_stack((
            np.cos(tilt / 2.0), axis * np.sin(tilt / 2.0)[:, None]
        ))
        state[:, 0:2] = self.rng.uniform(-0.15, 0.15, (n, 2))
        state[:, 7:10] = self.rng.normal(0.0, 0.25, (n, 3))
        state[:, 9] -= self.rng.uniform(0.0, 0.5, n)
        state[:, 10:13] = self.rng.normal(0.0, 0.5, (n, 3))
        overturn = tilt > math.radians(110.0)
        state[overturn, 10:13] += self.rng.normal(0.0, 3.5, (overturn.sum(), 3))
        for position, index in enumerate(large):
            if position % 8 == 1:
                state[index, 10:13] = (6.0, 0.0, 0.0)

        rotation = rotation_matrix(state[:, 3:7])
        support_z = np.einsum("nij,kj->nki", rotation, self.cad_vertices_body_m)[..., 2].min(axis=1)
        state[:, 2] = clearance - support_z

        hover = self.profile.hover_motor_thrust_N
        spread = self.rng.uniform(-0.15, 0.15, (n, 4))
        spread -= spread.mean(axis=1, keepdims=True)
        held = np.clip(hover[None, :] + spread, 0.0, self.profile.max_rotor_thrust_N)
        lag_scale = self.rng.uniform(0.75, 1.25, (n, 1))
        actual = np.clip(hover[None, :] + lag_scale * spread, 0.0,
                         self.profile.max_rotor_thrust_N)
        goal = state[:, :3].copy()
        perturb = self.rng.random(n) < 0.20
        goal[perturb, :2] += self.rng.uniform(-0.15, 0.15, (perturb.sum(), 2))
        goal[perturb, 2] += self.rng.uniform(-0.08, 0.08, perturb.sum())
        return state, actual, held, goal


def _load_actor(path: Path, device: torch.device, *, frozen: bool) -> RecurrentActor:
    checkpoint = torch.load(path, map_location=device, weights_only=True)
    if checkpoint.get("interface_version") != INTERFACE_VERSION or "actor" not in checkpoint:
        raise ValueError(f"Not an R-M2 v2 actor checkpoint: {path}")
    actor = RecurrentActor(initial_std=0.18).to(device)
    actor.load_state_dict(checkpoint["actor"])
    actor.eval()
    if frozen:
        for parameter in actor.parameters():
            parameter.requires_grad_(False)
    return actor


def _tensor_smoke(device: str) -> dict:
    device_obj = torch.device(device)
    learner = RecurrentPPO(
        Settings(epochs=1, minibatches=1, clip=0.1, learning_rate=1e-5),
        initial_std=0.18, device=str(device_obj),
    )
    bc_actor = RecurrentActor(initial_std=0.18).to(learner.device)
    for parameter in bc_actor.parameters():
        parameter.requires_grad_(False)
    t, b = 4, 2
    observations = torch.zeros(t, b, 49, device=learner.device)
    observations[:, :, :30] = observations[:, :, :3].repeat(1, 1, 10)
    starts = torch.zeros(t, b, dtype=torch.bool, device=learner.device)
    starts[0] = True
    valid = torch.ones_like(starts)
    actions = torch.zeros(t, b, 4, device=learner.device)
    old_log_prob = log_prob(actions, torch.zeros_like(actions), learner.actor.log_std)
    old_values = torch.zeros(t, b, device=learner.device)
    rewards = torch.zeros(t, b, device=learner.device)
    terminal = torch.zeros(t, b, dtype=torch.bool, device=learner.device)
    initial = torch.zeros(b, HIDDEN, device=learner.device)
    batch = learner.prepare_batch(
        observations, starts, valid, actions, old_log_prob, old_values, old_values,
        rewards, terminal, terminal, burn_in=0,
        initial_actor_hidden=initial, initial_critic_hidden=initial.clone(),
    )
    metrics = learner.update(batch, bc_actor=bc_actor, bc_anchor_weight=0.15)
    if not torch.isfinite(metrics).all():
        raise FloatingPointError("rm2-exp04 tensor smoke produced nonfinite metrics")
    return {"status": "PASS", "device": str(learner.device), "metrics": metrics.detach().cpu().tolist()}


def train(args) -> dict:
    output = Path(args.output)
    output.mkdir(parents=True, exist_ok=True)
    profile = load_profile()
    if digest(BC_CHECKPOINT) != BC_CHECKPOINT_SHA256:
        raise RuntimeError("rm2-exp03b BC checkpoint hash changed")
    interface = preflight_v2(profile, rate_limits_rad_s=(RATE_LIMIT_RAD_S,))
    np.random.seed(SEED)
    torch.manual_seed(SEED)
    if torch.cuda.is_available():
        torch.cuda.manual_seed_all(SEED)
    started = time.perf_counter()
    settings = Settings(
        epochs=args.epochs, minibatches=args.minibatches,
        learning_rate=args.learning_rate, clip=args.clip,
    )
    learner = RecurrentPPO(settings, initial_std=args.initial_std, device="cuda:0")
    initial = torch.load(BC_CHECKPOINT, map_location=learner.device, weights_only=True)
    learner.actor.load_state_dict(initial["actor"])
    bc_actor = _load_actor(BC_CHECKPOINT, learner.device, frozen=True)
    for group in learner.actor_opt.param_groups:
        group["lr"] = args.actor_learning_rate
    env = Exp04Env(profile, args.envs, SEED, experiment_id=args.experiment_id)
    rows = []
    obs = env.observation(device=learner.device)
    hidden_actor = torch.zeros(args.envs, HIDDEN, device=learner.device)
    hidden_critic = torch.zeros(args.envs, HIDDEN, device=learner.device)
    total_updates = args.critic_warmup_updates + args.updates
    best_proxy = -float("inf")
    for update in range(total_updates):
        if time.perf_counter() - started >= args.max_minutes * 60.0:
            break
        initial_actor_hidden = hidden_actor.detach().clone()
        initial_critic_hidden = hidden_critic.detach().clone()
        observations, starts, actions, log_probs, values, rewards = [], [], [], [], [], []
        terminateds, truncateds, next_values = [], [], []
        saturation, episode_lengths, crash_rates = [], [], []
        upright_rates, episode_returns = [], []
        for _ in range(args.rollout_steps):
            start_mask = torch.from_numpy(env.episode_start.copy()).to(learner.device)
            with torch.no_grad():
                mean, next_actor_hidden = learner.actor(
                    obs[None], hidden_actor, start_mask[None], torch.ones_like(start_mask)[None]
                )
                value, next_critic_hidden = learner.critic(
                    obs[None], hidden_critic, start_mask[None], torch.ones_like(start_mask)[None]
                )
                raw_action = mean[0] + learner.actor.log_std.exp() * torch.randn_like(mean[0])
                old_lp = log_prob(raw_action, mean[0], learner.actor.log_std)
            next_obs, reward, terminated, info = env.step(raw_action)
            next_values.append(evaluate_pre_reset_bootstrap(
                learner.critic, info["bootstrap_observation"], next_critic_hidden
            ))
            observations.append(obs)
            starts.append(start_mask)
            actions.append(raw_action)
            log_probs.append(old_lp)
            values.append(value[0, :, 0])
            rewards.append(reward)
            terminateds.append(terminated)
            truncateds.append(info["truncated"])
            saturation.append(float(info["motor_saturation_ratio"]))
            episode_lengths.append(float(info["episode_length_mean"]))
            crash_rates.append(float(info["crash_rate"]))
            upright_rates.append(float(info["upright_rate"]))
            episode_returns.append(float(info["return_mean"]))
            hidden_actor, hidden_critic, obs = next_actor_hidden, next_critic_hidden, next_obs
        obs_batch = torch.stack(observations)
        start_batch = torch.stack(starts)
        valid = torch.ones_like(start_batch)
        batch = learner.prepare_batch(
            obs_batch, start_batch, valid, torch.stack(actions), torch.stack(log_probs),
            torch.stack(values), torch.stack(next_values), torch.stack(rewards),
            torch.stack(terminateds), torch.stack(truncateds), burn_in=0,
            initial_actor_hidden=initial_actor_hidden,
            initial_critic_hidden=initial_critic_hidden,
        )
        actor_update = update >= args.critic_warmup_updates
        freeze_log_std = update < args.critic_warmup_updates + args.freeze_log_std_updates
        learner.actor.log_std.requires_grad_(not freeze_log_std)
        metrics = learner.update(
            batch, actor_update=actor_update, bc_actor=bc_actor,
            bc_anchor_weight=args.bc_anchor_weight,
        )
        record = {
            "update": update + 1,
            "transitions": (update + 1) * args.rollout_steps * args.envs,
            "reward_mean": float(torch.stack(rewards).mean()),
            "saturation_mean": float(np.mean(saturation)),
            "actor_loss": float(metrics[0]), "critic_loss": float(metrics[1]),
            "actor_grad": float(metrics[2]), "critic_grad": float(metrics[3]),
            "episode_length_mean": float(np.mean([x for x in episode_lengths if x > 0.0])) if any(x > 0.0 for x in episode_lengths) else 0.0,
            "crash_rate": float(np.mean([x for x in crash_rates if x > 0.0])) if any(x > 0.0 for x in crash_rates) else 0.0,
            "upright_rate": float(np.mean([x for x in upright_rates if x > 0.0])) if any(x > 0.0 for x in upright_rates) else 0.0,
            "return_mean": float(np.mean([x for x in episode_returns if x != 0.0])) if any(x != 0.0 for x in episode_returns) else 0.0,
            "actor_update": actor_update, "log_std_frozen": freeze_log_std,
            "bc_anchor_weight": args.bc_anchor_weight,
            "wall_s": time.perf_counter() - started,
        }
        rows.append(record)
        if not np.isfinite([value for value in record.values() if isinstance(value, (float, int))]).all():
            raise FloatingPointError("Nonfinite rm2-exp04 training metrics")
        actor_state = actor_checkpoint_state(learner, profile, args.experiment_id, BC_CHECKPOINT)
        actor_state.update({"bc_anchor_weight": args.bc_anchor_weight,
                            "curriculum": "reachable_overturn_clearance_v1",
                            "update": update + 1, "seed": SEED})
        torch.save(actor_state, output / "checkpoint_latest_actor.pt")
        if (update + 1) % args.checkpoint_every == 0:
            torch.save(actor_state, output / f"actor_checkpoint_{update + 1:04d}.pt")
        proxy = record["upright_rate"] - record["crash_rate"]
        if actor_update and proxy > best_proxy:
            best_proxy = proxy
            torch.save(actor_state, output / "checkpoint_best_proxy.pt")
        print(json.dumps(record), flush=True)
    candidate = output / "candidate_v2.pt"
    actor_state = actor_checkpoint_state(learner, profile, args.experiment_id, BC_CHECKPOINT)
    actor_state.update({"bc_anchor_weight": args.bc_anchor_weight,
                        "curriculum": "reachable_overturn_clearance_v1",
                        "seed": SEED, "updates": len(rows)})
    if rows:
        torch.save(actor_state, candidate)
    final = {
        "experiment_id": args.experiment_id, "architecture_candidate": True,
        "status": "PASS" if rows else "NO_UPDATE", "interface_version": INTERFACE_VERSION,
        "rate_limit_rad_s": RATE_LIMIT_RAD_S, "seed": SEED,
        "frozen_actor_sha256": FROZEN_ACTOR_SHA256,
        "bc_checkpoint": str(BC_CHECKPOINT.relative_to(ROOT)),
        "bc_checkpoint_sha256": BC_CHECKPOINT_SHA256,
        "critic_warmup_updates": args.critic_warmup_updates,
        "actor_updates_requested": args.updates, "total_updates": len(rows),
        "transitions": rows[-1]["transitions"] if rows else 0,
        "wall_clock_s": time.perf_counter() - started, "max_minutes": args.max_minutes,
        "envs": args.envs, "rollout_steps": args.rollout_steps,
        "epochs": args.epochs, "minibatches": args.minibatches,
        "learning_rate": args.learning_rate, "actor_learning_rate": args.actor_learning_rate,
        "clip": args.clip, "initial_std": args.initial_std,
        "freeze_log_std_updates": args.freeze_log_std_updates,
        "bc_anchor_weight": args.bc_anchor_weight, "best_proxy_score": best_proxy,
        "interface_preflight": interface, "allocation_veto": False,
        "training_rows": rows,
    }
    (output / "training.csv").write_text(
        "" if not rows else "\n".join([",".join(rows[0].keys())] +
        [",".join(str(row[key]) for key in rows[0]) for row in rows]) + "\n"
    )
    if rows:
        final["candidate_v2_sha256"] = digest(candidate)
    (output / "metadata.json").write_text(json.dumps(plain(final), indent=2) + "\n")
    return final


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--smoke", action="store_true")
    parser.add_argument("--plant-smoke", action="store_true")
    parser.add_argument("--output", type=Path, default=OUTPUT)
    parser.add_argument("--experiment-id", default=EXP_ID)
    parser.add_argument("--updates", type=int, default=192)
    parser.add_argument("--critic-warmup-updates", type=int, default=32)
    parser.add_argument("--freeze-log-std-updates", type=int, default=64)
    parser.add_argument("--envs", type=int, default=128)
    parser.add_argument("--rollout-steps", type=int, default=64)
    parser.add_argument("--epochs", type=int, default=2)
    parser.add_argument("--minibatches", type=int, default=8)
    parser.add_argument("--learning-rate", type=float, default=5e-5)
    parser.add_argument("--actor-learning-rate", type=float, default=1e-5)
    parser.add_argument("--clip", type=float, default=0.10)
    parser.add_argument("--initial-std", type=float, default=0.16)
    parser.add_argument("--bc-anchor-weight", type=float, default=0.15)
    parser.add_argument("--checkpoint-every", type=int, default=32)
    parser.add_argument("--max-minutes", type=float, default=30.0)
    args = parser.parse_args()
    if args.updates > 192 or args.actor_learning_rate > 3e-5:
        raise ValueError("rm2-exp04 budget or actor learning rate exceeds the registered bound")
    if args.smoke:
        device = "cuda:0" if torch.cuda.is_available() else "cpu"
        result = _tensor_smoke(device)
        if args.plant_smoke:
            from isaaclab.app import AppLauncher
            AppLauncher(headless=True)
            profile = load_profile()
            env = Exp04Env(profile, 2, SEED, experiment_id=args.experiment_id)
            observation = env.observation(device=torch.device(device))
            action = torch.zeros(2, 4, device=torch.device(device))
            next_observation, reward, terminated, info = env.step(action)
            result["plant"] = {
                "observation_shape": list(observation.shape),
                "next_observation_shape": list(next_observation.shape),
                "reward_finite": bool(torch.isfinite(reward).all()),
                "allocation_veto": bool(info["allocation_veto"]),
                "saturation_ratio": float(info["motor_saturation_ratio"]),
            }
        print(json.dumps(result, indent=2))
        return 0
    from isaaclab.app import AppLauncher
    AppLauncher(headless=True)
    result = train(args)
    print(json.dumps(plain(result), indent=2))
    return 0 if result["status"] == "PASS" else 2


if __name__ == "__main__":
    raise SystemExit(main())
