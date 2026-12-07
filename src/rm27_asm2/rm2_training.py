"""Registered R-M2 ``rm2-exp01`` trainer.

This file provides the missing collector around the existing tensor-only
``RecurrentPPO`` updater.  It uses the IsaacFlight PhysX plant with a local v2
actuator adapter, so the v1 flight allocator and v1 recurrent contracts remain
untouched.  The experiment is an architecture candidate and never writes the
adopted checkpoint.
"""

from __future__ import annotations

import argparse
import copy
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
from .flight_isaac import IsaacFlight, rotation_matrix
from .recovery_v2 import (
    INTERFACE_VERSION,
    allocate_ctbr_v2,
    actor_input_v2,
    decode_action_v2,
    preflight_v2,
)
from .recurrent_full_task import HIDDEN, HORIZON_STEPS, RecurrentPPO, Settings


EXP_ID = "rm2-exp01"
SEED = 20261205
RATE_LIMIT_RAD_S = 15.0
OUTPUT = ROOT / ".agents/runs/recovery-local-20261130/rm2_training/rm2-exp01"
ACTOR = ROOT / ".agents/runs/recovery-local-20261130/adopted/candidate.pt"
ACTOR_SHA256 = "da3456c8159c53e2998bffe08b8844eb55bf00bf235f1643ee12dbe28e2d591b"
CAD_SUPPORT = ROOT / ".agents/runs/recovery-local-20261130/cad-support.npz"


def digest(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def plain(value):
    if isinstance(value, np.ndarray):
        return value.tolist()
    if isinstance(value, np.generic):
        return value.item()
    if isinstance(value, dict):
        return {key: plain(item) for key, item in value.items()}
    if isinstance(value, (list, tuple)):
        return [plain(item) for item in value]
    return value


def actor_checkpoint_state(learner, profile: FlightProfile, experiment_id: str,
                           init_checkpoint: Path | None) -> dict:
    """Return the safe actor-only schema consumed by the live evaluator."""
    return {
        "interface_version": INTERFACE_VERSION,
        "actor": {key: value.detach().cpu() for key, value in learner.actor.state_dict().items()},
        "rate_limit_rad_s": RATE_LIMIT_RAD_S,
        "profile_sha256": profile.profile_sha256,
        "experiment_id": experiment_id,
        "architecture_candidate": True,
        "init_checkpoint": str(init_checkpoint) if init_checkpoint else None,
    }


def raw_critic(learner, observations, hidden, starts, valid):
    """Run the recurrent critic and return predictions in reward units."""
    normalized, hidden = learner.critic(observations, hidden, starts, valid)
    return learner.normalizer.denormalize(normalized), hidden


def evaluate_pre_reset_bootstrap(critic, observation: torch.Tensor,
                                 hidden: torch.Tensor, *, normalizer=None) -> torch.Tensor:
    """Evaluate the post-transition state before any per-env reset is applied.

    A truncation bootstraps from the terminal state's value. The environment
    exposes that observation before replacing completed slots with a new
    episode, so this helper deliberately uses an all-false episode-start mask.
    """
    if observation.ndim != 2 or hidden.ndim != 2 or observation.shape[0] != hidden.shape[0]:
        raise ValueError("Bootstrap observation and hidden state must be [B,...]")
    starts = torch.zeros((1, observation.shape[0]), dtype=torch.bool, device=observation.device)
    valid = torch.ones_like(starts)
    with torch.no_grad():
        values, _ = critic(observation[None], hidden, starts, valid)
        if normalizer is not None:
            values = normalizer.denormalize(values)
    return values[0, :, 0]


class V2Actuator:
    """Numpy actuator surface expected by ``IsaacFlight``."""

    def __init__(self, profile: FlightProfile, num_envs: int, rate_limit_rad_s: float):
        self.profile = profile
        self.num_envs = num_envs
        self.rate_limit_rad_s = rate_limit_rad_s
        self.alpha = -math.expm1(-profile.physics_dt_s / profile.motor_time_constant_s)
        self.motor_thrust_N = np.empty((num_envs, 4), dtype=np.float64)
        self.motor_command_N = np.empty_like(self.motor_thrust_N)
        self.mixer_saturated = np.zeros(num_envs, dtype=bool)
        self.saturation_ratio = 0.0
        self.reset()

    def reset(self):
        self.motor_thrust_N[:] = self.profile.hover_motor_thrust_N
        self.motor_command_N[:] = self.profile.hover_motor_thrust_N
        self.mixer_saturated.fill(False)
        self.saturation_ratio = 0.0

    def set_history(self, actual: np.ndarray, held: np.ndarray):
        actual = np.asarray(actual, dtype=np.float64)
        held = np.asarray(held, dtype=np.float64)
        if actual.shape != (self.num_envs, 4) or held.shape != actual.shape:
            raise ValueError("Motor history shape does not match the Isaac batch")
        self.motor_thrust_N[:] = np.clip(actual, 0.0, self.profile.max_rotor_thrust_N)
        self.motor_command_N[:] = np.clip(held, 0.0, self.profile.max_rotor_thrust_N)

    def reset_indices(self, indices: np.ndarray):
        indices = np.asarray(indices, dtype=np.int64)
        self.motor_thrust_N[indices] = self.profile.hover_motor_thrust_N
        self.motor_command_N[indices] = self.profile.hover_motor_thrust_N
        self.mixer_saturated[indices] = False

    def set_ctbr(self, command: np.ndarray, body_rates: np.ndarray) -> np.ndarray:
        result = allocate_ctbr_v2(self.profile, command, body_rates,
                                  rate_limit_rad_s=self.rate_limit_rad_s)
        self.motor_command_N[:] = result.target_thrust_N
        self.mixer_saturated[:] = np.asarray(result.saturation_mask).any(axis=-1)
        self.saturation_ratio = result.saturation_ratio
        return self.mixer_saturated.copy()

    def step_wrench(self):
        force = self.motor_thrust_N @ self.profile.axes
        torque = self.motor_thrust_N @ self.profile.mixer[1:].T
        self.motor_thrust_N += self.alpha * (self.motor_command_N - self.motor_thrust_N)
        return force, torque


def _axis_quaternion(axis: np.ndarray, angle_rad: np.ndarray) -> np.ndarray:
    axis = np.asarray(axis, dtype=np.float64)
    axis = axis / np.linalg.norm(axis, axis=1, keepdims=True)
    half = angle_rad / 2.0
    return np.column_stack((np.cos(half), axis * np.sin(half)[:, None]))


class RecoveryV2Env:
    """Mixed-state IsaacFlight collector with CAD-aware reward."""

    def __init__(self, profile: FlightProfile, num_envs: int, seed: int, experiment_id: str = EXP_ID):
        self.profile = profile
        self.num_envs = num_envs
        self.experiment_id = experiment_id
        self.rng = np.random.default_rng(seed)
        with np.load(CAD_SUPPORT) as support:
            vertices = np.asarray(support["vertices_body_m"], dtype=np.float64)
        # The reward is a bounded training signal. The full CAD support remains
        # the independent evaluator's evidence, while this fixed subsample
        # avoids a CPU bottleneck in the GPU rollout loop.
        self.cad_vertices_body_m = vertices[np.linspace(0, len(vertices) - 1, 512).astype(int)]
        self.goal = np.tile(np.array([0.0, 0.0, 1.0]), (num_envs, 1))
        self.flight = IsaacFlight(profile, num_envs)
        self.actuator = V2Actuator(profile, num_envs, RATE_LIMIT_RAD_S)
        self.flight.actuator = self.actuator
        self.time_s = 0.0
        self.previous_ctbr = np.zeros((num_envs, 4), dtype=np.float64)
        self.previous_ctbr[:, 0] = profile.hover_thrust_N
        self.episode_steps = np.zeros(num_envs, dtype=np.int64)
        self.episode_return = np.zeros(num_envs, dtype=np.float64)
        self.episode_start = np.ones(num_envs, dtype=bool)
        self.episode_id = np.zeros(num_envs, dtype=np.int64)
        self.saturation_ratio = 0.0
        self.reset()

    def _sample_states(self, count: int | None = None) -> tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
        n = self.num_envs if count is None else int(count)
        state = np.zeros((n, 13), dtype=np.float64)
        regime = self.rng.integers(0, 4, size=n)
        tilt = np.zeros(n)
        tilt[regime == 0] = self.rng.uniform(0.0, math.radians(25.0), (regime == 0).sum())
        tilt[regime == 1] = self.rng.uniform(math.radians(45.0), math.radians(95.0), (regime == 1).sum())
        tilt[regime >= 2] = self.rng.uniform(math.radians(90.0), math.radians(180.0), (regime >= 2).sum())
        axis = self.rng.normal(size=(n, 3))
        axis[:, 2] *= 0.2
        state[:, 3:7] = _axis_quaternion(axis, tilt)
        clearance_target = np.where(regime == 0, self.rng.uniform(.35, 1.25, n),
                                    self.rng.uniform(.5, 2.0, n))
        # Position z is a conservative COM-height proxy. The CAD reward then
        # measures the actual transformed support subset below the COM.
        state[:, 2] = clearance_target + 0.08
        state[:, 0:2] = self.rng.uniform(-.15, .15, (n, 2))
        state[:, 7:10] = self.rng.normal(0.0, .25, (n, 3))
        state[:, 9] -= self.rng.uniform(0.0, .5, n)
        state[:, 10:13] = self.rng.normal(0.0, .5, (n, 3))
        overturn = regime >= 1
        state[overturn, 10:13] += self.rng.normal(0.0, 4.0, (overturn.sum(), 3))
        state[:, 3:7] /= np.linalg.norm(state[:, 3:7], axis=1, keepdims=True)

        hover = self.profile.hover_motor_thrust_N
        spread = self.rng.uniform(-.15, .15, (n, 4))
        spread -= spread.mean(axis=1, keepdims=True)
        held = np.clip(hover[None, :] + spread, 0.0, self.profile.max_rotor_thrust_N)
        lag_scale = self.rng.uniform(.75, 1.25, (n, 1))
        actual = np.clip(hover[None, :] + lag_scale * spread, 0.0,
                         self.profile.max_rotor_thrust_N)
        # Recovery primarily holds the initial position. A bounded perturbation
        # exercises hover tracking without changing the primary recovery goal.
        goal = state[:, :3].copy()
        perturb = self.rng.random(n) < 0.25
        goal[perturb, :2] += self.rng.uniform(-0.15, 0.15, (perturb.sum(), 2))
        goal[perturb, 2] += self.rng.uniform(-0.08, 0.08, perturb.sum())
        return state, actual, held, goal

    def reset(self, mask: np.ndarray | None = None):
        if mask is None:
            indices = np.arange(self.num_envs, dtype=np.int64)
        else:
            mask = np.asarray(mask, dtype=bool)
            if mask.shape != (self.num_envs,):
                raise ValueError("Episode reset mask does not match the Isaac batch")
            indices = np.flatnonzero(mask)
        if len(indices) == 0:
            return self.flight.state()
        state, actual, held, goal = self._sample_states(len(indices))
        if len(indices) == self.num_envs:
            self.flight.reset(state)
            self.actuator.set_history(actual, held)
        else:
            self.flight.reset_indices(indices, state)
            self.actuator.motor_thrust_N[indices] = np.clip(actual, 0.0, self.profile.max_rotor_thrust_N)
            self.actuator.motor_command_N[indices] = np.clip(held, 0.0, self.profile.max_rotor_thrust_N)
            self.actuator.mixer_saturated[indices] = False
        self.goal[indices] = goal
        self.previous_ctbr[indices] = 0.0
        self.previous_ctbr[indices, 0] = self.profile.hover_thrust_N
        self.episode_steps[indices] = 0
        self.episode_return[indices] = 0.0
        self.episode_start[indices] = True
        self.episode_id[indices] += 1
        self.time_s = 0.0 if len(indices) == self.num_envs else self.time_s
        self.saturation_ratio = 0.0
        return self.flight.state()

    def _observation45(self, state: np.ndarray) -> np.ndarray:
        relative = np.tile(self.goal - state[:, :3], (1, 10))
        rotation = rotation_matrix(state[:, 3:7]).transpose(0, 2, 1).reshape(self.num_envs, 9)
        return np.column_stack((relative, state[:, 7:10], rotation, state[:, 10:13])).astype(np.float32)

    def observation(self, *, device: torch.device) -> torch.Tensor:
        state = self.flight.state()
        observation45 = torch.from_numpy(self._observation45(state)).to(device=device)
        previous = torch.from_numpy(self.previous_ctbr).to(device=device, dtype=torch.float32)
        return actor_input_v2(
            observation45, previous, hover_thrust_N=self.profile.hover_thrust_N,
            max_rotor_thrust_N=self.profile.max_rotor_thrust_N,
            rate_limit_rad_s=RATE_LIMIT_RAD_S, observation_time_s=self.time_s,
            command_apply_time_s=max(0.0, self.time_s - self.profile.policy_dt_s),
            source_id=self.experiment_id, epoch=f"train-seed-{SEED}", input_kind="SIMULATOR_DEVELOPMENT",
            profile=self.profile,
        )

    def _cad_clearance(self, state: np.ndarray) -> np.ndarray:
        rotation = rotation_matrix(state[:, 3:7])
        world = np.einsum("nij,kj->nki", rotation, self.cad_vertices_body_m)
        return (world[..., 2] + state[:, None, 2]).min(axis=1)

    def _reward(self, state: np.ndarray, clearance: np.ndarray, terminated: np.ndarray) -> np.ndarray:
        rotation = rotation_matrix(state[:, 3:7])
        r_zz = np.clip(rotation[:, 2, 2], -1.0, 1.0)
        tilt = np.arccos(r_zz)
        rates = np.linalg.norm(state[:, 10:13], axis=1)
        speed = np.linalg.norm(state[:, 7:10], axis=1)
        position = np.linalg.norm(state[:, :3] - self.goal, axis=1)
        upright = np.maximum(0.0, r_zz)
        clearance_term = np.tanh(np.clip(clearance, -1.0, 1.0))
        thrust_ratio = np.maximum(0.0, self.previous_ctbr[:, 0] / self.profile.hover_thrust_N)
        inverted_thrust_penalty = np.maximum(0.0, -r_zz) * thrust_ratio
        reward = (0.10 + 0.8 * upright + 0.35 * clearance_term
                  - 0.035 * tilt * tilt - 0.008 * rates * rates
                  - 0.015 * speed * speed - 0.05 * position
                  - 0.12 * inverted_thrust_penalty)
        reward[terminated] -= 4.0
        return reward.astype(np.float32)

    def step(self, raw_action: torch.Tensor) -> tuple[torch.Tensor, torch.Tensor, torch.Tensor, dict]:
        physical = decode_action_v2(
            raw_action, hover_thrust_N=self.profile.hover_thrust_N,
            max_rotor_thrust_N=self.profile.max_rotor_thrust_N,
            rate_limit_rad_s=RATE_LIMIT_RAD_S, profile=self.profile,
        )
        command = physical.detach().cpu().numpy().astype(np.float64)
        self.previous_ctbr[:] = command
        saturated = self.flight.step(command)
        self.time_s += self.profile.policy_dt_s
        state = self.flight.state()
        clearance = self._cad_clearance(state)
        self.episode_steps += 1
        terminated_np = clearance <= 0.0
        truncated_np = (self.episode_steps >= HORIZON_STEPS) & ~terminated_np
        reward = self._reward(state, clearance, terminated_np)
        self.episode_return += reward
        self.saturation_ratio = float(np.mean(saturated))
        if not np.isfinite(state).all() or not np.isfinite(reward).all():
            raise FloatingPointError("Nonfinite IsaacFlight state or R-M2 reward")
        completed = terminated_np | truncated_np
        completed_indices = np.flatnonzero(completed)
        episode_stats = {
            "episode_length_mean": float(np.mean(self.episode_steps[completed])) if len(completed_indices) else 0.0,
            "crash_rate": float(np.mean(terminated_np[completed])) if len(completed_indices) else 0.0,
            "upright_rate": float(np.mean(rotation_matrix(state[completed, 3:7])[:, 2, 2] > 0.7)) if len(completed_indices) else 0.0,
            "return_mean": float(np.mean(self.episode_return[completed])) if len(completed_indices) else 0.0,
            "episodes_completed": int(len(completed_indices)),
        }
        terminated = torch.from_numpy(terminated_np).to(raw_action.device)
        truncated = torch.from_numpy(truncated_np).to(raw_action.device)
        # Capture the post-transition state while it still belongs to the
        # completed episode. ``reset(completed)`` below replaces those slots.
        bootstrap_observation = self.observation(device=raw_action.device)
        self.episode_start[:] = False
        info = {"cad_hull_clearance_m": clearance, "motor_saturation_ratio": self.saturation_ratio,
                "mixer_saturated": saturated, "allocation_veto": False,
                "episode_start": self.episode_start.copy(),
                "bootstrap_observation": bootstrap_observation, **episode_stats}
        if len(completed_indices):
            self.reset(completed)
            info["episode_start"] = self.episode_start.copy()
        return self.observation(device=raw_action.device), torch.from_numpy(reward).to(raw_action.device), terminated, {**info, "truncated": truncated}


def smoke(device: str) -> dict:
    """Run the bounded tensor smoke path before the expensive PhysX run."""
    torch.manual_seed(SEED)
    learner = RecurrentPPO(Settings(epochs=1, minibatches=1), initial_std=.35, device=device)
    t, b = 8, 4
    obs = torch.randn(t, b, 49, device=learner.device)
    obs[:, :, :30] = obs[:, :, :3].repeat(1, 1, 10)
    start = torch.zeros(t, b, dtype=torch.bool, device=learner.device)
    start[0] = True
    valid = torch.ones_like(start)
    actions = torch.randn(t, b, 4, device=learner.device)
    with torch.no_grad():
        means, _ = learner.actor(obs, torch.zeros(b, HIDDEN, device=learner.device), start, valid)
        old_log_prob = log_prob(actions, means, learner.actor.log_std)
        values, _ = raw_critic(learner, obs, torch.zeros(b, HIDDEN, device=learner.device), start, valid)
    rewards = torch.zeros(t, b, device=learner.device)
    terminated = torch.zeros(t, b, dtype=torch.bool, device=learner.device)
    truncated = torch.zeros_like(terminated)
    batch = learner.prepare_batch(obs, start, valid, actions, old_log_prob,
                                  values.squeeze(-1), values.squeeze(-1), rewards,
                                  terminated, truncated, burn_in=0)
    metrics = learner.update(batch)
    if not torch.isfinite(metrics).all():
        raise FloatingPointError("R-M2 smoke produced nonfinite PPO metrics")
    return {"device": str(learner.device), "updates": learner.tensor_updates,
            "metrics": metrics.detach().cpu().tolist(), "status": "PASS"}


def train(args, *, env_type=RecoveryV2Env, seed=SEED, anchor_weight=0.,
          clip=Settings.clip, measure_warmup=False) -> dict:
    output = Path(args.output)
    output.mkdir(parents=True, exist_ok=True)
    profile = load_profile()
    if digest(ACTOR) != ACTOR_SHA256:
        raise RuntimeError("Frozen adopted checkpoint hash changed before training")
    interface = preflight_v2(profile, rate_limits_rad_s=(RATE_LIMIT_RAD_S,))
    np.random.seed(seed)
    torch.manual_seed(seed)
    if torch.cuda.is_available():
        torch.cuda.manual_seed_all(seed)
    started = time.perf_counter()
    learner = RecurrentPPO(Settings(epochs=args.epochs, minibatches=args.minibatches,
                                    learning_rate=args.learning_rate, clip=clip),
                           initial_std=args.initial_std, device="cuda:0")
    if args.actor_learning_rate is not None:
        if args.actor_learning_rate > 3e-5:
            raise ValueError("R-M2 actor learning rate must be <= 3e-5")
        for group in learner.actor_opt.param_groups:
            group["lr"] = args.actor_learning_rate
    if args.init_checkpoint:
        initial = torch.load(args.init_checkpoint, map_location=learner.device, weights_only=True)
        if initial.get("interface_version") != INTERFACE_VERSION or "actor" not in initial:
            raise ValueError("Initial checkpoint is not an R-M2 v2 actor checkpoint")
        learner.actor.load_state_dict(initial["actor"])
    if anchor_weight:
        with torch.no_grad():
            learner.actor.log_std.fill_(math.log(args.initial_std))
        anchor = copy.deepcopy(learner.actor).eval().requires_grad_(False)
    else:
        anchor = None
    env = env_type(profile, args.envs, seed, experiment_id=args.experiment_id)
    rows = []
    obs = env.observation(device=learner.device)
    hidden_actor = torch.zeros(args.envs, HIDDEN, device=learner.device)
    hidden_critic = torch.zeros(args.envs, HIDDEN, device=learner.device)
    mask_threshold = getattr(args, "anchor_clearance_m", None)
    anchor_floor = getattr(args, "anchor_floor", 0.)
    anchor_hidden = torch.zeros_like(hidden_actor)
    total_updates = args.critic_warmup_updates + args.updates
    best_survival = -float("inf")
    for update in range(total_updates):
        if time.perf_counter() - started >= args.max_minutes * 60.0:
            break
        initial_actor_hidden = hidden_actor.detach().clone()
        initial_critic_hidden = hidden_critic.detach().clone()
        observations, starts, actions, log_probs, values, rewards = [], [], [], [], [], []
        terminateds, truncateds, next_values = [], [], []
        saturation, episode_lengths, crash_rates = [], [], []
        upright_rates, episode_returns, completed = [], [], []
        anchor_masks = []
        for tick in range(args.rollout_steps):
            if mask_threshold is not None:
                anchor_masks.append(env.anchor_eligible(mask_threshold))
            start_mask = torch.from_numpy(env.episode_start.copy()).to(learner.device)
            with torch.no_grad():
                mean, next_actor_hidden = learner.actor(obs[None], hidden_actor, start_mask[None], torch.ones_like(start_mask)[None])
                value, next_critic_hidden = raw_critic(learner, obs[None], hidden_critic, start_mask[None], torch.ones_like(start_mask)[None])
                raw_action = mean[0] + learner.actor.log_std.exp() * torch.randn_like(mean[0])
                old_lp = log_prob(raw_action, mean[0], learner.actor.log_std)
            next_obs, reward, terminated, info = env.step(raw_action)
            # ``bootstrap_observation`` is captured before completed envs are
            # reset. This prevents truncated transitions from bootstrapping
            # against the next episode's initial state.
            next_values.append(evaluate_pre_reset_bootstrap(
                learner.critic, info["bootstrap_observation"], next_critic_hidden, normalizer=learner.normalizer
            ))
            observations.append(obs)
            starts.append(start_mask)
            actions.append(raw_action)
            log_probs.append(old_lp)
            values.append(value[0, :, 0])
            rewards.append(reward)
            terminateds.append(terminated)
            truncateds.append(info["truncated"])
            completed.append(info["episodes_completed"])
            saturation.append(float(info["motor_saturation_ratio"]))
            episode_lengths.append(float(info["episode_length_mean"]))
            crash_rates.append(float(info["crash_rate"]))
            upright_rates.append(float(info["upright_rate"]))
            episode_returns.append(float(info["return_mean"]))
            hidden_actor, hidden_critic, obs = next_actor_hidden, next_critic_hidden, next_obs
        obs_batch = torch.stack(observations)
        start_batch = torch.stack(starts)
        valid = torch.ones_like(start_batch)
        action_batch = torch.stack(actions)
        logp_batch = torch.stack(log_probs)
        value_batch = torch.stack(values)
        reward_batch = torch.stack(rewards)
        terminated_batch = torch.stack(terminateds)
        truncated_batch = torch.stack(truncateds)
        next_values_batch = torch.stack(next_values)
        batch = learner.prepare_batch(obs_batch, start_batch, valid, action_batch, logp_batch,
                                      value_batch, next_values_batch, reward_batch,
                                      terminated_batch, truncated_batch, burn_in=0,
                                      initial_actor_hidden=initial_actor_hidden,
                                      initial_critic_hidden=initial_critic_hidden)
        actor_update = update >= args.critic_warmup_updates
        freeze_log_std = update < args.critic_warmup_updates + args.freeze_log_std_updates
        learner.actor.log_std.requires_grad_(not freeze_log_std)
        actor_step = update - args.critic_warmup_updates + 1
        progress = (actor_step - 1) / max(1, args.updates - 1)
        weight = anchor_floor + (anchor_weight - anchor_floor) * (1. - progress) if actor_update else 0.
        anchor_mask = anchor_means = None
        if anchor_masks:
            anchor_mask = torch.as_tensor(np.stack(anchor_masks), device=learner.device)
            with torch.no_grad():
                anchor_means, anchor_hidden = anchor(obs_batch, anchor_hidden, start_batch, valid)
        if measure_warmup and update == 0:
            probe_obs = obs_batch[:, :16].clone()
            probe_starts = start_batch[:, :16].clone()
            probe_hidden = initial_critic_hidden[:16].clone()
            probe_target = batch.returns_raw[:, :16].clone()
        metrics = learner.update(batch, actor_update=actor_update, bc_actor=anchor, bc_anchor_weight=weight,
                                 anchor_mask=anchor_mask, anchor_means=anchor_means)
        record = {"update": update + 1, "transitions": (update + 1) * args.rollout_steps * args.envs,
                  "reward_mean": float(reward_batch.mean()), "saturation_mean": float(np.mean(saturation)),
                  "actor_loss": float(metrics[0]), "critic_loss": float(metrics[1]),
                  "actor_grad": float(metrics[2]), "critic_grad": float(metrics[3]),
                  "episode_length_mean": float(np.average(episode_lengths, weights=completed)) if sum(completed) else 0.0,
                  "crash_rate": float(np.average(crash_rates, weights=completed)) if sum(completed) else 0.0,
                  "upright_rate": float(np.average(upright_rates, weights=completed)) if sum(completed) else 0.0,
                  "return_mean": float(np.average(episode_returns, weights=completed)) if sum(completed) else 0.0,
                  "episodes_completed": sum(completed), "actor_update": actor_update,
                  "log_std_frozen": freeze_log_std,
                  "wall_s": time.perf_counter() - started}
        record["bc_anchor_weight"] = weight
        if anchor_mask is not None:
            record["kl_exempt_fraction"] = float((~anchor_mask).float().mean())
        if measure_warmup and not actor_update:
            with torch.no_grad():
                probe, _ = raw_critic(learner, probe_obs, probe_hidden, probe_starts,
                                      torch.ones_like(probe_starts))
                record["fixed_probe_raw_mse"] = float((probe.squeeze(-1) - probe_target).square().mean())
        if actor_update and (actor_step % args.checkpoint_every == 0 or actor_step == args.updates):
            torch.save(actor_checkpoint_state(learner, profile, args.experiment_id, args.init_checkpoint),
                       output / f"actor_{actor_step:04d}.pt")
        rows.append(record)
        if not np.isfinite(list(record.values())[1:]).all():
            raise FloatingPointError("Nonfinite R-M2 training metrics")
        state = {"interface_version": INTERFACE_VERSION, "experiment_id": args.experiment_id,
                 "rate_limit_rad_s": RATE_LIMIT_RAD_S, "actor": learner.actor.state_dict(),
                 "critic": learner.critic.state_dict(), "settings": learner.settings,
                 "update": update + 1, "transitions": record["transitions"],
                 "seed": seed, "source": "IsaacFlight + RecurrentPPO", "allocation_veto": False,
                 "actor_update": actor_update, "critic_warmup_updates": args.critic_warmup_updates,
                 "log_std_frozen": freeze_log_std}
        torch.save(state, output / "checkpoint_latest.pt")
        if (update + 1) % args.checkpoint_every == 0:
            torch.save(state, output / f"checkpoint_{update + 1:04d}.pt")
        survival_score = record["upright_rate"] - record["crash_rate"]
        if actor_update and survival_score > best_survival:
            best_survival = survival_score
            torch.save(actor_checkpoint_state(learner, profile, args.experiment_id,
                                              args.init_checkpoint),
                       output / "checkpoint_best_survival.pt")
        print(json.dumps(record), flush=True)
    final = {"interface_version": INTERFACE_VERSION, "experiment_id": args.experiment_id,
             "architecture_candidate": True, "rate_limit_rad_s": RATE_LIMIT_RAD_S,
             "profile_sha256": profile.profile_sha256, "frozen_actor_sha256": ACTOR_SHA256,
             "seed": seed, "updates": args.updates, "critic_warmup_updates": args.critic_warmup_updates,
             "freeze_log_std_updates": args.freeze_log_std_updates,
             "total_updates": len(rows), "transitions": rows[-1]["transitions"] if rows else 0,
             "wall_clock_s": time.perf_counter() - started, "max_minutes": args.max_minutes,
             "envs": args.envs, "rollout_steps": args.rollout_steps, "epochs": args.epochs,
             "minibatches": args.minibatches, "learning_rate": args.learning_rate,
             "actor_learning_rate": args.actor_learning_rate,
             "initial_std": args.initial_std, "interface_preflight": interface,
             "init_checkpoint": str(args.init_checkpoint) if args.init_checkpoint else None,
             "initialization_stage": "offline_bc" if args.init_checkpoint else "random_actor",
             "training_rows": rows, "best_survival_score": best_survival,
             "status": "PASS" if rows else "NO_UPDATE",
             "allocation_veto": False, "training_updates": len(rows)}
    if rows:
        with (output / "training.csv").open("w", newline="") as stream:
            writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
            writer.writeheader()
            writer.writerows(rows)
    (output / "metadata.json").write_text(json.dumps(plain(final), indent=2) + "\n")
    if rows:
        candidate = output / "candidate_v2.pt"
        torch.save(actor_checkpoint_state(learner, profile, args.experiment_id,
                                          args.init_checkpoint), candidate)
        final["candidate_v2_sha256"] = digest(candidate)
        (output / "metadata.json").write_text(json.dumps(plain(final), indent=2) + "\n")
    return final


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--smoke", action="store_true")
    parser.add_argument("--plant-smoke", action="store_true")
    parser.add_argument("--output", type=Path, default=OUTPUT)
    parser.add_argument("--experiment-id", default=EXP_ID)
    parser.add_argument("--init-checkpoint", type=Path)
    parser.add_argument("--updates", type=int, default=64)
    parser.add_argument("--critic-warmup-updates", type=int, default=0)
    parser.add_argument("--freeze-log-std-updates", type=int, default=0)
    parser.add_argument("--envs", type=int, default=64)
    parser.add_argument("--rollout-steps", type=int, default=64)
    parser.add_argument("--epochs", type=int, default=2)
    parser.add_argument("--minibatches", type=int, default=4)
    parser.add_argument("--learning-rate", type=float, default=3e-4)
    parser.add_argument("--actor-learning-rate", type=float)
    parser.add_argument("--initial-std", type=float, default=.35)
    parser.add_argument("--checkpoint-every", type=int, default=8)
    parser.add_argument("--max-minutes", type=float, default=42.0)
    args = parser.parse_args()
    if args.smoke:
        device = "cuda:0" if torch.cuda.is_available() else "cpu"
        result = smoke(device)
        if args.plant_smoke:
            from isaaclab.app import AppLauncher
            launcher = AppLauncher(headless=True)
            profile = load_profile()
            env = RecoveryV2Env(profile, 2, SEED)
            observation = env.observation(device=torch.device(device))
            action = torch.zeros(2, 4, device=torch.device(device))
            next_observation, reward, terminated, info = env.step(action)
            result["plant"] = {"observation_shape": list(observation.shape),
                                "next_observation_shape": list(next_observation.shape),
                                "reward_finite": bool(torch.isfinite(reward).all()),
                                "allocation_veto": bool(info["allocation_veto"]),
                                "saturation_ratio": float(info["motor_saturation_ratio"])}
        print(json.dumps(result, indent=2))
        return 0
    from isaaclab.app import AppLauncher
    launcher = AppLauncher(headless=True)
    result = train(args)
    print(json.dumps(plain(result), indent=2))
    return 0 if result["status"] == "PASS" else 2


if __name__ == "__main__":
    raise SystemExit(main())

