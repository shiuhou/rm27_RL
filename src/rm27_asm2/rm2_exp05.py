"""Registered R-M2 ``rm2-exp05`` high-velocity and overturn curriculum.

The experiment keeps the verified exp04 PPO/KL implementation isolated in a
new module.  Stage 1 starts from the preserved exp03b BC actor, adds PASS
deterministic demonstrations for translational disturbances and feasible
near-inverted states, then runs two closed-loop DAgger rounds on complete
5 ms recurrent sequences.  Stage 2 uses the same recurrent PPO updater with a
lighter frozen-BC anchor and an expanded IsaacFlight reset distribution.
"""

from __future__ import annotations

import argparse
import csv
import hashlib
import json
import math
import shutil
import time
from pathlib import Path

import mujoco
import numpy as np
import torch
from scipy.spatial.transform import Rotation

from simpleflight_lab.ppo import log_prob

from .asset import ROOT
from .flight import FlightProfile, load_profile
from .flight_isaac import rotation_matrix
from .flight_native import NativeFlight
from .recovery_native import native_observation45
from .recovery_v2 import (
    INTERFACE_VERSION,
    actor_input_v2,
    allocate_ctbr_v2,
    decode_action_v2,
    preflight_v2,
)
from .recurrent_full_task import HIDDEN, RecurrentActor, RecurrentPPO, Settings
from .rm2_exp02 import _encode_command, _so3_command
from .rm2_exp03 import (
    _append_dataset,
    _initial_state,
    _is_pass,
    _padded_sequence_batch,
    _train_actor,
)
from .rm2_exp04 import Exp04Env
from .rm2_training import actor_checkpoint_state, evaluate_pre_reset_bootstrap, plain


EXP_ID = "rm2-exp05"
SEED = 20261209
RATE_LIMIT_RAD_S = 15.0
PHYSICS_DT_S = 0.001
CONTROL_DT_S = 0.005
HORIZON_STEPS = 600
BC_SOURCE = ROOT / ".agents/runs/recovery-local-20261130/rm2_training/rm2-exp03b/candidate_v2_bc.pt"
BC_SOURCE_SHA256 = "c8cb9da852da828ad48feebee3977763cac43b8ad5d33012a052d11a1efdf214"
FROZEN_ACTOR_SHA256 = "da3456c8159c53e2998bffe08b8844eb55bf00bf235f1643ee12dbe28e2d591b"
SUPPORT_PATH = ROOT / ".agents/runs/recovery-local-20261130/cad-support.npz"
OUTPUT = ROOT / ".agents/runs/recovery-local-20261130/rm2_training/rm2-exp05"


def digest(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def _balanced_spread(rng: np.random.Generator, scale: float = 0.15) -> np.ndarray:
    spread = rng.uniform(-scale, scale, 4)
    return spread - spread.mean()


def _exp05_recipes(count: int = 200) -> list[dict]:
    rng = np.random.default_rng(SEED)
    recipes = []
    for index in range(count):
        if index % 2 == 0:
            family = "high_linear_velocity"
            tilt = float(rng.uniform(0.0, 65.0))
            euler = np.array([
                rng.choice((-1.0, 1.0)) * tilt,
                rng.uniform(-20.0, 20.0),
                rng.uniform(-35.0, 35.0),
            ])
            velocity = np.array([
                rng.uniform(-2.5, 2.5),
                rng.uniform(-2.5, 2.5),
                rng.uniform(-1.5, -0.2),
            ])
            clearance = float(rng.uniform(0.35, 1.5))
            rate = rng.choice((-6.0, 0.0, 6.0))
        else:
            family = "feasible_near_inverted"
            tilt = float(rng.uniform(140.0, 180.0))
            euler = np.array([
                rng.choice((-1.0, 1.0)) * tilt,
                rng.uniform(-15.0, 15.0),
                rng.uniform(-20.0, 20.0),
            ])
            velocity = np.array([
                rng.uniform(-0.4, 0.4),
                rng.uniform(-0.4, 0.4),
                rng.uniform(-0.8, 0.2),
            ])
            clearance = float(rng.uniform(1.3, 2.3))
            rate = float(rng.choice((-10.0, -8.0, -6.0, 6.0, 8.0, 10.0)))
            if index % 16 == 1:
                euler = np.array([150.0, 0.0, 0.0])
                clearance = 2.0
                rate = 6.0
            elif index % 16 == 9:
                euler = np.array([180.0, 0.0, 0.0])
                clearance = 2.0
                rate = -6.0
        recipes.append({
            "family": family,
            "euler_deg": euler,
            "clearance_m": clearance,
            "position_m": np.array([
                rng.uniform(-0.15, 0.15),
                rng.uniform(-0.15, 0.15),
                rng.uniform(0.18, 0.45),
            ]),
            "velocity_m_s": velocity,
            "body_rate_rad_s": np.array([rate, 0.0, 0.0]),
            "spread_N": _balanced_spread(rng),
            "lag_scale": float(rng.uniform(0.75, 1.25)),
        })
    return recipes


def _set_motor_history(data, profile: FlightProfile, recipe: dict) -> None:
    spread = np.asarray(recipe["spread_N"], dtype=float)
    lag_scale = float(recipe.get("lag_scale", 1.0))
    data.act[:] = np.clip(profile.hover_motor_thrust_N + lag_scale * spread,
                          0.0, profile.max_rotor_thrust_N)
    data.ctrl[:] = np.clip(profile.hover_motor_thrust_N - spread,
                           0.0, profile.max_rotor_thrust_N)


def _teacher_rollout(recipe: dict, profile: FlightProfile, support: np.ndarray,
                     trace_path: Path, *, experiment_id: str = EXP_ID) -> dict:
    state, floor_z = _initial_state(recipe, support)
    world = NativeFlight(profile, 1)
    world.reset(state[None])
    data = world.data[0]
    _set_motor_history(data, profile, recipe)
    mujoco.mj_forward(world.model, data)
    goal = state[:3].copy()
    previous = np.array([profile.hover_thrust_N, 0.0, 0.0, 0.0])
    observations, targets, states, clearances, commands = [], [], [], [], []
    reason = "TIME"
    for _ in range(HORIZON_STEPS):
        state13 = np.r_[data.qpos, data.qvel].copy()
        matrix = np.empty(9)
        mujoco.mju_quat2Mat(matrix, data.qpos[3:7])
        clearance = float(data.qpos[2] + np.min(support @ matrix.reshape(3, 3)[2, :]) - floor_z)
        states.append(state13)
        clearances.append(clearance)
        if clearance <= 0.0:
            reason = "GROUND_TOUCH"
            break
        observation = actor_input_v2(
            torch.from_numpy(native_observation45(state13, goal))[None],
            torch.from_numpy(previous.astype(np.float32))[None],
            hover_thrust_N=profile.hover_thrust_N,
            max_rotor_thrust_N=profile.max_rotor_thrust_N,
            rate_limit_rad_s=RATE_LIMIT_RAD_S,
            observation_time_s=float(data.time),
            command_apply_time_s=max(0.0, float(data.time) - CONTROL_DT_S),
            source_id=experiment_id, epoch="teacher",
            input_kind="SIMULATOR_DEVELOPMENT", profile=profile,
        )[0].numpy()
        command = _so3_command(state13, profile, goal)
        observations.append(observation)
        targets.append(_encode_command(command, profile))
        commands.append(np.r_[data.time, command])
        collective = np.clip(command[0], 0.0, 4.0 * profile.max_rotor_thrust_N)
        setpoint = np.clip(command[1:], -RATE_LIMIT_RAD_S, RATE_LIMIT_RAD_S)
        angular_accel = profile.rate_gain_per_s * (setpoint - data.qvel[3:6])
        torque = angular_accel @ profile.inertia_kg_m2.T + np.cross(
            data.qvel[3:6], data.qvel[3:6] @ profile.inertia_kg_m2.T
        )
        requested = np.r_[collective, torque] @ profile.inverse_mixer.T
        data.ctrl[:] = np.clip(requested, 0.0, profile.max_rotor_thrust_N)
        previous = command
        mujoco.mj_step(world.model, data, nstep=world.substeps)
    status = "PASS" if _is_pass(states, clearances) else "FAIL"
    np.savez_compressed(
        trace_path, states=np.asarray(states), observations=np.asarray(observations),
        target_raw=np.asarray(targets), commands=np.asarray(commands),
        cad_hull_clearance_m=np.asarray(clearances), floor_z=floor_z,
        dt=PHYSICS_DT_S,
    )
    return {
        "status": status, "reason": reason, "samples": len(observations),
        "trace": str(trace_path.relative_to(ROOT)),
        "trace_sha256": digest(trace_path), "allocation_veto": False,
    }


def _dagger_rollout(recipe: dict, actor: RecurrentActor, profile: FlightProfile,
                    support: np.ndarray, trace_path: Path, round_index: int) -> dict:
    state, floor_z = _initial_state(recipe, support)
    world = NativeFlight(profile, 1)
    world.reset(state[None])
    data = world.data[0]
    _set_motor_history(data, profile, recipe)
    mujoco.mj_forward(world.model, data)
    goal = state[:3].copy()
    previous = np.array([profile.hover_thrust_N, 0.0, 0.0, 0.0])
    device = next(actor.parameters()).device
    hidden = torch.zeros(1, HIDDEN, device=device)
    observations, targets, states, clearances, commands = [], [], [], [], []
    reason = "TIME"
    actor.eval()
    for step in range(HORIZON_STEPS):
        state13 = np.r_[data.qpos, data.qvel].copy()
        matrix = np.empty(9)
        mujoco.mju_quat2Mat(matrix, data.qpos[3:7])
        clearance = float(data.qpos[2] + np.min(support @ matrix.reshape(3, 3)[2, :]) - floor_z)
        states.append(state13)
        clearances.append(clearance)
        if clearance <= 0.0:
            reason = "GROUND_TOUCH"
            break
        observation = actor_input_v2(
            torch.from_numpy(native_observation45(state13, goal))[None],
            torch.from_numpy(previous.astype(np.float32))[None],
            hover_thrust_N=profile.hover_thrust_N,
            max_rotor_thrust_N=profile.max_rotor_thrust_N,
            rate_limit_rad_s=RATE_LIMIT_RAD_S,
            observation_time_s=float(data.time),
            command_apply_time_s=max(0.0, float(data.time) - CONTROL_DT_S),
            source_id=EXP_ID, epoch=f"dagger-{round_index}",
            input_kind="SIMULATOR_DEVELOPMENT", profile=profile,
        )
        label = _so3_command(state13, profile, goal)
        observations.append(observation[0].cpu().numpy())
        targets.append(_encode_command(label, profile))
        with torch.no_grad():
            action, hidden = actor(
                observation[None].to(device), hidden,
                torch.tensor([[step == 0]], dtype=torch.bool, device=device),
                torch.ones((1, 1), dtype=torch.bool, device=device),
            )
            physical = decode_action_v2(
                action[0], hover_thrust_N=profile.hover_thrust_N,
                max_rotor_thrust_N=profile.max_rotor_thrust_N,
                rate_limit_rad_s=RATE_LIMIT_RAD_S, profile=profile,
            )[0].cpu().numpy()
        result = allocate_ctbr_v2(
            profile, physical, data.qvel[3:6], rate_limit_rad_s=RATE_LIMIT_RAD_S
        )
        commands.append(np.r_[data.time, physical])
        data.ctrl[:] = result.target_thrust_N
        previous = physical
        mujoco.mj_step(world.model, data, nstep=world.substeps)
    status = "PASS" if _is_pass(states, clearances) else "FAIL"
    np.savez_compressed(
        trace_path, states=np.asarray(states), observations=np.asarray(observations),
        target_raw=np.asarray(targets), commands=np.asarray(commands),
        cad_hull_clearance_m=np.asarray(clearances), floor_z=floor_z,
        dt=PHYSICS_DT_S,
    )
    return {
        "status": status, "reason": reason, "samples": len(observations),
        "trace": str(trace_path.relative_to(ROOT)),
        "trace_sha256": digest(trace_path), "allocation_veto": False,
    }


def _load_actor_checkpoint(path: Path, device: str) -> RecurrentActor:
    checkpoint = torch.load(path, map_location=device, weights_only=True)
    if checkpoint.get("interface_version") != INTERFACE_VERSION:
        raise ValueError(f"Unexpected checkpoint interface in {path}")
    actor = RecurrentActor(initial_std=0.18).to(device)
    actor.load_state_dict(checkpoint["actor"])
    return actor


def run_stage1(output: Path, *, new_teacher_episodes: int = 200,
               dagger_episodes: int = 32, bc_epochs: int = 35,
               dagger_epochs: int = 18, batch_size: int = 32,
               device: str = "cuda:0") -> dict:
    output = output.resolve()
    output.mkdir(parents=True, exist_ok=True)
    traces = output / "demonstration-traces"
    traces.mkdir(parents=True, exist_ok=True)
    source_output = ROOT / ".agents/runs/recovery-local-20261130/rm2_training/rm2-exp03b"
    source_metadata = json.loads((source_output / "stage1_metadata.json").read_text())
    dataset = []
    source_receipts = []
    for receipt in source_metadata["teacher_receipts"]:
        if receipt["status"] != "PASS":
            continue
        source_trace = ROOT / receipt["trace"]
        target_trace = traces / f"source_{Path(receipt['trace']).name}"
        shutil.copy2(source_trace, target_trace)
        _append_dataset(dataset, target_trace, int(receipt["episode"]))
        source_receipts.append({
            "source_trace": str(source_trace.relative_to(ROOT)),
            "trace": str(target_trace.relative_to(ROOT)),
            "trace_sha256": digest(target_trace), "status": "PASS",
            "episode": receipt["episode"], "family": receipt["family"],
        })
    if len(dataset) != 170:
        raise RuntimeError(f"Expected 170 exp03b PASS traces, got {len(dataset)}")
    profile = load_profile()
    with np.load(SUPPORT_PATH) as arrays:
        support = np.asarray(arrays["vertices_body_m"], dtype=float)
    recipes = _exp05_recipes(new_teacher_episodes)
    new_receipts = []
    for episode, recipe in enumerate(recipes):
        trace = traces / f"teacher_exp05_{episode:04d}.npz"
        receipt = _teacher_rollout(recipe, profile, support, trace)
        receipt.update({"episode": episode, "family": recipe["family"],
                        "tilt_deg": float(np.linalg.norm(recipe["euler_deg"])),
                        "clearance_m": recipe["clearance_m"],
                        "max_speed_m_s": float(np.linalg.norm(recipe["velocity_m_s"])),
                        "max_rate_rad_s": float(np.linalg.norm(recipe["body_rate_rad_s"]))})
        new_receipts.append(receipt)
        if receipt["status"] == "PASS":
            _append_dataset(dataset, trace, 20000 + episode)
    if not dataset:
        raise RuntimeError("Stage 1 produced no training sequences")
    actor = _load_actor_checkpoint(BC_SOURCE, device)
    optimizer = torch.optim.Adam(actor.parameters(), lr=2e-4)
    actor, loss_history, optimizer = _train_actor(
        dataset, profile, bc_epochs, 5e-5, SEED, actor=actor,
        optimizer=optimizer, batch_size=batch_size, device=device,
    )
    dagger_receipts = []
    rng = np.random.default_rng(SEED + 1000)
    for round_index in range(1, 3):
        actor.eval()
        for episode in range(dagger_episodes):
            recipe = recipes[int(rng.integers(0, len(recipes)))]
            trace = traces / f"dagger{round_index}_{episode:04d}.npz"
            receipt = _dagger_rollout(recipe, actor, profile, support, trace, round_index)
            receipt.update({"round": round_index, "episode": episode,
                            "family": recipe["family"]})
            dagger_receipts.append(receipt)
            _append_dataset(dataset, trace, 30000 + round_index * 1000 + episode)
        actor, losses, optimizer = _train_actor(
            dataset, profile, dagger_epochs, 5e-5, SEED + round_index,
            actor=actor, optimizer=optimizer, batch_size=batch_size, device=device,
        )
        loss_history.extend(losses)
    checkpoint = output / "candidate_v2_bc.pt"
    state = {key: value.detach().cpu() for key, value in actor.state_dict().items()}
    torch.save({
        "interface_version": INTERFACE_VERSION, "experiment_id": EXP_ID,
        "stage": "offline_bc_dagger_cuda", "architecture_candidate": True,
        "rate_limit_rad_s": RATE_LIMIT_RAD_S,
        "profile_sha256": profile.profile_sha256, "actor": state,
        "seed": SEED, "batch_size": batch_size, "full_sequence": True,
        "init_checkpoint": str(BC_SOURCE.relative_to(ROOT)),
    }, checkpoint)
    metadata = {
        "experiment_id": EXP_ID, "architecture_candidate": True,
        "seed": SEED, "interface_version": INTERFACE_VERSION,
        "device": str(device), "batch_size": batch_size, "full_sequence": True,
        "source_experiment": "rm2-exp03b",
        "source_checkpoint": str(BC_SOURCE.relative_to(ROOT)),
        "source_checkpoint_sha256": BC_SOURCE_SHA256,
        "source_teacher_pass_episodes": len(source_receipts),
        "new_teacher_episodes": new_teacher_episodes,
        "new_teacher_pass_episodes": sum(row["status"] == "PASS" for row in new_receipts),
        "new_teacher_families": sorted({row["family"] for row in new_receipts}),
        "bc_epochs": bc_epochs, "dagger_epochs": dagger_epochs,
        "dagger_rounds": 2, "dagger_episodes_per_round": dagger_episodes,
        "dataset_episodes": len(dataset),
        "transitions": int(sum(len(item[0]) for item in dataset)),
        "source_teacher_receipts": source_receipts,
        "teacher_receipts": new_receipts,
        "dagger_receipts": dagger_receipts, "loss_history": loss_history,
        "checkpoint": str(checkpoint.relative_to(ROOT)),
        "checkpoint_sha256": digest(checkpoint),
        "profile_sha256": profile.profile_sha256,
        "frozen_actor_sha256": FROZEN_ACTOR_SHA256,
        "allocation_veto": False,
    }
    (output / "stage1_metadata.json").write_text(json.dumps(metadata, indent=2) + "\n")
    with (output / "teacher_receipts.csv").open("w", newline="") as stream:
        fields = sorted({key for row in new_receipts for key in row})
        writer = csv.DictWriter(stream, fieldnames=fields)
        writer.writeheader()
        writer.writerows(new_receipts)
    return metadata


class Exp05Env(Exp04Env):
    """IsaacFlight reset distribution for high translation and feasible overturns."""

    def _sample_states(self, count: int | None = None):
        n = self.num_envs if count is None else int(count)
        state = np.zeros((n, 13), dtype=np.float64)
        rng = self.rng
        regime = rng.integers(0, 4, size=n)
        high = regime == 1
        large = regime >= 2
        tilt = np.zeros(n, dtype=np.float64)
        tilt[regime == 0] = rng.uniform(0.0, math.radians(35.0), (regime == 0).sum())
        tilt[high] = rng.uniform(0.0, math.radians(65.0), high.sum())
        tilt[regime == 2] = rng.uniform(math.radians(60.0), math.radians(120.0), (regime == 2).sum())
        tilt[large] = rng.uniform(math.radians(140.0), math.radians(180.0), large.sum())
        axis = rng.normal(size=(n, 3))
        axis[:, 2] *= 0.2
        axis /= np.linalg.norm(axis, axis=1, keepdims=True)
        clearance = np.empty(n, dtype=np.float64)
        clearance[regime == 0] = rng.uniform(0.25, 1.0, (regime == 0).sum())
        clearance[high] = rng.uniform(0.35, 1.5, high.sum())
        clearance[regime == 2] = rng.uniform(0.75, 1.8, (regime == 2).sum())
        clearance[large] = rng.uniform(1.3, 2.3, large.sum())
        large_indices = np.flatnonzero(large)
        for position, index in enumerate(large_indices):
            if position % 8 == 0:
                tilt[index] = math.radians(180.0)
                axis[index] = (1.0, 0.0, 0.0)
                clearance[index] = 2.0
            elif position % 8 == 1:
                tilt[index] = math.radians(150.0)
                axis[index] = (1.0, 0.0, 0.0)
                clearance[index] = 2.0
        state[:, 3:7] = np.column_stack((
            np.cos(tilt / 2.0), axis * np.sin(tilt / 2.0)[:, None]
        ))
        state[:, :2] = rng.uniform(-0.2, 0.2, (n, 2))
        state[high, 7] = rng.uniform(-2.5, 2.5, high.sum())
        state[high, 8] = rng.uniform(-2.5, 2.5, high.sum())
        state[high, 9] = rng.uniform(-1.5, -0.2, high.sum())
        state[~high, 7:10] = rng.normal(0.0, 0.3, ((~high).sum(), 3))
        state[~high, 9] -= rng.uniform(0.0, 0.6, (~high).sum())
        state[:, 10:13] = rng.normal(0.0, 0.5, (n, 3))
        rate_values = rng.choice((-10.0, -8.0, -6.0, 6.0, 8.0, 10.0), large.sum())
        state[large, 10:13] = 0.0
        state[large, 10] = rate_values
        state[regime == 2, 10:13] += rng.normal(0.0, 3.0, ((regime == 2).sum(), 3))
        rotation = rotation_matrix(state[:, 3:7])
        support_z = np.einsum("nij,kj->nki", rotation, self.cad_vertices_body_m)[..., 2].min(axis=1)
        state[:, 2] = clearance - support_z
        hover = self.profile.hover_motor_thrust_N
        spread = rng.uniform(-0.15, 0.15, (n, 4))
        spread -= spread.mean(axis=1, keepdims=True)
        lag_scale = rng.uniform(0.75, 1.25, (n, 1))
        held = np.clip(hover[None, :] + spread, 0.0, self.profile.max_rotor_thrust_N)
        actual = np.clip(hover[None, :] + lag_scale * spread, 0.0, self.profile.max_rotor_thrust_N)
        goal = state[:, :3].copy()
        perturb = rng.random(n) < 0.20
        goal[perturb, :2] += rng.uniform(-0.15, 0.15, (perturb.sum(), 2))
        goal[perturb, 2] += rng.uniform(-0.08, 0.08, perturb.sum())
        return state, actual, held, goal


def _load_actor(path: Path, device: torch.device, *, frozen: bool) -> RecurrentActor:
    checkpoint = torch.load(path, map_location=device, weights_only=True)
    if checkpoint.get("interface_version") != INTERFACE_VERSION or "actor" not in checkpoint:
        raise ValueError(f"Not an R-M2 v2 actor checkpoint: {path}")
    actor = RecurrentActor(initial_std=0.16).to(device)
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
        initial_std=0.16, device=str(device_obj),
    )
    bc_actor = RecurrentActor(initial_std=0.16).to(device_obj)
    for parameter in bc_actor.parameters():
        parameter.requires_grad_(False)
    t, b = 4, 2
    observations = torch.zeros(t, b, 49, device=device_obj)
    observations[:, :, :30] = observations[:, :, :3].repeat(1, 1, 10)
    starts = torch.zeros(t, b, dtype=torch.bool, device=device_obj)
    starts[0] = True
    valid = torch.ones_like(starts)
    actions = torch.zeros(t, b, 4, device=device_obj)
    old_log_prob = log_prob(actions, torch.zeros_like(actions), learner.actor.log_std)
    old_values = torch.zeros(t, b, device=device_obj)
    rewards = torch.zeros(t, b, device=device_obj)
    terminal = torch.zeros(t, b, dtype=torch.bool, device=device_obj)
    initial = torch.zeros(b, HIDDEN, device=device_obj)
    batch = learner.prepare_batch(
        observations, starts, valid, actions, old_log_prob, old_values,
        old_values, rewards, terminal, terminal, burn_in=0,
        initial_actor_hidden=initial, initial_critic_hidden=initial.clone(),
    )
    metrics = learner.update(batch, bc_actor=bc_actor, bc_anchor_weight=0.045)
    if not torch.isfinite(metrics).all():
        raise FloatingPointError("rm2-exp05 tensor smoke produced nonfinite metrics")
    return {"status": "PASS", "device": str(learner.device),
            "metrics": metrics.detach().cpu().tolist()}


def train(args) -> dict:
    output = Path(args.output)
    output.mkdir(parents=True, exist_ok=True)
    profile = load_profile()
    bc_hash = digest(Path(args.bc_checkpoint))
    if args.bc_checkpoint == str(BC_SOURCE) and bc_hash != BC_SOURCE_SHA256:
        raise RuntimeError("exp03b BC source hash changed")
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
    initial = torch.load(args.bc_checkpoint, map_location=learner.device, weights_only=True)
    learner.actor.load_state_dict(initial["actor"])
    bc_actor = _load_actor(Path(args.bc_checkpoint), learner.device, frozen=True)
    for group in learner.actor_opt.param_groups:
        group["lr"] = args.actor_learning_rate
    env = Exp05Env(profile, args.envs, SEED, experiment_id=EXP_ID)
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
        starts_batch = torch.stack(starts)
        batch = learner.prepare_batch(
            torch.stack(observations), starts_batch, torch.ones_like(starts_batch),
            torch.stack(actions), torch.stack(log_probs), torch.stack(values),
            torch.stack(next_values), torch.stack(rewards), torch.stack(terminateds),
            torch.stack(truncateds), burn_in=0,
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
            raise FloatingPointError("Nonfinite rm2-exp05 training metrics")
        actor_state = actor_checkpoint_state(learner, profile, EXP_ID, Path(args.bc_checkpoint))
        actor_state.update({"bc_anchor_weight": args.bc_anchor_weight,
                            "curriculum": "high_velocity_feasible_overturn_v1",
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
    actor_state = actor_checkpoint_state(learner, profile, EXP_ID, Path(args.bc_checkpoint))
    actor_state.update({"bc_anchor_weight": args.bc_anchor_weight,
                        "curriculum": "high_velocity_feasible_overturn_v1",
                        "seed": SEED, "updates": len(rows)})
    if rows:
        torch.save(actor_state, candidate)
    final = {
        "experiment_id": EXP_ID, "architecture_candidate": True,
        "status": "PASS" if rows else "NO_UPDATE",
        "interface_version": INTERFACE_VERSION,
        "rate_limit_rad_s": RATE_LIMIT_RAD_S, "seed": SEED,
        "frozen_actor_sha256": FROZEN_ACTOR_SHA256,
        "bc_checkpoint": str(Path(args.bc_checkpoint).resolve().relative_to(ROOT)),
        "bc_checkpoint_sha256": bc_hash,
        "critic_warmup_updates": args.critic_warmup_updates,
        "actor_updates_requested": args.updates, "total_updates": len(rows),
        "transitions": rows[-1]["transitions"] if rows else 0,
        "wall_clock_s": time.perf_counter() - started,
        "max_minutes": args.max_minutes, "envs": args.envs,
        "rollout_steps": args.rollout_steps, "epochs": args.epochs,
        "minibatches": args.minibatches, "learning_rate": args.learning_rate,
        "actor_learning_rate": args.actor_learning_rate, "clip": args.clip,
        "initial_std": args.initial_std,
        "freeze_log_std_updates": args.freeze_log_std_updates,
        "bc_anchor_weight": args.bc_anchor_weight,
        "curriculum": "high_velocity_feasible_overturn_v1",
        "best_proxy_score": best_proxy, "interface_preflight": interface,
        "allocation_veto": False, "training_rows": rows,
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
    parser.add_argument("--stage1", action="store_true")
    parser.add_argument("--smoke", action="store_true")
    parser.add_argument("--plant-smoke", action="store_true")
    parser.add_argument("--output", type=Path, default=OUTPUT)
    parser.add_argument("--new-teacher-episodes", type=int, default=200)
    parser.add_argument("--dagger-episodes", type=int, default=32)
    parser.add_argument("--bc-epochs", type=int, default=35)
    parser.add_argument("--dagger-epochs", type=int, default=18)
    parser.add_argument("--batch-size", type=int, default=32)
    parser.add_argument("--device", default="cuda:0")
    parser.add_argument("--experiment-id", default=EXP_ID)
    parser.add_argument("--bc-checkpoint", type=Path, default=BC_SOURCE)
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
    parser.add_argument("--bc-anchor-weight", type=float, default=0.045)
    parser.add_argument("--checkpoint-every", type=int, default=32)
    parser.add_argument("--max-minutes", type=float, default=30.0)
    args = parser.parse_args()
    if args.stage1:
        result = run_stage1(
            args.output, new_teacher_episodes=args.new_teacher_episodes,
            dagger_episodes=args.dagger_episodes, bc_epochs=args.bc_epochs,
            dagger_epochs=args.dagger_epochs, batch_size=args.batch_size,
            device=args.device,
        )
        print(json.dumps(result, indent=2))
        return 0
    if args.updates > 192 or args.actor_learning_rate > 3e-5:
        raise ValueError("rm2-exp05 budget or actor learning rate exceeds the registered bound")
    if args.smoke:
        device = "cuda:0" if torch.cuda.is_available() else "cpu"
        result = _tensor_smoke(device)
        if args.plant_smoke:
            from isaaclab.app import AppLauncher
            AppLauncher(headless=True)
            profile = load_profile()
            env = Exp05Env(profile, 2, SEED, experiment_id=EXP_ID)
            observation = env.observation(device=torch.device(device))
            next_observation, reward, terminated, info = env.step(
                torch.zeros(2, 4, device=torch.device(device))
            )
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
