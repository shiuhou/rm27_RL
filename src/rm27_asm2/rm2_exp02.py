"""R-M2 ``rm2-exp02`` offline Faessler demonstrations and BC warm-start."""

from __future__ import annotations

import argparse
import csv
import hashlib
import json
import math
from pathlib import Path

import mujoco
import numpy as np
import torch
from scipy.spatial.transform import Rotation

from .asset import ROOT
from .flight import load_profile
from .flight_native import NativeFlight
from .recovery_native import native_observation45
from .recovery_v2 import actor_input_v2, INTERFACE_VERSION
from .recurrent_full_task import HIDDEN, RecurrentActor


EXP_ID = "rm2-exp02"
SEED = 20261206
RATE_LIMIT_RAD_S = 15.0
PHYSICS_DT_S = 0.001
CONTROL_DT_S = 0.005
HORIZON_STEPS = 600
ACTOR_SHA256 = "da3456c8159c53e2998bffe08b8844eb55bf00bf235f1643ee12dbe28e2d591b"
OUTPUT = ROOT / ".agents/runs/recovery-local-20261130/rm2_training/rm2-exp02"
SUPPORT_PATH = ROOT / ".agents/runs/recovery-local-20261130/cad-support.npz"


def digest(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def _initial_state(tilt_deg: float, rate: float, clearance: float, support: np.ndarray):
    quat = Rotation.from_euler("xyz", [tilt_deg, 0.0, 0.0], degrees=True).as_quat()[[3, 0, 1, 2]]
    state = np.r_[np.zeros(3), quat, [0.0, 0.0, -0.5], [rate, 0.0, 0.0]]
    rotation = Rotation.from_quat(quat[[1, 2, 3, 0]]).as_matrix()
    floor_z = float(np.min(support @ rotation[2, :]) - clearance)
    return state, floor_z


def _recipes() -> list[dict]:
    recipes = []
    cases = (
        ("upright_low_clearance", (0.0, 20.0, 45.0), (0.5, 0.375)),
        ("mid_tilt", (60.0, 90.0), (0.5, 1.0)),
        ("overturn", (120.0, 150.0, 180.0), (1.0, 2.0)),
        ("asymmetric_history", (45.0, 90.0, 150.0), (0.5, 1.0)),
    )
    for family, tilts, clearances in cases:
        for tilt in tilts:
            for clearance in clearances:
                for rate in (-6.0, 0.0, 6.0):
                    spread = None
                    if family == "asymmetric_history":
                        spread = 0.15 if rate >= 0 else -0.15
                    recipes.append({"family": family, "tilt_deg": tilt, "clearance_m": clearance,
                                    "body_rate_rad_s": rate, "spread_N": spread})
    return recipes


def _so3_command(state, profile, target_position):
    position, quaternion = state[:3], state[3:7]
    velocity, body_rate = state[7:10], state[10:13]
    current = Rotation.from_quat(quaternion[[1, 2, 3, 0]])
    rotation = current.as_matrix()
    desired_accel = np.array([0.0, 0.0, profile.gravity_m_s2])
    desired_accel += 4.0 * (target_position - position) - 3.5 * velocity
    if np.linalg.norm(desired_accel) < 1e-12:
        desired_accel = np.array([0.0, 0.0, profile.gravity_m_s2])
    desired_z = desired_accel / np.linalg.norm(desired_accel)
    heading = np.array([1.0, 0.0, 0.0])
    desired_x = heading - desired_z * np.dot(heading, desired_z)
    if np.linalg.norm(desired_x) < 1e-8:
        heading = np.array([0.0, 1.0, 0.0])
        desired_x = heading - desired_z * np.dot(heading, desired_z)
    desired_x /= np.linalg.norm(desired_x)
    desired_y = np.cross(desired_z, desired_x)
    desired = Rotation.from_matrix(np.column_stack((desired_x, desired_y, desired_z)))
    error_world = (desired * current.inv()).as_rotvec()
    error_body = current.inv().apply(error_world)
    rates = np.clip(8.0 * error_body - 0.8 * body_rate, -RATE_LIMIT_RAD_S, RATE_LIMIT_RAD_S)
    collective = profile.mass_kg * float(np.dot(desired_accel, rotation[:, 2]))
    return np.r_[np.clip(collective, 0.0, 4.0 * profile.max_rotor_thrust_N), rates]


def _encode_command(command, profile):
    command = np.asarray(command, dtype=float)
    full = 4.0 * profile.max_rotor_thrust_N
    collective = command[0]
    if collective < profile.hover_thrust_N:
        normalized_collective = collective / profile.hover_thrust_N - 1.0
    elif collective > profile.hover_thrust_N:
        normalized_collective = (collective - profile.hover_thrust_N) / (full - profile.hover_thrust_N)
    else:
        normalized_collective = 0.0
    normalized = np.r_[command[1:] / RATE_LIMIT_RAD_S, normalized_collective]
    return np.arctanh(np.clip(normalized, -0.999999, 0.999999)).astype(np.float32)


def _run_demo(recipe, profile, support, episode_index, trace_dir):
    state, floor_z = _initial_state(recipe["tilt_deg"], recipe["body_rate_rad_s"], recipe["clearance_m"], support)
    world = NativeFlight(profile, 1)
    world.reset(state[None])
    data = world.data[0]
    spread = recipe["spread_N"]
    if spread is not None:
        delta = np.array([spread, -spread, spread, -spread])
        data.act[:] = np.clip(profile.hover_motor_thrust_N + delta, 0.0, profile.max_rotor_thrust_N)
        data.ctrl[:] = np.clip(profile.hover_motor_thrust_N - delta, 0.0, profile.max_rotor_thrust_N)
        mujoco.mj_forward(world.model, data)
    goal = state[:3].copy()
    previous = np.array([profile.hover_thrust_N, 0.0, 0.0, 0.0])
    observations, targets, states, clearances = [], [], [], []
    commands = []
    reason = "TIME"
    for step in range(HORIZON_STEPS):
        state13 = np.r_[data.qpos, data.qvel].copy()
        matrix = np.empty(9)
        mujoco.mju_quat2Mat(matrix, data.qpos[3:7])
        body_z = matrix.reshape(3, 3)[2, :]
        clearance = float(data.qpos[2] + np.min(support @ body_z) - floor_z)
        states.append(state13)
        clearances.append(clearance)
        if clearance <= 0.0:
            reason = "GROUND_TOUCH"
            break
        observation = actor_input_v2(
            torch.from_numpy(native_observation45(state13, goal))[None],
            torch.from_numpy(previous.astype(np.float32))[None],
            hover_thrust_N=profile.hover_thrust_N, max_rotor_thrust_N=profile.max_rotor_thrust_N,
            rate_limit_rad_s=RATE_LIMIT_RAD_S, observation_time_s=float(data.time),
            command_apply_time_s=max(0.0, float(data.time) - CONTROL_DT_S), source_id=EXP_ID,
            epoch="bc-demonstration", input_kind="SIMULATOR_DEVELOPMENT", profile=profile,
        )[0].numpy()
        command = _so3_command(state13, profile, goal)
        targets.append(_encode_command(command, profile))
        observations.append(observation)
        commands.append(np.r_[data.time, command])
        collective = np.clip(command[:1], 0.0, 4.0 * profile.max_rotor_thrust_N)
        setpoint = np.clip(command[1:], -RATE_LIMIT_RAD_S, RATE_LIMIT_RAD_S)
        angular_accel = profile.rate_gain_per_s * (setpoint - data.qvel[3:6])
        torque = angular_accel @ profile.inertia_kg_m2.T + np.cross(data.qvel[3:6], data.qvel[3:6] @ profile.inertia_kg_m2.T)
        requested = np.r_[collective, torque] @ profile.inverse_mixer.T
        data.ctrl[:] = np.clip(requested, 0.0, profile.max_rotor_thrust_N)
        previous = command
        mujoco.mj_step(world.model, data, nstep=world.substeps)
    trace_path = trace_dir / f"demo_{episode_index:04d}.npz"
    np.savez_compressed(trace_path, states=np.asarray(states), observations=np.asarray(observations),
                        target_raw=np.asarray(targets), commands=np.asarray(commands),
                        cad_hull_clearance_m=np.asarray(clearances), floor_z=floor_z,
                        dt=PHYSICS_DT_S)
    return {"episode": episode_index, **recipe, "reason": reason, "samples": len(observations),
            "trace": str(trace_path.relative_to(ROOT)), "trace_sha256": digest(trace_path),
            "allocation_veto": False}


def collect_demonstrations(output: Path, *, episodes: int = 64) -> dict:
    output = output.resolve()
    output.mkdir(parents=True, exist_ok=True)
    trace_dir = output / "demonstration-traces"
    trace_dir.mkdir(parents=True, exist_ok=True)
    profile = load_profile()
    with np.load(SUPPORT_PATH) as arrays:
        support = np.asarray(arrays["vertices_body_m"], dtype=float)
    recipes = _recipes()
    rows = []
    observations, targets, starts, episode_ids = [], [], [], []
    for episode in range(episodes):
        receipt = _run_demo(recipes[episode % len(recipes)], profile, support, episode, trace_dir)
        rows.append(receipt)
        with np.load(ROOT / receipt["trace"]) as trace:
            count = len(trace["observations"])
            observations.append(trace["observations"])
            targets.append(trace["target_raw"])
            starts.append(np.r_[True, np.zeros(max(0, count - 1), dtype=bool)])
            episode_ids.append(np.full(count, episode, dtype=np.int64))
    obs = np.concatenate(observations, axis=0)
    target = np.concatenate(targets, axis=0)
    start = np.concatenate(starts, axis=0)
    ids = np.concatenate(episode_ids, axis=0)
    np.savez_compressed(output / "demonstrations.npz", observations=obs, target_raw=target,
                        episode_start=start, episode_id=ids)
    with (output / "demonstrations.csv").open("w", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
        writer.writeheader(); writer.writerows(rows)
    metadata = {"experiment_id": EXP_ID, "stage": "offline_bc_collection", "seed": SEED,
                "interface_version": INTERFACE_VERSION, "rate_limit_rad_s": RATE_LIMIT_RAD_S,
                "profile_sha256": profile.profile_sha256, "episodes": len(rows),
                "transitions": int(len(obs)), "regimes": sorted({row["family"] for row in rows}),
                "allocation_veto": False, "actor_sha256": ACTOR_SHA256,
                "demonstrations_sha256": digest(output / "demonstrations.npz"),
                "receipts": rows}
    (output / "bc_collection.json").write_text(json.dumps(metadata, indent=2) + "\n")
    return metadata


def _episode_batches(data, batch_size):
    ids = np.unique(data["episode_id"])
    for start in range(0, len(ids), batch_size):
        selected = ids[start:start + batch_size]
        traces = []
        for episode in selected:
            mask = data["episode_id"] == episode
            traces.append((data["observations"][mask], data["target_raw"][mask]))
        length = max(len(obs) for obs, _ in traces)
        batch_obs = np.zeros((length, len(traces), 49), dtype=np.float32)
        batch_target = np.zeros((length, len(traces), 4), dtype=np.float32)
        valid = np.zeros((length, len(traces)), dtype=bool)
        for column, (obs, target) in enumerate(traces):
            batch_obs[:len(obs), column] = obs
            batch_target[:len(target), column] = target
            valid[:len(obs), column] = True
        yield torch.from_numpy(batch_obs), torch.from_numpy(batch_target), torch.from_numpy(valid)


def train_bc(output: Path, *, epochs: int = 80, batch_size: int = 8, learning_rate: float = 3e-4) -> dict:
    output = output.resolve()
    data = dict(np.load(output / "demonstrations.npz"))
    profile = load_profile()
    torch.manual_seed(SEED)
    actor = RecurrentActor(initial_std=0.20)
    optimizer = torch.optim.Adam(actor.parameters(), lr=learning_rate)
    losses = []
    for epoch in range(epochs):
        epoch_losses = []
        for observations, target, valid in _episode_batches(data, batch_size):
            starts = torch.zeros_like(valid)
            starts[0] = True
            prediction, _ = actor(observations, torch.zeros(observations.shape[1], HIDDEN), starts, valid)
            mask = valid[..., None]
            target_bounded = target.tanh()
            weights = 1.0 + 2.0 * target_bounded.abs()
            loss = (((prediction.tanh() - target_bounded) ** 2) * weights)[mask.expand_as(prediction)].mean()
            optimizer.zero_grad(set_to_none=True)
            loss.backward()
            torch.nn.utils.clip_grad_norm_(actor.parameters(), 1.0)
            optimizer.step()
            epoch_losses.append(float(loss.detach()))
        losses.append(float(np.mean(epoch_losses)))
    checkpoint = output / "candidate_v2_bc.pt"
    torch.save({"interface_version": INTERFACE_VERSION, "experiment_id": EXP_ID,
                "stage": "offline_bc", "architecture_candidate": True,
                "rate_limit_rad_s": RATE_LIMIT_RAD_S, "profile_sha256": profile.profile_sha256,
                "actor": actor.state_dict(), "seed": SEED}, checkpoint)
    metadata = {"experiment_id": EXP_ID, "stage": "offline_bc", "architecture_candidate": True,
                "interface_version": INTERFACE_VERSION, "seed": SEED, "epochs": epochs,
                "batch_size": batch_size, "learning_rate": learning_rate,
                "transitions": int(len(data["observations"])), "final_loss": losses[-1],
                "loss_history": losses, "checkpoint": str(checkpoint.relative_to(ROOT)),
                "checkpoint_sha256": digest(checkpoint), "profile_sha256": profile.profile_sha256,
                "frozen_actor_sha256": ACTOR_SHA256, "allocation_veto": False}
    (output / "bc_metadata.json").write_text(json.dumps(metadata, indent=2) + "\n")
    return metadata


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("command", choices=("collect", "bc"))
    parser.add_argument("--output", type=Path, default=OUTPUT)
    parser.add_argument("--episodes", type=int, default=64)
    parser.add_argument("--epochs", type=int, default=80)
    parser.add_argument("--batch-size", type=int, default=8)
    parser.add_argument("--learning-rate", type=float, default=3e-4)
    args = parser.parse_args()
    if args.command == "collect":
        result = collect_demonstrations(args.output, episodes=args.episodes)
    else:
        result = train_bc(args.output, epochs=args.epochs, batch_size=args.batch_size,
                          learning_rate=args.learning_rate)
    print(json.dumps(result, indent=2))


if __name__ == "__main__":
    main()
