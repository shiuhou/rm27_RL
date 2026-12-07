"""R-M2 ``rm2-exp03`` multi-axis BC and bounded DAgger Stage 1.

The teacher is the deterministic Faessler-style SO(3) controller used by the
existing physical-upper-bound study.  Only teacher trajectories that complete
the horizon with the Recovery acceptance envelope are admitted to the initial
BC set.  DAgger rounds then label states visited by the current policy without
providing teacher actions at evaluation time.
"""

from __future__ import annotations

import argparse
import csv
import hashlib
import json
import shutil
from pathlib import Path

import mujoco
import numpy as np
import torch
from scipy.spatial.transform import Rotation

from .asset import ROOT
from .flight import load_profile
from .flight_native import NativeFlight
from .recovery_native import native_observation45
from .recovery_v2 import (
    INTERFACE_VERSION,
    actor_input_v2,
    decode_action_v2,
    allocate_ctbr_v2,
)
from .recurrent_full_task import HIDDEN, RecurrentActor
from .rm2_exp02 import _encode_command, _so3_command


EXP_ID = "rm2-exp03"
EXP_ID_B = "rm2-exp03b"
SEED = 20261207
RATE_LIMIT_RAD_S = 15.0
PHYSICS_DT_S = 0.001
CONTROL_DT_S = 0.005
HORIZON_STEPS = 600
ACTOR_SHA256 = "da3456c8159c53e2998bffe08b8844eb55bf00bf235f1643ee12dbe28e2d591b"
SUPPORT_PATH = ROOT / ".agents/runs/recovery-local-20261130/cad-support.npz"
OUTPUT = ROOT / ".agents/runs/recovery-local-20261130/rm2_training/rm2-exp03"
OUTPUT_B = ROOT / ".agents/runs/recovery-local-20261130/rm2_training/rm2-exp03b"


def digest(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def _initial_state(recipe: dict, support: np.ndarray):
    rotation = Rotation.from_euler("xyz", recipe["euler_deg"], degrees=True)
    quat = rotation.as_quat()[[3, 0, 1, 2]]
    position = np.asarray(recipe["position_m"], dtype=float)
    state = np.r_[position, quat, recipe["velocity_m_s"], recipe["body_rate_rad_s"]]
    floor_z = float(position[2] + np.min(support @ rotation.as_matrix()[2, :]) - recipe["clearance_m"])
    return state, floor_z


def _recipes() -> list[dict]:
    rng = np.random.default_rng(SEED)
    recipes = []
    families = ("upright", "multi_axis", "overturn", "asymmetric_history")
    for index in range(200):
        family = families[index % len(families)]
        if family == "upright":
            euler = (0.0, 0.0, float(rng.choice((0.0, 45.0, 90.0, 180.0))))
            rate = np.array([0.0, 0.0, rng.choice((-6.0, 0.0, 6.0))])
        elif family == "multi_axis":
            euler = tuple(rng.choice((-1.0, 1.0)) * rng.choice((30.0, 45.0, 60.0), 3))
            rate = rng.choice((-6.0, 0.0, 6.0), 3)
        elif family == "overturn":
            euler = tuple(rng.choice((-1.0, 1.0)) * rng.choice((90.0, 120.0, 150.0, 180.0), 3))
            rate = rng.choice((-6.0, 0.0, 6.0), 3)
        else:
            euler = tuple(rng.choice((-1.0, 1.0)) * rng.choice((45.0, 90.0, 150.0), 3))
            rate = rng.choice((-6.0, 0.0, 6.0), 3)
        spread = rng.uniform(-0.15, 0.15, 4) if family == "asymmetric_history" else np.zeros(4)
        spread -= spread.mean()
        recipes.append({
            "family": family,
            "euler_deg": np.asarray(euler, dtype=float),
            "clearance_m": float(rng.uniform(0.25, 2.0)),
            "position_m": np.asarray([rng.uniform(-0.15, 0.15), rng.uniform(-0.15, 0.15), rng.uniform(0.15, 0.40)]),
            "velocity_m_s": rng.uniform(-0.5, 0.5, 3),
            "body_rate_rad_s": np.asarray(rate, dtype=float),
            "spread_N": spread,
        })
    return recipes


def _is_pass(states: list[np.ndarray], clearances: list[float]) -> bool:
    if len(states) != HORIZON_STEPS or min(clearances, default=-1.0) <= 0.0:
        return False
    values = np.asarray(states)
    quat = values[:, 3:7][:, [1, 2, 3, 0]]
    matrices = Rotation.from_quat(quat).as_matrix()
    tilt = np.degrees(np.arccos(np.clip(matrices[:, 2, 2], -1.0, 1.0)))
    tail = np.arange(len(values)) * CONTROL_DT_S >= HORIZON_STEPS * CONTROL_DT_S - 0.5
    return bool(np.all(tilt[tail] <= 25.0) and
                np.all(np.linalg.norm(values[tail, 7:10], axis=1) <= 1.0) and
                np.all(np.linalg.norm(values[tail, 10:13], axis=1) <= 1.0))


def _teacher_rollout(recipe, profile, support, trace_path: Path, *, label_prefix: str = "teacher"):
    state, floor_z = _initial_state(recipe, support)
    world = NativeFlight(profile, 1)
    world.reset(state[None])
    data = world.data[0]
    spread = recipe["spread_N"]
    if np.any(np.abs(spread) > 0.0):
        data.act[:] = np.clip(profile.hover_motor_thrust_N + spread, 0.0, profile.max_rotor_thrust_N)
        data.ctrl[:] = np.clip(profile.hover_motor_thrust_N - spread, 0.0, profile.max_rotor_thrust_N)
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
            hover_thrust_N=profile.hover_thrust_N, max_rotor_thrust_N=profile.max_rotor_thrust_N,
            rate_limit_rad_s=RATE_LIMIT_RAD_S, observation_time_s=float(data.time),
            command_apply_time_s=max(0.0, float(data.time) - CONTROL_DT_S), source_id=EXP_ID,
            epoch=label_prefix, input_kind="SIMULATOR_DEVELOPMENT", profile=profile,
        )[0].numpy()
        command = _so3_command(state13, profile, goal)
        observations.append(observation)
        targets.append(_encode_command(command, profile))
        commands.append(np.r_[data.time, command])
        collective = np.clip(command[0], 0.0, 4.0 * profile.max_rotor_thrust_N)
        setpoint = np.clip(command[1:], -RATE_LIMIT_RAD_S, RATE_LIMIT_RAD_S)
        angular_accel = profile.rate_gain_per_s * (setpoint - data.qvel[3:6])
        torque = angular_accel @ profile.inertia_kg_m2.T + np.cross(data.qvel[3:6], data.qvel[3:6] @ profile.inertia_kg_m2.T)
        requested = np.r_[collective, torque] @ profile.inverse_mixer.T
        data.ctrl[:] = np.clip(requested, 0.0, profile.max_rotor_thrust_N)
        previous = command
        mujoco.mj_step(world.model, data, nstep=world.substeps)
    status = "PASS" if _is_pass(states, clearances) else "FAIL"
    np.savez_compressed(trace_path, states=np.asarray(states), observations=np.asarray(observations),
                        target_raw=np.asarray(targets), commands=np.asarray(commands),
                        cad_hull_clearance_m=np.asarray(clearances), floor_z=floor_z,
                        dt=PHYSICS_DT_S)
    return {"reason": reason, "status": status, "samples": len(observations),
            "trace": str(trace_path.relative_to(ROOT)), "trace_sha256": digest(trace_path),
            "allocation_veto": False}


def _policy_rollout(recipe, actor, profile, support, trace_path: Path, round_index: int,
                    *, experiment_id: str = EXP_ID):
    state, floor_z = _initial_state(recipe, support)
    world = NativeFlight(profile, 1)
    world.reset(state[None])
    data = world.data[0]
    spread = recipe["spread_N"]
    data.act[:] = np.clip(profile.hover_motor_thrust_N + spread, 0.0, profile.max_rotor_thrust_N)
    data.ctrl[:] = np.clip(profile.hover_motor_thrust_N - spread, 0.0, profile.max_rotor_thrust_N)
    mujoco.mj_forward(world.model, data)
    goal = state[:3].copy()
    previous = np.array([profile.hover_thrust_N, 0.0, 0.0, 0.0])
    device = next(actor.parameters()).device
    hidden = torch.zeros(1, HIDDEN, device=device)
    observations, targets, states, clearances, commands = [], [], [], [], []
    reason = "TIME"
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
            hover_thrust_N=profile.hover_thrust_N, max_rotor_thrust_N=profile.max_rotor_thrust_N,
            rate_limit_rad_s=RATE_LIMIT_RAD_S, observation_time_s=float(data.time),
            command_apply_time_s=max(0.0, float(data.time) - CONTROL_DT_S), source_id=experiment_id,
            epoch=f"dagger-{round_index}", input_kind="SIMULATOR_DEVELOPMENT", profile=profile,
        )
        label = _so3_command(state13, profile, goal)
        observations.append(observation[0].cpu().numpy())
        targets.append(_encode_command(label, profile))
        with torch.no_grad():
            action, hidden = actor(observation[None].to(device), hidden,
                                   torch.tensor([[step == 0]], device=device),
                                   torch.ones((1, 1), dtype=torch.bool, device=device))
            physical = decode_action_v2(action[0], hover_thrust_N=profile.hover_thrust_N,
                                        max_rotor_thrust_N=profile.max_rotor_thrust_N,
                                        rate_limit_rad_s=RATE_LIMIT_RAD_S, profile=profile)[0].cpu().numpy()
        result = allocate_ctbr_v2(profile, physical, data.qvel[3:6], rate_limit_rad_s=RATE_LIMIT_RAD_S)
        commands.append(np.r_[data.time, physical])
        data.ctrl[:] = result.target_thrust_N
        previous = physical
        mujoco.mj_step(world.model, data, nstep=world.substeps)
    status = "PASS" if _is_pass(states, clearances) else "FAIL"
    np.savez_compressed(trace_path, states=np.asarray(states), observations=np.asarray(observations),
                        target_raw=np.asarray(targets), commands=np.asarray(commands),
                        cad_hull_clearance_m=np.asarray(clearances), floor_z=floor_z,
                        dt=PHYSICS_DT_S)
    return {"reason": reason, "status": status, "samples": len(observations),
            "trace": str(trace_path.relative_to(ROOT)), "trace_sha256": digest(trace_path),
            "allocation_veto": False}


def _append_dataset(dataset: list[tuple[np.ndarray, np.ndarray, int]], trace_path: Path, episode_id: int):
    with np.load(trace_path) as trace:
        if len(trace["observations"]):
            dataset.append((np.asarray(trace["observations"], dtype=np.float32),
                            np.asarray(trace["target_raw"], dtype=np.float32), episode_id))


def _padded_sequence_batch(dataset, indices, device):
    """Pad complete trajectories while preserving every 5 ms recurrent step."""
    selected = [dataset[int(index)] for index in indices]
    length = max(len(item[0]) for item in selected)
    batch_size = len(selected)
    observations = np.zeros((length, batch_size, 49), dtype=np.float32)
    targets = np.zeros((length, batch_size, 4), dtype=np.float32)
    valid = np.zeros((length, batch_size), dtype=bool)
    for column, (episode_observations, episode_targets, _) in enumerate(selected):
        count = len(episode_observations)
        observations[:count, column] = episode_observations
        targets[:count, column] = episode_targets
        valid[:count, column] = True
    starts = np.zeros_like(valid)
    starts[0] = True
    return (torch.from_numpy(observations).to(device),
            torch.from_numpy(targets).to(device),
            torch.from_numpy(starts).to(device),
            torch.from_numpy(valid).to(device))


def _train_actor(dataset, profile, epochs: int, learning_rate: float, seed: int,
                 *, actor=None, optimizer=None, batch_size: int = 32,
                 device: str = "cpu"):
    del profile
    torch.manual_seed(seed)
    target_device = torch.device(device)
    if target_device.type == "cuda" and not torch.cuda.is_available():
        raise RuntimeError("CUDA is required for full-sequence Stage-1 BC")
    if actor is None:
        actor = RecurrentActor(initial_std=0.18).to(target_device)
    else:
        actor = actor.to(target_device)
    if optimizer is None:
        optimizer = torch.optim.Adam(actor.parameters(), lr=learning_rate)
    else:
        for group in optimizer.param_groups:
            group["lr"] = learning_rate
    losses = []
    actor.train()
    for epoch in range(epochs):
        order = np.random.default_rng(seed + epoch).permutation(len(dataset))
        epoch_losses = []
        for start in range(0, len(order), batch_size):
            obs, target, starts, valid = _padded_sequence_batch(
                dataset, order[start:start + batch_size], target_device
            )
            prediction, _ = actor(obs, torch.zeros(obs.shape[1], HIDDEN, device=target_device), starts, valid)
            bounded = target.tanh()
            weights = 1.0 + 2.0 * bounded.abs()
            mask = valid[..., None].expand_as(prediction)
            loss = (((prediction.tanh() - bounded) ** 2) * weights)[mask].mean()
            optimizer.zero_grad(set_to_none=True)
            loss.backward()
            torch.nn.utils.clip_grad_norm_(actor.parameters(), 1.0)
            optimizer.step()
            epoch_losses.append(float(loss.detach()))
        losses.append(float(np.mean(epoch_losses)))
    return actor, losses, optimizer


def run_stage1(output: Path, episodes: int = 200, dagger_episodes: int = 32, epochs: int = 20) -> dict:
    output = output.resolve()
    output.mkdir(parents=True, exist_ok=True)
    traces = output / "demonstration-traces"
    traces.mkdir(parents=True, exist_ok=True)
    profile = load_profile()
    with np.load(SUPPORT_PATH) as arrays:
        support = np.asarray(arrays["vertices_body_m"], dtype=float)
    recipes = _recipes()
    dataset = []
    receipts = []
    for episode in range(episodes):
        trace = traces / f"teacher_{episode:04d}.npz"
        receipt = _teacher_rollout(recipes[episode % len(recipes)], profile, support, trace)
        receipt.update({"episode": episode, "family": recipes[episode % len(recipes)]["family"]})
        receipts.append(receipt)
        if receipt["status"] == "PASS":
            _append_dataset(dataset, trace, episode)
    if not dataset:
        raise RuntimeError("Stage 1 produced no surviving teacher demonstrations")
    dagger_receipts = []
    actor, loss_history, optimizer = _train_actor(dataset, profile, epochs, 2e-4, SEED)
    actor_cpu = actor
    for round_index in range(1, 3):
        actor.eval()
        for episode in range(dagger_episodes):
            trace = traces / f"dagger{round_index}_{episode:04d}.npz"
            receipt = _policy_rollout(recipes[(episode + round_index * dagger_episodes) % len(recipes)], actor,
                                      profile, support, trace, round_index)
            receipt.update({"round": round_index, "episode": episode})
            dagger_receipts.append(receipt)
            _append_dataset(dataset, trace, 10000 * round_index + episode)
        actor, losses, optimizer = _train_actor(dataset, profile, epochs, 1e-4, SEED + round_index,
                                                actor=actor, optimizer=optimizer)
        loss_history.extend(losses)
        actor_cpu = actor
    checkpoint = output / "candidate_v2_bc.pt"
    torch.save({"interface_version": INTERFACE_VERSION, "experiment_id": EXP_ID,
                "stage": "offline_bc_dagger", "architecture_candidate": True,
                "rate_limit_rad_s": RATE_LIMIT_RAD_S, "profile_sha256": profile.profile_sha256,
                "actor": actor.state_dict(), "seed": SEED}, checkpoint)
    metadata = {"experiment_id": EXP_ID, "architecture_candidate": True, "seed": SEED,
                "interface_version": INTERFACE_VERSION, "episodes_requested": episodes,
                "teacher_pass_episodes": sum(row["status"] == "PASS" for row in receipts),
                "teacher_receipts": receipts, "dagger_receipts": dagger_receipts,
                "dagger_rounds": 2, "dagger_episodes_per_round": dagger_episodes,
                "dataset_episodes": len(dataset), "transitions": int(sum(len(x[0]) for x in dataset)),
                "loss_history": loss_history, "checkpoint": str(checkpoint.relative_to(ROOT)),
                "checkpoint_sha256": digest(checkpoint), "profile_sha256": profile.profile_sha256,
                "frozen_actor_sha256": ACTOR_SHA256, "allocation_veto": False}
    (output / "stage1_metadata.json").write_text(json.dumps(metadata, indent=2) + "\n")
    with (output / "teacher_receipts.csv").open("w", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=["episode", "family", "status", "reason", "samples", "trace", "trace_sha256", "allocation_veto"])
        writer.writeheader()
        writer.writerows(receipts)
    return metadata


def run_stage1b(output: Path, source_output: Path, *, dagger_episodes: int = 32,
                bc_epochs: int = 35, dagger_epochs: int = 18, batch_size: int = 32,
                device: str = "cuda:0") -> dict:
    """GPU full-sequence BC/DAgger using the preserved rm2-exp03 teachers."""
    output = output.resolve()
    source_output = source_output.resolve()
    output.mkdir(parents=True, exist_ok=True)
    traces = output / "demonstration-traces"
    traces.mkdir(parents=True, exist_ok=True)
    source_metadata = json.loads((source_output / "stage1_metadata.json").read_text())
    dataset = []
    receipts = []
    for receipt in source_metadata["teacher_receipts"]:
        if receipt["status"] != "PASS":
            continue
        source_trace = ROOT / receipt["trace"]
        target_trace = traces / Path(receipt["trace"]).name
        shutil.copy2(source_trace, target_trace)
        _append_dataset(dataset, target_trace, int(receipt["episode"]))
        receipts.append({"source_trace": str(source_trace.relative_to(ROOT)),
                         "trace": str(target_trace.relative_to(ROOT)),
                         "trace_sha256": digest(target_trace), "status": "PASS",
                         "episode": receipt["episode"], "family": receipt["family"]})
    if len(dataset) != 170:
        raise RuntimeError(f"Expected 170 preserved PASS teacher traces, got {len(dataset)}")
    profile = load_profile()
    with np.load(SUPPORT_PATH) as arrays:
        support = np.asarray(arrays["vertices_body_m"], dtype=float)
    actor, loss_history, optimizer = _train_actor(
        dataset, profile, bc_epochs, 2e-4, SEED, batch_size=batch_size, device=device
    )
    dagger_receipts = []
    recipes = _recipes()
    for round_index in range(1, 3):
        actor.eval()
        for episode in range(dagger_episodes):
            trace = traces / f"dagger{round_index}_{episode:04d}.npz"
            receipt = _policy_rollout(
                recipes[(episode + round_index * dagger_episodes) % len(recipes)], actor,
                profile, support, trace, round_index, experiment_id=EXP_ID_B
            )
            receipt.update({"round": round_index, "episode": episode})
            dagger_receipts.append(receipt)
            _append_dataset(dataset, trace, 10000 * round_index + episode)
        actor, losses, optimizer = _train_actor(
            dataset, profile, dagger_epochs, 1e-4, SEED + round_index,
            actor=actor, optimizer=optimizer, batch_size=batch_size, device=device
        )
        loss_history.extend(losses)
    checkpoint = output / "candidate_v2_bc.pt"
    state = {key: value.detach().cpu() for key, value in actor.state_dict().items()}
    torch.save({"interface_version": INTERFACE_VERSION, "experiment_id": EXP_ID_B,
                "stage": "offline_bc_dagger_cuda", "architecture_candidate": True,
                "rate_limit_rad_s": RATE_LIMIT_RAD_S, "profile_sha256": profile.profile_sha256,
                "actor": state, "seed": SEED, "device": str(device),
                "batch_size": batch_size, "full_sequence": True}, checkpoint)
    metadata = {"experiment_id": EXP_ID_B, "architecture_candidate": True, "seed": SEED,
                "interface_version": INTERFACE_VERSION, "device": str(device),
                "batch_size": batch_size, "full_sequence": True,
                "source_experiment": "rm2-exp03", "source_teacher_pass_episodes": len(receipts),
                "bc_epochs": bc_epochs, "dagger_epochs": dagger_epochs,
                "dagger_rounds": 2, "dagger_episodes_per_round": dagger_episodes,
                "dataset_episodes": len(dataset),
                "transitions": int(sum(len(item[0]) for item in dataset)),
                "teacher_receipts": receipts, "dagger_receipts": dagger_receipts,
                "loss_history": loss_history, "checkpoint": str(checkpoint.relative_to(ROOT)),
                "checkpoint_sha256": digest(checkpoint), "profile_sha256": profile.profile_sha256,
                "frozen_actor_sha256": ACTOR_SHA256, "allocation_veto": False}
    (output / "stage1_metadata.json").write_text(json.dumps(metadata, indent=2) + "\n")
    return metadata


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--stage1b", action="store_true")
    parser.add_argument("--output", type=Path, default=OUTPUT)
    parser.add_argument("--source-output", type=Path,
                        default=ROOT / ".agents/runs/recovery-local-20261130/rm2_training/rm2-exp03")
    parser.add_argument("--episodes", type=int, default=200)
    parser.add_argument("--dagger-episodes", type=int, default=32)
    parser.add_argument("--epochs", type=int, default=20)
    parser.add_argument("--bc-epochs", type=int, default=35)
    parser.add_argument("--dagger-epochs", type=int, default=18)
    parser.add_argument("--batch-size", type=int, default=32)
    parser.add_argument("--device", default="cpu")
    args = parser.parse_args()
    if args.stage1b:
        result = run_stage1b(args.output, args.source_output, dagger_episodes=args.dagger_episodes,
                             bc_epochs=args.bc_epochs, dagger_epochs=args.dagger_epochs,
                             batch_size=args.batch_size, device=args.device)
    else:
        result = run_stage1(args.output, args.episodes, args.dagger_episodes, args.epochs)
    print(json.dumps(result, indent=2))


if __name__ == "__main__":
    main()
