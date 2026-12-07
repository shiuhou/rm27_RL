"""Registered R-M2 ``rm2-exp06`` ultra-low-clearance BC and DAgger curriculum.

The experiment starts from the preserved exp05 Stage-1 actor, adds PASS
deterministic demonstrations for ultra-low-clearance braking and motor
preload variation, then runs two closed-loop DAgger rounds on complete 5 ms
recurrent sequences.  It intentionally stops after Stage 1 and performs no
PPO updates.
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


from .asset import ROOT
from .flight import FlightProfile, load_profile
from .flight_native import NativeFlight
from .recovery_native import native_observation45
from .recovery_v2 import (
    INTERFACE_VERSION,
    actor_input_v2,
    allocate_ctbr_v2,
    decode_action_v2,
)
from .recurrent_full_task import HIDDEN, RecurrentActor
from .rm2_exp02 import _encode_command, _so3_command
from .rm2_exp03 import (
    _append_dataset,
    _initial_state,
    _is_pass,
    _train_actor,
)
from .rm2_exp05 import Exp05Env


EXP_ID = "rm2-exp06"
SEED = 20261210
RATE_LIMIT_RAD_S = 15.0
PHYSICS_DT_S = 0.001
CONTROL_DT_S = 0.005
HORIZON_STEPS = 600
BC_SOURCE = ROOT / ".agents/runs/recovery-local-20261130/rm2_training/rm2-exp05/candidate_v2_bc.pt"
BC_SOURCE_SHA256 = "4714f21fcf0062900dc54a71c2b217cc8744c054c8a9b187fea956aeda0b2f96"
FROZEN_ACTOR_SHA256 = "da3456c8159c53e2998bffe08b8844eb55bf00bf235f1643ee12dbe28e2d591b"
SUPPORT_PATH = ROOT / ".agents/runs/recovery-local-20261130/cad-support.npz"
OUTPUT = ROOT / ".agents/runs/recovery-local-20261130/rm2_training/rm2-exp06"


def digest(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def _balanced_spread(rng: np.random.Generator, scale: float = 0.15) -> np.ndarray:
    spread = rng.uniform(-scale, scale, 4)
    spread -= spread.mean()
    return spread / max(1.0, np.abs(spread).max() / scale)


def _exp06_recipes(count: int = 240) -> list[dict]:
    """Sample a continuous low-clearance family without held-out case resets."""
    rng = np.random.default_rng(SEED)
    recipes = []
    for index in range(count):
        family = "ultra_low_braking" if index % 2 == 0 else "ultra_low_motor_preload"
        tilt = float(rng.uniform(0.0, 65.0))
        euler = np.array([
            rng.choice((-1.0, 1.0)) * tilt,
            0.0,
            rng.uniform(-40.0, 40.0),
        ])
        velocity = np.array([
            rng.uniform(-1.5, 1.5),
            rng.uniform(-1.5, 1.5),
            -rng.uniform(0.5, 1.3),
        ])
        spread = _balanced_spread(rng, scale=0.15)
        recipes.append({
            "family": family,
            "euler_deg": euler,
            "clearance_m": float(rng.uniform(0.14, 0.40)),
            "position_m": np.array([
                rng.uniform(-0.12, 0.12),
                rng.uniform(-0.12, 0.12),
                rng.uniform(0.16, 0.38),
            ]),
            "velocity_m_s": velocity,
            "body_rate_rad_s": rng.uniform(-6.0, 6.0, 3),
            "spread_N": spread,
            "preload_factor": float(rng.uniform(0.75, 1.25)),
            "tau_factor": float(rng.uniform(0.75, 1.25)),
        })
    return recipes


def _set_motor_history(model, data, profile: FlightProfile, recipe: dict) -> None:
    spread = np.asarray(recipe["spread_N"], dtype=float)
    model.actuator_dynprm[:, 0] *= recipe["tau_factor"]
    preload = profile.hover_motor_thrust_N * recipe["preload_factor"]
    data.act[:] = np.clip(preload + spread,
                          0.0, profile.max_rotor_thrust_N)
    data.ctrl[:] = np.clip(preload - spread,
                           0.0, profile.max_rotor_thrust_N)


def _teacher_rollout(recipe: dict, profile: FlightProfile, support: np.ndarray,
                     trace_path: Path, *, experiment_id: str = EXP_ID) -> dict:
    state, floor_z = _initial_state(recipe, support)
    world = NativeFlight(profile, 1)
    world.reset(state[None])
    data = world.data[0]
    _set_motor_history(world.model, data, profile, recipe)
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
        dt=PHYSICS_DT_S, tau_s=world.model.actuator_dynprm[:, 0].copy(),
        preload_factor=recipe["preload_factor"], spread_N=recipe["spread_N"],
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
    _set_motor_history(world.model, data, profile, recipe)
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
        dt=PHYSICS_DT_S, tau_s=world.model.actuator_dynprm[:, 0].copy(),
        preload_factor=recipe["preload_factor"], spread_N=recipe["spread_N"],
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


def run_stage1(output: Path, *, new_teacher_episodes: int = 240,
               dagger_episodes: int = 32, bc_epochs: int = 35,
               dagger_epochs: int = 18, batch_size: int = 32,
               device: str = "cuda:0") -> dict:
    output = output.resolve()
    output.mkdir(parents=True, exist_ok=True)
    traces = output / "demonstration-traces"
    traces.mkdir(parents=True, exist_ok=True)
    source_output = ROOT / ".agents/runs/recovery-local-20261130/rm2_training/rm2-exp05"
    source_metadata = json.loads((source_output / "stage1_metadata.json").read_text())
    dataset = []
    source_receipts = []
    source_rows = source_metadata.get("source_teacher_receipts", [])
    source_rows += [row for row in source_metadata.get("teacher_receipts", [])
                    if row.get("status") == "PASS"]
    for receipt in source_rows:
        if receipt["status"] != "PASS":
            continue
        source_trace = ROOT / receipt["trace"]
        target_trace = traces / f"source_exp05_{len(source_receipts):04d}.npz"
        shutil.copy2(source_trace, target_trace)
        _append_dataset(dataset, target_trace, int(receipt["episode"]))
        source_receipts.append({
            "source_trace": str(source_trace.relative_to(ROOT)),
            "trace": str(target_trace.relative_to(ROOT)),
            "trace_sha256": digest(target_trace), "status": "PASS",
            "episode": receipt["episode"], "family": receipt["family"],
        })
    if len(dataset) != 338:
        raise RuntimeError(f"Expected 338 exp05 PASS traces, got {len(dataset)}")
    profile = load_profile()
    with np.load(SUPPORT_PATH) as arrays:
        support = np.asarray(arrays["vertices_body_m"], dtype=float)
    recipes = _exp06_recipes(new_teacher_episodes)
    new_receipts = []
    for episode, recipe in enumerate(recipes):
        trace = traces / f"teacher_exp06_{episode:04d}.npz"
        receipt = _teacher_rollout(recipe, profile, support, trace)
        receipt.update({"episode": episode, "family": recipe["family"],
                        "tilt_deg": float(abs(recipe["euler_deg"][0])),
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
        "source_experiment": "rm2-exp05",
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
        "held_out_cases": ["P5_0.36", "motor_1.2"],
        "held_out_cases_directly_sampled": False,
        "stage2_ppo_updates": 0,
        "allocation_veto": False,
    }
    (output / "stage1_metadata.json").write_text(json.dumps(metadata, indent=2) + "\n")
    with (output / "teacher_receipts.csv").open("w", newline="") as stream:
        fields = sorted({key for row in new_receipts for key in row})
        writer = csv.DictWriter(stream, fieldnames=fields)
        writer.writeheader()
        writer.writerows(new_receipts)
    return metadata


def _tensor_smoke(device: str) -> dict:
    actor = _load_actor_checkpoint(BC_SOURCE, device)
    with torch.no_grad():
        starts = torch.ones((1, 2), dtype=torch.bool, device=device)
        actions, _ = actor(torch.zeros(1, 2, 49, device=device),
                           torch.zeros(2, HIDDEN, device=device), starts, starts)
    if not torch.isfinite(actions).all():
        raise FloatingPointError("Nonfinite actor output")
    return {"status": "PASS", "device": device, "action_shape": list(actions.shape)}


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--stage1", action="store_true")
    parser.add_argument("--smoke", action="store_true")
    parser.add_argument("--plant-smoke", action="store_true")
    parser.add_argument("--output", type=Path, default=OUTPUT)
    parser.add_argument("--new-teacher-episodes", type=int, default=240)
    parser.add_argument("--dagger-episodes", type=int, default=32)
    parser.add_argument("--bc-epochs", type=int, default=35)
    parser.add_argument("--dagger-epochs", type=int, default=18)
    parser.add_argument("--batch-size", type=int, default=32)
    parser.add_argument("--device", default="cuda:0")
    parser.add_argument("--experiment-id", default=EXP_ID)
    args = parser.parse_args()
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
    if not args.stage1:
        raise SystemExit("rm2-exp06 registers Stage-1 BC/DAgger only. PPO is intentionally disabled.")
    result = run_stage1(
        args.output, new_teacher_episodes=args.new_teacher_episodes,
        dagger_episodes=args.dagger_episodes, bc_epochs=args.bc_epochs,
        dagger_epochs=args.dagger_epochs, batch_size=args.batch_size,
        device=args.device,
    )
    print(json.dumps(result, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
