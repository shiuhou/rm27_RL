"""R-M3 fixed Contact -> Recovery handover validation and replay.

The Contact source is consumed through a copied, hash-recorded read-only package
under the R-M3 run directory. This module never edits the Contact repository.
"""
from __future__ import annotations

import argparse
import csv
from dataclasses import dataclass
import hashlib
import json
import math
from pathlib import Path
from typing import Any

import mujoco
import numpy as np
import torch
from scipy.spatial.transform import Rotation

from .asset import ROOT
from .flight import allocate_ctbr, load_profile
from .flight_native import NativeFlight
from .recovery_native import native_observation45
from .recovery_v2 import actor_input_v2, allocate_ctbr_v2, decode_action_v2
from .recurrent_full_task import HIDDEN, RecurrentActor, actor_input, decode_action

RUN = ROOT / ".agents/runs/recovery-local-20261130/rm3-contact-recovery"
SOURCE = RUN / "source/contact-carryover"
PHYSICS_DT_S = 0.001
CONTROL_DT_S = 0.005
HORIZON_STEPS = 600
V1_SHA256 = "da3456c8159c53e2998bffe08b8844eb55bf00bf235f1643ee12dbe28e2d591b"
V2_SHA256 = "bddde32e0996f2df1e8bd93347680a0caed809d285ddcfdf067182ec1639a703"
CLASSIFICATIONS = ("PASS", "FAIL", "SURVIVAL_UNKNOWN", "INVALID")


def digest(path: Path) -> str:
    h = hashlib.sha256()
    with path.open("rb") as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b""):
            h.update(block)
    return h.hexdigest()


def _finite_vector(value: Any, shape: tuple[int, ...], name: str) -> np.ndarray:
    result = np.asarray(value, dtype=float)
    if result.shape != shape or not np.isfinite(result).all():
        raise ValueError(f"{name} must have finite shape {shape}")
    return result


@dataclass(frozen=True)
class HandoverCase:
    case_id: str
    source_npz: Path
    source_sha256: str
    state13: np.ndarray
    actual_motors_N: np.ndarray
    held_targets_N: np.ndarray
    predecessor_ctbr: np.ndarray | None
    predecessor_source: str
    observation_time_s: float
    command_apply_time_s: float
    plane_center_m: np.ndarray
    plane_normal_world: np.ndarray
    source_frame: int
    source_dt_s: float


class SourceInventory:
    """Validate the acquired Contact handover package and expose fixed cases."""

    def __init__(self, source_root: Path = SOURCE):
        self.root = Path(source_root)
        self.config = json.loads((self.root / "handover_config.json").read_text())
        if self.config.get("schema") != "rm27_asm2_handover_v1":
            raise ValueError("Unsupported Contact handover schema")
        if self.config.get("training_allowed") is not False:
            raise ValueError("R-M3 requires training_allowed=false")
        self.transfer = json.loads((self.root / "transfer_analysis.json").read_text())
        self.source_audit = self._read_optional_source_audit()

    def _read_optional_source_audit(self) -> dict[str, Any]:
        path = self.root / "source_audit.json"
        if path.exists():
            return json.loads(path.read_text())
        return {"status": "BLOCKED_MISSING_SOURCE_PACKAGE"}

    def _npz_paths(self) -> list[Path]:
        path = self.root / "legacy_source/.agents/runs/asm2-handover/phase3-v1"
        return sorted(path.glob("*.npz"))

    def inventory(self) -> list[dict[str, Any]]:
        rows = []
        for path in self._npz_paths():
            with np.load(path, allow_pickle=False) as arrays:
                rows.append({
                    "case_id": path.stem,
                    "path": str(path.relative_to(RUN)),
                    "sha256": digest(path),
                    "arrays": {name: list(arrays[name].shape) for name in arrays.files},
                    "handover_frame": int(np.asarray(arrays["handover_frame"]).item()),
                    "dt_s": float(np.asarray(arrays["dt"]).item()),
                    "predecessor_available": int(np.asarray(arrays["handover_frame"]).item()) > 0,
                })
        return rows

    def cases(self) -> tuple[list[HandoverCase], list[dict[str, Any]]]:
        valid: list[HandoverCase] = []
        missing: list[dict[str, Any]] = []
        for path in self._npz_paths():
            try:
                case = self._load_case(path)
            except (KeyError, ValueError, IndexError) as exc:
                missing.append({"case_id": path.stem, "status": "MISSING_SOURCE_TRACE / NOT_RUN", "reason": str(exc),
                                "source_sha256": digest(path), "path": str(path.relative_to(RUN))})
                continue
            if case.predecessor_ctbr is None:
                missing.append({"case_id": case.case_id, "status": "MISSING_SOURCE_TRACE / NOT_RUN",
                                "reason": "handover_frame=0 has no registered predecessor CTBR value",
                                "source_sha256": case.source_sha256, "path": str(path.relative_to(RUN))})
            else:
                valid.append(case)
        return valid, missing

    def _load_case(self, path: Path) -> HandoverCase:
        with np.load(path, allow_pickle=False) as arrays:
            required = {"states", "dt", "handover_frame", "sample_times_s", "motor_thrust_N",
                        "motor_target_N", "ctbr_N_rad_s", "target_center_m", "target_rotation"}
            absent = required - set(arrays.files)
            if absent:
                raise ValueError(f"missing arrays {sorted(absent)}")
            frame = int(np.asarray(arrays["handover_frame"]).item())
            dt = float(np.asarray(arrays["dt"]).item())
            states = np.asarray(arrays["states"], dtype=float)
            actual = np.asarray(arrays["motor_thrust_N"], dtype=float)
            held = np.asarray(arrays["motor_target_N"], dtype=float)
            times = np.asarray(arrays["sample_times_s"], dtype=float)
            ctbr = np.asarray(arrays["ctbr_N_rad_s"], dtype=float)
            if states.ndim != 3 or states.shape[1:] != (1, 13):
                raise ValueError(f"states must be (N,1,13), got {states.shape}")
            if actual.shape != held.shape or actual.shape[1:] != (1, 4):
                raise ValueError("actual and held motor arrays must both be (N,1,4)")
            if times.shape != (states.shape[0],) or frame < 0 or frame >= states.shape[0]:
                raise ValueError("invalid sample clock or handover frame")
            if ctbr.shape != (states.shape[0] - 1, 1, 4):
                raise ValueError("ctbr must contain exactly one predecessor row per transition")
            state = _finite_vector(states[frame, 0], (13,), "state13")
            if not np.isclose(np.linalg.norm(state[3:7]), 1.0, atol=1e-6, rtol=0):
                raise ValueError("handover quaternion is not unit length")
            actual_row = _finite_vector(actual[frame, 0], (4,), "actual_motors_N")
            held_row = _finite_vector(held[frame, 0], (4,), "held_targets_N")
            predecessor = None if frame == 0 else _finite_vector(ctbr[frame - 1, 0], (4,), "predecessor_ctbr")
            rotation = _finite_vector(arrays["target_rotation"], (3, 3), "target_rotation")
            if not np.isclose(np.linalg.det(rotation), 1.0, atol=1e-6, rtol=0):
                raise ValueError("target rotation must have determinant +1")
            normal = rotation[:, 2]
            center = _finite_vector(arrays["target_center_m"], (3,), "target_center_m")
            t = float(times[frame])
        return HandoverCase(
            case_id=path.stem, source_npz=path, source_sha256=digest(path), state13=state,
            actual_motors_N=actual_row, held_targets_N=held_row, predecessor_ctbr=predecessor,
            predecessor_source="ctbr_N_rad_s[handover_frame-1]" if predecessor is not None else "MISSING",
            observation_time_s=t, command_apply_time_s=t - dt,
            plane_center_m=center, plane_normal_world=normal / np.linalg.norm(normal),
            source_frame=frame, source_dt_s=dt,
        )


class RecoverySupervisor:
    """Small replayable ownership state machine for R-M3."""

    STATES = ("MANUAL", "RECOVERY_REQUESTED", "RECOVERY_ACTIVE", "MANUAL_EXIT_REQUESTED", "FAULT_STOP")

    def __init__(self):
        self.state = "MANUAL"
        self.off_seen = False
        self.epoch = 0
        self.history = [self.state]

    def reset(self):
        self.state = "MANUAL"
        self.off_seen = False
        self.epoch += 1
        self.history.append(self.state)

    def validate_command(self, *, epoch: int, command_apply_time_s: float, observation_time_s: float) -> None:
        if self.state != "RECOVERY_ACTIVE":
            raise ValueError("Recovery is not active")
        if epoch != self.epoch:
            raise ValueError("Stale recovery epoch")
        if not math.isfinite(command_apply_time_s) or not math.isfinite(observation_time_s):
            raise ValueError("Command timestamps must be finite")
        if command_apply_time_s > observation_time_s:
            raise ValueError("Future command rejected")

    def update(self, requested: bool, *, manual_exit: bool = False, fault: str | None = None) -> str:
        if fault:
            self.state = "FAULT_STOP"
            self.history.append(self.state)
            return self.state
        if self.state == "FAULT_STOP":
            return self.state
        if manual_exit:
            self.state = "MANUAL_EXIT_REQUESTED"
            self.off_seen = False
            self.history.append(self.state)
            return self.state
        if not requested:
            self.off_seen = True
            self.state = "MANUAL"
            self.history.append(self.state)
            return self.state
        if self.state == "MANUAL_EXIT_REQUESTED":
            return self.state
        if self.off_seen:
            self.epoch += 1
            self.state = "RECOVERY_REQUESTED"
            self.history.append(self.state)
            self.state = "RECOVERY_ACTIVE"
            self.history.append(self.state)
            self.off_seen = False
        return self.state


def contact_clearance_m(state13: np.ndarray, support: np.ndarray, center: np.ndarray, normal: np.ndarray) -> float:
    rotation = Rotation.from_quat(state13[3:7][[1, 2, 3, 0]]).as_matrix()
    world_vertices = state13[:3] + support @ rotation.T
    return float(np.min((world_vertices - center) @ normal))


def _load_support() -> np.ndarray:
    with np.load(ROOT / ".agents/runs/recovery-local-20261130/cad-support.npz") as arrays:
        support = np.asarray(arrays["vertices_body_m"], dtype=float)
    if support.ndim != 2 or support.shape[1] != 3 or not np.isfinite(support).all():
        raise ValueError("CAD support vertices are invalid")
    return support


def _load_policies() -> dict[str, tuple[Any, Path]]:
    v1 = RUN.parents[0] / "adopted/candidate.pt"
    v2 = RUN.parents[0] / "rm2_training/rm2-exp08/actor_0112.pt"
    if digest(v1) != V1_SHA256 or digest(v2) != V2_SHA256:
        raise ValueError("Frozen policy hash mismatch")
    baseline = torch.jit.load(str(v1), map_location="cpu").eval()
    checkpoint = torch.load(v2, map_location="cpu", weights_only=True)
    if checkpoint.get("interface_version") != "rm27.recovery_interface/2":
        raise ValueError("R-M2 candidate interface mismatch")
    actor = RecurrentActor(initial_std=0.35)
    actor.load_state_dict(checkpoint["actor"])
    actor.eval()
    return {"adopted_v1": (baseline, v1), "rm2_exp08_v2": (actor, v2)}


def _policy_command(name: str, policy: Any, state: np.ndarray, previous: np.ndarray,
                    goal: np.ndarray, profile: Any, hidden: torch.Tensor, step: int,
                    case_id: str, time_s: float, previous_time: float) -> tuple[np.ndarray, torch.Tensor, float]:
    with torch.inference_mode():
        if name == "adopted_v1":
            obs = actor_input(
                torch.from_numpy(native_observation45(state, goal)),
                torch.from_numpy(previous.astype(np.float32)), hover_thrust_N=profile.hover_thrust_N,
                observation_time_s=time_s, command_apply_time_s=previous_time,
                source_id=case_id, epoch="rm3-contact-replay", input_kind="SIMULATOR_DEVELOPMENT",
            )
            raw, hidden = policy(obs[None, None], hidden, torch.tensor([[step == 0]]), torch.ones((1, 1), dtype=torch.bool))
            command = decode_action(raw[0, 0], profile.hover_thrust_N).numpy().astype(float)
            target, saturated = allocate_ctbr(profile, command[None], state[10:13][None])
            return command, hidden, float(np.mean(saturated[0]))
        obs45 = torch.from_numpy(native_observation45(state, goal))[None]
        accepted = torch.from_numpy(previous.astype(np.float32))[None]
        obs = actor_input_v2(
            obs45, accepted, hover_thrust_N=profile.hover_thrust_N,
            max_rotor_thrust_N=profile.max_rotor_thrust_N, rate_limit_rad_s=15.0,
            observation_time_s=time_s, command_apply_time_s=previous_time,
            source_id=case_id, epoch="rm3-contact-replay", input_kind="SIMULATOR_DEVELOPMENT", profile=profile,
        )
        raw, hidden = policy(obs[None], hidden, torch.tensor([[step == 0]]), torch.ones((1, 1), dtype=torch.bool))
        command = decode_action_v2(raw[0], hover_thrust_N=profile.hover_thrust_N,
                                   max_rotor_thrust_N=profile.max_rotor_thrust_N,
                                   rate_limit_rad_s=15.0, profile=profile)[0].numpy().astype(float)
        allocation = allocate_ctbr_v2(profile, command, state[10:13], rate_limit_rad_s=15.0)
        return command, hidden, allocation.saturation_ratio


def _classify(states: np.ndarray, clearances: np.ndarray, complete: bool, reason: str) -> str:
    if reason in {"NONFINITE_STATE", "INVALID_COMMAND", "POLICY_INTERFACE_INVALID"}:
        return "INVALID"
    if reason == "ALLOCATION_VETO":
        return "SURVIVAL_UNKNOWN"
    if reason == "GROUND_TOUCH":
        return "FAIL"
    if not complete:
        return "SURVIVAL_UNKNOWN"
    quats = states[:, 3:7][:, [1, 2, 3, 0]]
    matrices = Rotation.from_quat(quats).as_matrix()
    tilt = np.degrees(np.arccos(np.clip(matrices[:, 2, 2], -1.0, 1.0)))
    speed = np.linalg.norm(states[:, 7:10], axis=1)
    rate = np.linalg.norm(states[:, 10:13], axis=1)
    tail = np.arange(len(states)) * CONTROL_DT_S >= HORIZON_STEPS * CONTROL_DT_S - 0.5 - 1e-10
    return "PASS" if np.all((tilt[tail] <= 25.) & (speed[tail] <= 1.) & (rate[tail] <= 1.)) else "FAIL"


def replay(case: HandoverCase, name: str, policy: Any, profile: Any, support: np.ndarray, output: Path) -> dict[str, Any]:
    world = NativeFlight(profile, 1)
    world.reset(case.state13[None])
    data = world.data[0]
    data.act[:] = np.clip(case.actual_motors_N, 0., profile.max_rotor_thrust_N)
    data.ctrl[:] = np.clip(case.held_targets_N, 0., profile.max_rotor_thrust_N)
    mujoco.mj_forward(world.model, data)
    previous = case.predecessor_ctbr.copy()
    previous_time = case.command_apply_time_s
    goal = case.state13[:3].copy()
    hidden = torch.zeros(1, HIDDEN)
    states = [np.r_[data.qpos, data.qvel].copy()]
    motors = [data.act.copy()]
    held = [data.ctrl.copy()]
    commands = []
    clearances = [contact_clearance_m(case.state13, support, case.plane_center_m, case.plane_normal_world)]
    saturation = []
    reason = "TIME"
    error = None
    try:
        for step in range(HORIZON_STEPS):
            state = np.r_[data.qpos, data.qvel].copy()
            clearance = contact_clearance_m(state, support, case.plane_center_m, case.plane_normal_world)
            clearances.append(clearance)
            if not np.isfinite(state).all() or not np.isfinite(data.act).all():
                reason = "NONFINITE_STATE"
                break
            if clearance <= 0.0:
                reason = "GROUND_TOUCH"
                break
            try:
                command, hidden, sat = _policy_command(name, policy, state, previous, goal, profile, hidden, step, case.case_id,
                                                        float(data.time) + case.observation_time_s,
                                                        previous_time)
            except (ValueError, RuntimeError) as exc:
                reason = "POLICY_INTERFACE_INVALID"
                error = str(exc)
                break
            if not np.isfinite(command).all():
                reason = "INVALID_COMMAND"
                break
            if name == "adopted_v1":
                targets, saturated = allocate_ctbr(profile, command[None], state[10:13][None])
                target = targets[0]
                sat = float(np.mean(saturated[0]))
            else:
                allocation = allocate_ctbr_v2(profile, command, state[10:13], rate_limit_rad_s=15.0)
                target = allocation.target_thrust_N
            data.ctrl[:] = target
            commands.append(command.copy())
            saturation.append(sat)
            previous = command.copy()
            previous_time = float(data.time) + case.observation_time_s
            for _ in range(world.substeps):
                mujoco.mj_step(world.model, data)
            states.append(np.r_[data.qpos, data.qvel].copy())
            motors.append(data.act.copy())
            held.append(data.ctrl.copy())
        complete = reason == "TIME" and len(states) == HORIZON_STEPS + 1
    except Exception as exc:
        reason = "INVALID_COMMAND"
        error = str(exc)
        complete = False
    classification = _classify(np.asarray(states), np.asarray(clearances), complete, reason)
    trace_path = (output / "traces" / f"{case.case_id}__{name}.npz").resolve()
    receipt_path = (output / "receipts" / f"{case.case_id}__{name}.json").resolve()
    np.savez_compressed(trace_path, states=np.asarray(states), actual_motors_N=np.asarray(motors), held_targets_N=np.asarray(held),
                        commands=np.asarray(commands), cad_hull_clearance_m=np.asarray(clearances),
                        motor_saturation_ratio=np.asarray(saturation), source_handover_frame=case.source_frame,
                        contact_plane_center_m=case.plane_center_m, contact_plane_normal_world=case.plane_normal_world,
                        dt_s=CONTROL_DT_S)
    row = {"suite": "contact-to-recovery-fixed-handover", "case_id": case.case_id, "policy": name,
           "classification": classification, "reason": reason, "complete": complete, "samples": len(states),
           "source_trace_sha256": case.source_sha256, "policy_sha256": digest(_load_policy_path(name)),
           "handover_frame": case.source_frame, "handover_time_s": case.observation_time_s,
           "predecessor_source": case.predecessor_source, "cad_hull_clearance_m_initial": float(clearances[0]),
           "cad_hull_clearance_m_min": float(np.min(clearances)), "com_height_above_floor_m": float(case.state13[2]),
           "motor_saturation_ratio": float(np.mean(saturation)) if saturation else 0.0,
           "allocation_veto": False, "error": error, "trace": str(trace_path.relative_to(ROOT)),
           "trace_sha256": digest(trace_path)}
    receipt_path.write_text(json.dumps(row, indent=2, allow_nan=False) + "\n")
    return row


def _load_policy_path(name: str) -> Path:
    return RUN.parents[0] / ("adopted/candidate.pt" if name == "adopted_v1" else "rm2_training/rm2-exp08/actor_0112.pt")


def run(output: Path = RUN) -> dict[str, Any]:
    output = output.resolve()
    output.mkdir(parents=True, exist_ok=True)
    (output / "traces").mkdir(exist_ok=True)
    (output / "receipts").mkdir(exist_ok=True)
    inventory = SourceInventory()
    valid, missing = inventory.cases()
    (output / "source_inventory.json").write_text(json.dumps(inventory.inventory(), indent=2) + "\n")
    (output / "missing_sources.csv").write_text("case_id,status,reason,source_sha256,path\n" + "\n".join(
        f'{x["case_id"]},{x["status"]},{x["reason"]},{x["source_sha256"]},{x["path"]}' for x in missing) + "\n")
    policies = _load_policies()
    profile = load_profile()
    support = _load_support()
    rows = []
    for case in valid:
        for name, (policy, _) in policies.items():
            rows.append(replay(case, name, policy, profile, support, output))
    with (output / "scores.csv").open("w", newline="") as stream:
        fields = list(rows[0]) if rows else ["suite", "case_id", "policy", "classification"]
        writer = csv.DictWriter(stream, fieldnames=fields)
        writer.writeheader()
        writer.writerows(rows)
    summary = {"schema": "rm27_rm3_contact_recovery_v1", "source_schema": inventory.config["schema"],
               "source_audit_status": inventory.source_audit.get("status"), "valid_handover_cases": len(valid),
               "missing_source_cases": len(missing), "policy_rows": len(rows),
               "classifications": {name: {c: sum(r["policy"] == name and r["classification"] == c for r in rows) for c in CLASSIFICATIONS} for name in policies},
               "allocation_veto": False, "motor_saturation_recorded": True,
               "policies": {name: {"path": str(path.relative_to(ROOT)), "sha256": digest(path)} for name, (_, path) in policies.items()}}
    (output / "summary.json").write_text(json.dumps(summary, indent=2) + "\n")
    regressions = []
    by_case = {case: {r["policy"]: r for r in rows} for case in {r["case_id"] for r in rows}}
    for case_id, pair in by_case.items():
        v1, v2 = pair.get("adopted_v1"), pair.get("rm2_exp08_v2")
        if not v1 or not v2:
            continue
        if v1["classification"] == "PASS" and v2["classification"] != "PASS":
            comparison = "adopted PASS -> v2 FAIL"
        elif v1["classification"] != "PASS" and v2["classification"] == "PASS":
            comparison = "adopted FAIL -> v2 PASS"
        else:
            comparison = "OTHER"
        regressions.append({"case_id": case_id, "adopted_v1": v1["classification"], "rm2_exp08_v2": v2["classification"], "comparison": comparison})
    with (output / "regressions.csv").open("w", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=["case_id", "adopted_v1", "rm2_exp08_v2", "comparison"])
        writer.writeheader()
        writer.writerows(regressions)
    return summary


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--output", type=Path, default=RUN)
    args = parser.parse_args()
    print(json.dumps(run(args.output), indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
