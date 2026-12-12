"""Two frozen command tapes in the existing detailed PhysX diagnostic backend.

No Actor, trainer, optimizer or modified physics. Raw PhysX point impulses stay
diagnostic; the original native archives remain the contact authority.
"""
from __future__ import annotations

import argparse
import copy
import json
import math
import os
from pathlib import Path
import time

import numpy as np

from .asset import ROOT, digest
from .contact_task import ContactScorer, load_contact_spec
from .entry_feasibility import state_metrics
from .flight import load_profile
from .normal_entry import recovery_metrics

OUT = ROOT / ".agents/runs/n1-r9-normal-entry/backend-conformance-v2"
BASE = ROOT / ".agents/runs/n1-r9-normal-entry/derived-entry"
CASES = (("high-normal", "recovery-pd-witness/episode"),
         ("low-normal", "low-normal-speed-v1/candidate"))
CAP = 60004  # world-steps, including constructor warmup, not scene calls.
IMAGE = "sha256:9c5b00fb775c65913f78f22eadb56912853c1f9f1c38828e53fb99369e29c49e"


def write_once(path, data):
    with Path(path).open("x") as stream:
        json.dump(data, stream, indent=2, allow_nan=False)
        stream.write("\n")


def inputs():
    cases = []
    for case_id, relative in CASES:
        folder = BASE / relative
        with np.load(folder / "trajectory.npz", allow_pickle=False) as data:
            arrays = {k: data[k] for k in data.files}
        validate_tape(arrays)
        outcome = json.loads((folder / "outcome.json").read_text())
        cases.append(dict(id=case_id, folder=folder, arrays=arrays, outcome=outcome))
    for name in ("states", "motor_thrust_N", "motor_targets_N", "integration_states"):
        if not np.array_equal(cases[0]["arrays"][name][0], cases[1]["arrays"][name][0]):
            raise ValueError("The two tapes do not have the same complete initial boundary")
    return cases


def validate_tape(arrays):
    shapes = {"states": (30001, 13), "motor_thrust_N": (30001, 4),
              "motor_targets_N": (30001, 4), "integration_states": (30001, 46),
              "time_s": (30001,), "ctbr_Tpqr": (600, 4), "command_apply_time_s": (600,)}
    for name, shape in shapes.items():
        value = np.asarray(arrays.get(name))
        if value.shape != shape or value.dtype.kind not in "fi" or not np.isfinite(value).all():
            raise ValueError("Missing or corrupt frozen tape: " + name)
    if (not np.allclose(arrays["time_s"], np.arange(30001)*.0001, atol=1e-10, rtol=0)
            or not np.allclose(arrays["command_apply_time_s"], np.arange(600)*.005, atol=1e-10, rtol=0)):
        raise ValueError("Frozen tape clock or control phase changed")
    p = load_profile()
    cmd = arrays["ctbr_Tpqr"]
    if (np.any(cmd[:, 0] < .5*p.hover_thrust_N) or np.any(cmd[:, 0] > 1.5*p.hover_thrust_N)
            or np.any(abs(cmd[:, 1:]) > 2)):
        raise ValueError("Tape exceeds unchanged Actor CTBR limits")
    integration, state = arrays["integration_states"][0], arrays["states"][0]
    if (integration[0] != 0 or not np.array_equal(integration[1:14], state)
            or not np.array_equal(integration[14:18], arrays["motor_thrust_N"][0])
            or not np.array_equal(integration[24:28], arrays["motor_targets_N"][0])
            or np.any(integration[18:24]) or np.any(integration[28:])):
        raise ValueError("Not the declared contact-free cold-start integration boundary")


def startup_admitted(world_steps):
    return type(world_steps) is int and 0 <= world_steps <= 4 and world_steps + 60000 <= CAP


def precision_bound(before, after, force, mass, dt):
    """Preregistered float32 rounding scale, not a sensor or safety tolerance."""
    scale = mass*(np.linalg.norm(before[:, 7:10], axis=1)+np.linalg.norm(after[:, 7:10], axis=1))
    scale += dt*np.linalg.norm(force, axis=1)
    return 128*float(np.finfo(np.float32).eps)*np.maximum(scale, mass*1e-3)


def diagnostic_state_metrics(states, spec):
    """Preserve raw float32 states; normalize only a labeled diagnostic copy.

    The source-native quaternion gate is not relaxed and no physical state is
    corrected. This conversion does not grant cross-engine conformance.
    """
    raw = np.asarray(states)
    norm = np.linalg.norm(raw[:, 3:7].astype(np.float64), axis=1)
    if not np.isfinite(norm).all() or np.any(norm == 0):
        raise ValueError("Invalid orientation encoding")
    try:
        result = state_metrics(raw, spec)
        mode = "ORIGINAL_STATE_METRICS"
        strict = "PASS"
    except ValueError:
        # This is an analysis adapter, never an input to the physical plant.
        converted = raw.astype(np.float64, copy=True)
        converted[:, 3:7] /= norm[:, None]
        result = state_metrics(converted, spec)
        mode = "NORMALIZED_COPY_DIAGNOSTIC_ONLY_RAW_PRESERVED"
        strict = "FAIL_SOURCE_NATIVE_QUATERNION_PRECISION_GATE"
    return result, dict(mode=mode, raw_quaternion_norm_max_error=float(abs(norm-1).max()),
                        strict_native_encoding=strict)


def save_batch_records(directory, arrays, events, case_ids):
    """Persist EVERY world before any metric/scorer postprocessing can fail."""
    own_arrays = {}
    for world, case_id in enumerate(case_ids):
        folder = Path(directory) / case_id
        folder.mkdir()
        own = {key: (value[:, world] if key != "time_s" else value) for key, value in arrays.items()}
        with (folder / "trajectory.npz").open("xb") as stream:
            np.savez_compressed(stream, **own)
        write_once(folder / "contacts.json", events[world])
        own_arrays[case_id] = own
    return own_arrays


def freeze():
    cases, spec, profile = inputs(), load_contact_spec(), load_profile()
    OUT.mkdir(exist_ok=False)
    previous = json.loads((ROOT / ".agents/runs/n1-r9-normal-entry/recurrent-preflight-v1/baseline.json").read_text())
    protected = previous["protected_sha256"]
    if any(digest(ROOT / n) != h for n, h in protected.items()):
        raise ValueError("Protected baseline changed")
    paths = ["src/rm27_asm2/backend_conformance.py", "tests/test_asm2_backend_conformance.py",
             "src/rm27_asm2/terminal_isaac.py", "src/rm27_asm2/isaac.py", "src/rm27_asm2/contacts.py",
             "src/rm27_asm2/contact_task.py", "src/rm27_asm2/flight.py", "src/rm27_asm2/normal_entry.py",
             "src/rm27_asm2/entry_feasibility.py", "configs/rm27_asm2_collision.json",
             "configs/rm27_asm2_contact.json", "assets/asm2/candidate/drone.usda"]
    pins = {p: digest(ROOT / p) for p in paths}
    for case in cases:
        for filename in ("trajectory.npz", "contacts.json", "outcome.json"):
            p = case["folder"] / filename
            pins[str(p.relative_to(ROOT))] = digest(p)
    write_once(OUT / "manifest.json", dict(study_id="N1-R9-normal-entry-backend-conformance-v2",
        authorization="PENDING: one additional construction; aggregate cap60008 world-steps including failed v1 startup4",
        previous_attempt=dict(path=".agents/runs/n1-r9-normal-entry/backend-conformance-v1",
            result_sha256=digest(OUT.parent / "backend-conformance-v1/result.json"),
            consumed_scene_constructions=1, consumed_world_steps=4, candidate_episodes=0),
        image=IMAGE, cases=[dict(id=c["id"], path=str(c["folder"].relative_to(ROOT))) for c in cases],
        caps=dict(scene_constructions=1, worlds=2, episodes=2, world_steps=CAP,
                  duration_s=3., physics_dt_s=.0001, control_dt_s=.005,
                  ppo_transitions=0, native_rollouts=0, policy_inferences=0, optimizer_calls=0),
        backend=dict(class_name="TerminalSim", diagnostic=True, detailed=True, physics_dt=.0001,
            contact_offset_override=None, asset_override=None, expected_aircraft_shapes=11874,
            expected_field_shapes=1822, expected_legal_targets=25,
            scope="Existing detailed diagnostic candidate, not the old reduced-proxy training plant",
            solver_scope="PhysX cold initialization only; native solver-state NONTRANSFERABLE",
            counter="Every observed scene physics event charges two world-steps, including constructor startup",
            startup_rule="If startup exceeds four world-steps stop before either case; one explicit technical retry only",
            raw_contact_capture_cap_per_case=250000),
        contact_semantics=dict(raw_impulse="Uncalibrated p.impulse; preserve without rescaling",
            pair_loading_trust="UNKNOWN", original_scorer="Unmodified, raw-report diagnostic result only",
            closure="Per-interval vector sum(raw pair impulses) versus m*delta_v - dt*external_force",
            rounding_scale="128*eps32*max(m*(norm(v0)+norm(v1))+dt*norm(F), m*1e-3)",
            conformance="Never PASS if impulse accounting fails or pair-loading trust remains UNKNOWN"),
        profile_sha256=profile.profile_sha256, contract_sha256=spec.contract_sha256,
        source_pins=pins, protected=protected))
    return OUT / "manifest.json"


def run():
    """One construction and one 2-world, 30000-scene-step batch. No retry path."""
    manifest = json.loads((OUT / "manifest.json").read_text())
    for path, expected in {**manifest["source_pins"], **manifest["protected"]}.items():
        if digest(ROOT / path) != expected:
            raise ValueError("Frozen pin changed: " + path)
    authorization = json.loads((OUT / "authorization.json").read_text())
    if (authorization.get("manifest_sha256") != digest(OUT / "manifest.json")
            or authorization.get("additional_scene_constructions") != 1
            or authorization.get("aggregate_world_steps_cap") != 60008):
        raise ValueError("Explicit startup-retry budget approval required")
    write_once(OUT / "started.json", dict(manifest_sha256=digest(OUT / "manifest.json"),
        reserved_scene_constructions=1, reserved_episodes=2, reserved_world_steps=CAP))
    from isaaclab.app import AppLauncher
    launcher = AppLauncher(headless=True)
    import omni.physx
    import torch
    from .isaac import ASM2Sim
    from .terminal_isaac import TerminalSim

    counter = {"scene_physics_events": 0, "world_steps": 0}
    def observed_physics(dt):
        counter["scene_physics_events"] += 1
        counter["world_steps"] += 2
        if counter["world_steps"] > CAP:
            raise RuntimeError("Physics event budget exceeded")
    subscription = omni.physx.get_physx_interface().subscribe_physics_step_events(observed_physics)

    class FullReports(TerminalSim):
        def _contacts(self, headers, points):
            if self.callback_active:
                # Existing full-report observer; no first-contact closed filter.
                ASM2Sim._contacts(self, headers, points)

    profile, spec, cases = load_profile(), load_contact_spec(), inputs()
    started = time.perf_counter()
    sim = FullReports(2, 0, profile, spec, diagnostic=True, detailed=True, physics_dt=.0001)
    write_once(OUT / "construction.json", dict(counter=copy.deepcopy(counter),
        asset_path=sim.asset_path, asset_sha256=sim.asset_sha256, load_s=sim.load_s,
        shapes=len(sim._entries), registered_targets=len(sim.field_registered),
        dt=sim.dt, mass_actual=sim.mass_actual.tolist(), inertia_actual=sim.inertia_actual.tolist(),
        com_actual=sim.com_actual.tolist(), authored_offsets=dict(sim.authored_offsets)))
    if not startup_admitted(counter["world_steps"]):
        write_once(OUT / "result.json", dict(status="BLOCKED_CONSTRUCTOR_STARTUP_EXCEEDS_ALLOWANCE",
            counter=counter, completed_episodes=0, native_rollouts=0, ppo_transitions=0))
        os._exit(0)
    state = sim.tensor(np.stack([c["arrays"]["states"][0] for c in cases]))
    thrust = sim.tensor(np.stack([c["arrays"]["motor_thrust_N"][0] for c in cases]))
    targets = sim.tensor(np.stack([c["arrays"]["motor_targets_N"][0] for c in cases]))
    sim.restore(torch.arange(2, device=sim.device), state, thrust, targets)
    state, R = sim.observe()
    initial = state.cpu().numpy().copy()
    write_once(OUT / "initialization.json", dict(source_state_float32=np.stack([
        c["arrays"]["states"][0] for c in cases]).astype(np.float32).tolist(),
        actual_state=initial.tolist(), actual_thrust=sim.thrust.cpu().numpy().tolist(),
        held_targets=sim.targets.cpu().numpy().tolist(), solver_restore="NONTRANSFERABLE_COLD_PHYSX",
        clock="Per-case elapsed zero at restored control boundary; no contact-time reset"))
    states, motors, held = [initial], [sim.thrust.cpu().numpy().copy()], [sim.targets.cpu().numpy().copy()]
    force_history, dp_history, report_impulses, bound_history = [], [], [], []
    events = [[], []]
    saturated, commands = [], []
    scorers = [ContactScorer(spec), ContactScorer(spec)]
    steps = 0
    startup = counter["world_steps"]
    point_counts = [0, 0]
    hard_failure = None
    try:
        for k in range(30000):
            if counter["world_steps"] + 2 > CAP:
                raise RuntimeError("No step allowance remains")
            if k % 50 == 0:
                command = np.stack([c["arrays"]["ctbr_Tpqr"][k//50] for c in cases])
                commands.append(command)
                saturated.append(sim.set_commands(sim.tensor(command), state[:, 10:13]).cpu().numpy().copy())
            before = state.cpu().numpy().copy()
            before_R = R.cpu().numpy().copy()
            used_thrust = sim.thrust.cpu().numpy().copy()
            force = np.einsum("bij,bj->bi", before_R, used_thrust @ profile.axes)
            force[:, 2] -= profile.hover_thrust_N
            for world in range(2):
                sim.ledgers[world].begin(sim.tick + 1)
                sim.pre[world] = (before[world, :3], before[world, 7:10], before_R[world] @ before[world, 10:13])
            state, R = sim.physics_step(state, R)
            after = state.cpu().numpy().copy()
            states.append(after); motors.append(sim.thrust.cpu().numpy().copy()); held.append(sim.targets.cpu().numpy().copy())
            steps += 1
            raw_rows = [list(sim.ledgers[world].records) for world in range(2)]
            total = []
            for world, rows in enumerate(raw_rows):
                if rows:
                    events[world].append(dict(tick=k+1, elapsed_s=(k+1)*sim.dt, records=rows))
                point_counts[world] += len(rows)
                total.append(np.sum([r["impulse_on_drone_world_Ns"] for r in rows], axis=0) if rows else np.zeros(3))
            dp_history.append(profile.mass_kg*(after[:, 7:10]-before[:, 7:10])-sim.dt*force)
            force_history.append(force); report_impulses.append(np.asarray(total))
            bound_history.append(precision_bound(before, after, force, profile.mass_kg, sim.dt))
            if not np.isfinite(after).all():
                raise RuntimeError("Nonfinite PhysX state")
            if max(point_counts) > 250000:
                raise RuntimeError("Frozen contact evidence cap exceeded")
            for world in range(2):
                scorers[world].observe(raw_rows[world], before[world], k+1)
            if counter["world_steps"] != startup + 2*steps:
                raise RuntimeError("Unaccounted or missing physics event")
            if steps % 3000 == 0:
                print("CONFORMANCE_PROGRESS", steps, counter["world_steps"], round(time.perf_counter()-started, 2), flush=True)
    except Exception as error:
        hard_failure = type(error).__name__+": "+str(error)
        write_once(OUT / "failure.json", dict(error=hard_failure, completed_steps=steps, counter=counter))
        if counter["world_steps"] > startup + 2*steps:
            attempted, _ = sim.observe()
            with (OUT / "attempted-interval.npz").open("xb") as stream:
                np.savez_compressed(stream, states=attempted.cpu().numpy(),
                    motors=sim.thrust.cpu().numpy(), targets=sim.targets.cpu().numpy())
            write_once(OUT / "attempted-contacts.json", [list(ledger.records) for ledger in sim.ledgers])
    arrays = dict(states=np.asarray(states), motor_thrust_N=np.asarray(motors),
        motor_targets_N=np.asarray(held), applied_external_force_N=np.asarray(force_history),
        independent_contact_impulse_Ns=np.asarray(dp_history), raw_report_impulse_Ns=np.asarray(report_impulses),
        rounding_bound_Ns=np.asarray(bound_history), ctbr_Tpqr=np.asarray(commands),
        allocation_saturated=np.asarray(saturated), time_s=np.arange(steps+1)*sim.dt)
    summary = {}
    recovery = json.loads((ROOT / "configs/rm27_asm2_normal_entry.json").read_text())["recovery"]
    persisted = save_batch_records(OUT, arrays, events, [case["id"] for case in cases])
    for world, case in enumerate(cases):
        folder = OUT / case["id"]
        own = persisted[case["id"]]
        if not steps:
            summary[case["id"]] = dict(status="TECHNICAL_FAILURE_BEFORE_FIRST_COMPLETE_STEP", error=hard_failure)
            continue
        flags = {key: np.zeros(steps+1, dtype=bool) for key in ("signed_contact", "loaded_contact", "designated_loaded_contact")}
        body_signed = body_loaded = 0
        for e in events[world]:
            i, rows = e["tick"], e["records"]
            if i > steps:
                continue  # The attempted interval stays in contacts.json/failure evidence.
            flags["signed_contact"][i] = any(r["distance_m"] <= 0 for r in rows)
            flags["loaded_contact"][i] = any(r["normal_force_N"] > 0 for r in rows)
            flags["designated_loaded_contact"][i] = any(r["normal_force_N"] > 0 and r["group"] != "body"
                and r["other_geom"] in spec.legal_targets for r in rows)
            body_signed += sum(r["distance_m"] <= 0 and r["group"] == "body" for r in rows)
            body_loaded += sum(r["normal_force_N"] > 0 and r["group"] == "body" for r in rows)
        diagnostic = scorers[world].finish()
        metrics, orientation_encoding = diagnostic_state_metrics(own["states"], spec)
        rec = recovery_metrics(dict(time_s=own["time_s"], **metrics, **flags), recovery,
            native_first_contact="QUALIFIED" if diagnostic["qualified"] else "REJECTED", expected_dt_s=sim.dt)
        residual = own["raw_report_impulse_Ns"]-own["independent_contact_impulse_Ns"]
        norm = np.linalg.norm(residual, axis=1)
        source = case["arrays"]
        result = dict(case_id=case["id"], completed_steps=steps, duration_s=steps*sim.dt,
            hard_failure=hard_failure, orientation_encoding=orientation_encoding, raw_report_contact_diagnostic=diagnostic, raw_report_recovery_diagnostic=rec,
            trusted_body_loading="UNKNOWN_UNCALIBRATED_POINT_IMPULSES",
            raw_body_signed_points=int(body_signed), raw_body_loaded_points=int(body_loaded),
            allocation_saturation_count=int(own["allocation_saturated"].sum()),
            independent_impulse_closure=dict(max_vector_residual_Ns=float(norm.max()),
                max_rounding_bound_Ns=float(own["rounding_bound_Ns"].max()),
                intervals_exceeding_bound=int((norm > own["rounding_bound_Ns"]).sum())),
            source_native_contact=case["outcome"]["contact"]["reason"],
            source_native_recovery=case["outcome"]["recovery"]["recovery"],
            max_position_residual_m=float(np.linalg.norm(own["states"][:, :3]-source["states"][:steps+1, :3], axis=1).max()),
            max_velocity_residual_m_s=float(np.linalg.norm(own["states"][:, 7:10]-source["states"][:steps+1, 7:10], axis=1).max()),
            max_actual_motor_residual_N=float(abs(own["motor_thrust_N"]-source["motor_thrust_N"][:steps+1]).max()),
            max_held_motor_residual_N=float(abs(own["motor_targets_N"]-source["motor_targets_N"][:steps+1]).max()),
            conformance="NO_GO" if hard_failure or steps != 30000 or not diagnostic["qualified"] or rec["recovery"] != "PASS" or np.any(norm > own["rounding_bound_Ns"]) else "UNKNOWN_PAIR_LOADING_NOT_VALIDATED")
        write_once(folder / "result.json", result)
        summary[case["id"]] = result
    write_once(OUT / "result.json", dict(status="TECHNICAL_FAILURE" if hard_failure else "COMPLETED_NO_GO_OR_UNKNOWN", cases=summary,
        counter=counter, constructor_world_steps=startup, completed_episodes=2 if steps == 30000 else 0,
        scene_constructions=1, ppo_transitions=0, native_rollouts=0, policy_inferences=0,
        optimizer_calls=0, extra_replays=0, wall_s=time.perf_counter()-started))
    print("CONFORMANCE_COMPLETE", counter, flush=True)
    __import__("sys").stdout.flush()
    os._exit(0)  # Same Kit shutdown approach as existing bounded diagnostic tools.


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("mode", choices=("freeze", "run"))
    args = parser.parse_args()
    if args.mode == "freeze":
        print(freeze())
    else:
        try:
            run()
        except Exception as error:
            import traceback
            traceback.print_exc()
            if not (OUT / "fatal.json").exists():
                write_once(OUT / "fatal.json", dict(status="TECHNICAL_FAILURE_NO_RESTART",
                    error=type(error).__name__+": "+str(error), reserved_world_steps=CAP,
                    actual_steps="See construction/progress/failed traces; UNKNOWN if construction aborted"))
            __import__("sys").stdout.flush(); __import__("sys").stderr.flush()
            os._exit(2)


if __name__ == "__main__":
    main()
