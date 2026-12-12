"""Strict full-task accounting over saved native records; no plant or policy.

The original first-contact and permissive-recovery results keep their meaning.
The additional safe-task result vetoes whole-flight body loading. Signed body
contact is reported independently and is not silently promoted to a new veto.
"""
from __future__ import annotations

import json
from pathlib import Path

import numpy as np

from .contact_task import ContactScorer, PATCH_GROUPS
from .entry_feasibility import state_metrics
from .normal_entry import recovery_metrics


def _finite_array(arrays, name, shape):
    if name not in arrays:
        raise ValueError(f"Missing saved array: {name}")
    value = np.asarray(arrays[name])
    if value.shape != shape or value.dtype.kind not in "fi" or not np.isfinite(value).all():
        raise ValueError(f"Invalid saved array: {name}")
    return value


def assess_saved_episode(arrays, contacts, outcome, *, spec, recovery,
                         expected_horizon_s=3., control_dt_s=.005):
    """Re-score saved physical rows and require agreement with their receipts.

    Inputs are native ``trajectory.npz``, ``contacts.json`` and ``outcome.json``
    contents. They must form one contiguous physics trace. This validates saved
    evidence, not source trust, runtime observation readiness or future policy
    behavior. Incomplete but internally consistent episodes remain task FAIL.
    """
    dt = spec.dt
    if not isinstance(outcome, dict):
        raise ValueError("Saved outcome must be a receipt object")
    if (not np.isfinite(expected_horizon_s) or expected_horizon_s <= 0
            or not np.isfinite(control_dt_s) or control_dt_s <= 0
            or not np.isclose(control_dt_s / dt, round(control_dt_s / dt), atol=1e-10, rtol=0)):
        raise ValueError("Invalid declared episode/control timing")
    if "time_s" not in arrays:
        raise ValueError("Missing saved array: time_s")
    time = np.asarray(arrays["time_s"])
    if (time.ndim != 1 or len(time) < 2 or time.dtype.kind not in "fi"
            or not np.isfinite(time).all() or time[0] < 0
            or not np.allclose(np.diff(time), dt, atol=1e-10, rtol=0)):
        raise ValueError("Saved episode needs contiguous finite physics times")
    n = len(time)
    start_tick = round(float(time[0]) / dt)
    if not np.isclose(time[0], start_tick * dt, atol=1e-10, rtol=0):
        raise ValueError("Saved start time is not a physics tick")
    if start_tick % round(control_dt_s / dt):
        raise ValueError("Saved episode does not start on a control boundary")
    states = _finite_array(arrays, "states", (n, 13))
    _finite_array(arrays, "motor_thrust_N", (n, 4))
    _finite_array(arrays, "motor_targets_N", (n, 4))
    integration = np.asarray(arrays.get("integration_states"))
    if (integration.ndim != 2 or integration.shape[0] != n or integration.shape[1] < 1
            or integration.dtype.kind not in "fi" or not np.isfinite(integration).all()):
        raise ValueError("Missing or invalid saved integration history")
    elapsed = _finite_array(arrays, "elapsed_s", (n,))
    if not np.allclose(elapsed, time - time[0], atol=1e-10, rtol=0):
        raise ValueError("Elapsed time disagrees with absolute time")
    commands = np.asarray(arrays.get("ctbr_Tpqr"))
    if (commands.ndim != 2 or commands.shape[1] != 4 or commands.dtype.kind not in "fi"
            or not np.isfinite(commands).all()):
        raise ValueError("Missing or invalid saved CTBR commands")
    command_time = _finite_array(arrays, "command_apply_time_s", (len(commands),))
    expected_commands = int(np.ceil((n - 1) / round(control_dt_s / dt)))
    if (len(commands) != expected_commands
            or not np.allclose(command_time, time[0] + np.arange(len(commands)) * control_dt_s,
                               atol=1e-10, rtol=0)):
        raise ValueError("Saved command timing/count disagrees with physical trace")
    saturation = np.asarray(arrays.get("allocation_saturated"))
    if saturation.shape != (len(commands),) or saturation.dtype != np.bool_:
        raise ValueError("Missing or invalid allocation evidence")
    metrics = state_metrics(states, spec)
    for key, value in metrics.items():
        saved = np.asarray(arrays.get("metric_" + key))
        if value.dtype == np.bool_:
            equal = saved.dtype == np.bool_ and np.array_equal(saved, value)
        else:
            equal = (saved.shape == value.shape and saved.dtype.kind in "fi"
                     and np.isfinite(saved).all() and np.allclose(saved, value, atol=1e-10, rtol=0))
        if not equal:
            raise ValueError(f"Saved metric disagrees with state: {key}")
    metric_time = _finite_array(arrays, "metric_time_s", (n,))
    if not np.array_equal(metric_time, time):
        raise ValueError("Metric time disagrees with physical time")
    flags = {key: np.zeros(n, dtype=bool) for key in
             ("signed_contact", "loaded_contact", "designated_loaded_contact")}
    body_signed = np.zeros(n, dtype=bool)
    body_loaded = np.zeros(n, dtype=bool)
    body_signed_points = body_loaded_points = 0
    scorer = ContactScorer(spec)
    events = {}
    previous_tick = start_tick
    if not isinstance(contacts, list):
        raise ValueError("Saved contacts must be an ordered event list")
    for event in contacts:
        if not isinstance(event, dict):
            raise ValueError("Saved contact event must be an object")
        tick = event.get("tick")
        if (type(tick) is not int or tick <= previous_tick or tick > start_tick + n - 1
                or not isinstance(event.get("records"), list) or not event["records"]):
            raise ValueError("Invalid, duplicated or out-of-order contact event")
        previous_tick = tick
        index = tick - start_tick
        if not np.isclose(event.get("elapsed_s", np.nan), index * dt, atol=1e-10, rtol=0):
            raise ValueError("Contact event elapsed time disagrees with physics tick")
        for row in event["records"]:
            if not isinstance(row, dict):
                raise ValueError("Saved contact point must be an object")
            if (row.get("tick") != tick
                    or not np.isclose(row.get("physics_dt_s", np.nan), dt, atol=1e-14, rtol=0)
                    or not np.isclose(row.get("interval_start_s", np.nan), (tick - 1) * dt, atol=1e-10, rtol=0)
                    or not np.isclose(row.get("interval_end_s", np.nan), tick * dt, atol=1e-10, rtol=0)):
                raise ValueError("Contact point clock disagrees with event")
            if (row.get("geom") not in spec.entries
                    or row.get("group") != spec.entries[row["geom"]]["group"]
                    or not isinstance(row.get("other_geom"), str)):
                raise ValueError("Contact group/geometry identity mismatch")
            for key in ("distance_m", "normal_force_N"):
                if not isinstance(row.get(key), (int, float)) or not np.isfinite(row[key]):
                    raise ValueError(f"Missing or invalid contact field: {key}")
            if row["normal_force_N"] < 0:
                raise ValueError("Negative own-normal contact force")
            for key in ("normal_other_to_drone_world", "relative_velocity_world_m_s",
                        "position_world_m", "force_on_drone_world_N", "impulse_on_drone_world_Ns"):
                value = np.asarray(row.get(key))
                if value.shape != (3,) or value.dtype.kind not in "fi" or not np.isfinite(value).all():
                    raise ValueError(f"Missing or invalid contact vector: {key}")
            if not np.isclose(np.linalg.norm(row["normal_other_to_drone_world"]), 1., atol=1e-9, rtol=0):
                raise ValueError("Saved contact normal is not a unit vector")
            if not np.allclose(np.asarray(row["force_on_drone_world_N"]) * dt,
                               row["impulse_on_drone_world_Ns"], atol=1e-12, rtol=0):
                raise ValueError("Contact force/impulse inconsistency")
            signed, loaded = row["distance_m"] <= 0, row["normal_force_N"] > 0
            flags["signed_contact"][index] |= signed
            flags["loaded_contact"][index] |= loaded
            flags["designated_loaded_contact"][index] |= (
                loaded and row["group"] in PATCH_GROUPS and row["other_geom"] in spec.legal_targets)
            if row["group"] == "body":
                body_signed[index] |= signed
                body_loaded[index] |= loaded
                body_signed_points += int(signed)
                body_loaded_points += int(loaded)
        events[tick] = event["records"]
    for i in range(1, n):
        scorer.observe(events.get(start_tick + i, []), states[i - 1], start_tick + i)
    contact = scorer.finish()
    if contact != outcome.get("contact"):
        raise ValueError("Native first-contact receipt disagrees with saved rows")
    for key, value in flags.items():
        saved = np.asarray(arrays.get("metric_" + key))
        if saved.dtype != np.bool_ or not np.array_equal(saved, value):
            raise ValueError(f"Saved contact flag disagrees with point records: {key}")
    trace = dict(time_s=time, **metrics, **flags)
    verdict = "QUALIFIED" if contact["qualified"] else "REJECTED"
    recovered = recovery_metrics(trace, recovery, native_first_contact=verdict, expected_dt_s=dt)
    if recovered != outcome.get("recovery"):
        raise ValueError("Recovery receipt disagrees with saved physical evidence")
    if (type(outcome.get("completed")) is not bool
            or type(outcome.get("consumed_steps")) is not int or outcome["consumed_steps"] != n - 1
            or "hard_failure" not in outcome
            or (outcome["hard_failure"] is not None and not isinstance(outcome["hard_failure"], str))):
        raise ValueError("Incomplete or inconsistent execution receipt")
    reached_horizon = bool(np.isclose(elapsed[-1], expected_horizon_s, atol=1e-10, rtol=0))
    if elapsed[-1] > expected_horizon_s + 1e-10 or (outcome["completed"] and not reached_horizon):
        raise ValueError("Declared completion/horizon mismatch")
    complete = bool(outcome["completed"] and reached_horizon)
    no_body_load = body_loaded_points == 0
    safe = bool(complete and outcome["hard_failure"] is None and not saturation.any()
                and contact["qualified"] and recovered["recovery"] == "PASS" and no_body_load)
    return dict(schema="rm27.saved_full_task_accounting/1", evidence_kind="SAVED_NATIVE_ROWS_ONLY",
                sample_count=n, command_count=len(commands), native_first_contact=verdict,
                native_first_contact_reason=contact["reason"], native_contact_exact=True,
                recovery=recovered, recovery_exact=True, completed=complete,
                hard_failure=outcome["hard_failure"], allocation_saturation_count=int(saturation.sum()),
                no_body_load="PASS" if no_body_load else "FAIL",
                body_signed_points=body_signed_points, body_loaded_points=body_loaded_points,
                body_signed_intervals=int(body_signed.sum()), body_loaded_intervals=int(body_loaded.sum()),
                qualified_contact_and_recovery=recovered["qualified_contact_and_recovery"],
                safe_full_task="PASS" if safe else "FAIL",
                new_physics_steps=0, new_native_rollouts=0, policy_inferences=0,
                structural_survival="UNKNOWN", runtime_handover_to_navigation="NOT_EVALUATED")


def load_saved_episode(directory, *, spec, recovery, **kwargs):
    """Read one existing native archive without rewriting any receipt."""
    directory = Path(directory)
    with np.load(directory / "trajectory.npz", allow_pickle=False) as archive:
        arrays = {key: archive[key] for key in archive.files}
    contacts = json.loads((directory / "contacts.json").read_text())
    outcome = json.loads((directory / "outcome.json").read_text())
    return assess_saved_episode(arrays, contacts, outcome, spec=spec, recovery=recovery, **kwargs)
