"""Continuous contact/recovery shooting adapter; offline freeze is the only CLI.

Native execution is separate from the CPU preflight. No policy is loaded. The
existing NativeContact plant, allocator and first-contact scorer are reused.
"""
from __future__ import annotations

import argparse
import copy
import fcntl
import json
from pathlib import Path

import numpy as np
from scipy.interpolate import BSpline
from scipy.optimize import minimize

from .asset import ROOT, digest, read_json, write_result
from .contact_task import ContactScorer, PATCH_GROUPS, load_contact_spec
from .flight import load_profile
from .flight_suite import rotation_matrix
from .normal_entry import recovery_metrics, verify_pins

RUN = ROOT / ".agents/runs/n1-r9-normal-entry"
OBJECTIVE = {
    "version": "normal-entry-region-shooting-v0",
    "tiers": {"qualified_and_recovered": 0, "qualified_only": 1,
              "unqualified": 2, "hard_failure": 3},
    "within_tier_weights": {"contact": .70, "recovery": .20, "actuator_lag": .05, "effort": .05},
    "search_gap_scale_m": .10,
    "basis": "Search-only .10 m plane-gap scale; other kinematic scales use native contact/recovery limits. Tier dominates all tie-breakers. Not a PPO reward, viability probability or success criterion.",
    "powell_xtol": .01, "powell_ftol": .0001,
    "seed_controls": "six zero normalized CTBR points (level trim), no teacher or phase timing",
}


def spline_commands(parameters, *, controls, hover_thrust_N):
    """Six cubic control points, [p,q,r,T] normalized -> physical [T,p,q,r]."""
    p = np.asarray(parameters, dtype=float)
    if p.size != 24 or not np.isfinite(p).all() or np.any(abs(p) > 1):
        raise ValueError("Expected 24 finite normalized CTBR coefficients in [-1,1]")
    if not isinstance(controls, int) or controls < 1 or not np.isfinite(hover_thrust_N) or hover_thrust_N <= 0:
        raise ValueError("Invalid command count or aircraft mass scale")
    knots = np.r_[np.zeros(4), 1/3, 2/3, np.ones(4)]
    a = BSpline(knots, p.reshape(6, 4), 3)(np.arange(controls) / controls)
    if np.any(abs(a) > 1 + 1e-12):
        raise ValueError("B-spline left the convex hull of its coefficients")
    return np.column_stack((hover_thrust_N * (1 + .5*a[:, 3]), 2*a[:, :3]))


def state_metrics(states, spec):
    x = np.asarray(states, dtype=float)
    if x.ndim != 2 or x.shape[1] != 13 or not np.isfinite(x).all():
        raise ValueError("Expected complete finite state13 trajectory")
    if not np.allclose(np.linalg.norm(x[:, 3:7], axis=1), 1, atol=1e-8, rtol=0):
        raise ValueError("Invalid quaternion history")
    region = spec.field_geometry["selection"]
    local = (x[:, :3] - spec.target_center) @ spec.target_rotation
    return dict(tilt_deg=np.degrees(np.arccos(np.clip(1-2*np.sum(x[:, 4:6]**2, axis=1), -1, 1))),
                body_rate_norm_rad_s=np.linalg.norm(x[:, 10:13], axis=1),
                speed_norm_m_s=np.linalg.norm(x[:, 7:10], axis=1),
                inside_airspace=np.all((local >= region["safety_lower_target_frame_m"])
                                      & (local <= region["safety_upper_target_frame_m"]), axis=1))


def continuous_episode(plant, commands, *, steps, recovery, envelope, scorer=None,
                       capture_integration=None):
    """Advance an existing boundary, with no reset or contact-triggered switch.

    `commands=None` holds motor targets for offline archived-tail adapter tests
    and trim preludes; shooting always supplies CTBR. Tests use saved samples,
    not substitute dynamics. Plant tick/time stay absolute; elapsed time is
    recorded separately. Contact records retain the original native ticks.
    """
    if not isinstance(steps, int) or steps < 1:
        raise ValueError("Positive integer physics-step allowance required")
    period = round(plant.profile.policy_dt_s / plant.dt)
    if period < 1 or not np.isclose(period*plant.dt, plant.profile.policy_dt_s, atol=1e-12, rtol=0):
        raise ValueError("Control period must contain whole native steps")
    if plant.tick % period:
        raise ValueError("Continuation must start at a control boundary")
    if commands is not None:
        commands = np.asarray(commands, dtype=float)
        if (commands.shape != ((steps+period-1)//period, 4) or not np.isfinite(commands).all()
                or np.any(commands[:, 0] < .5*plant.profile.hover_thrust_N)
                or np.any(commands[:, 0] > 1.5*plant.profile.hover_thrust_N)
                or np.any(abs(commands[:, 1:]) > 2)):
            raise ValueError("Commands violate the unchanged Direct-CTBR interface")
    scorer = ContactScorer(plant.spec) if scorer is None else scorer
    start_tick, start_time = plant.tick, float(plant.data.time)
    states, motors, targets, times = [], [], [], []
    full, contacts, applied, apply_times, clipped = [], [], [], [], []
    signed, loaded, designated = [False], [False], [False]

    def capture():
        states.append(plant.state().copy())
        motors.append(plant.motor_thrust_N.copy())
        targets.append(plant.data.ctrl.copy())
        times.append(float(plant.data.time))
        if capture_integration:
            full.append(capture_integration().copy())

    capture()
    touched = scorer.first_touch is not None
    hard_failure = None
    initial = state_metrics(states, plant.spec)
    if not initial["inside_airspace"][0]:
        hard_failure = "INITIAL_FLIGHT_VOLUME_EXIT"
    elif (initial["speed_norm_m_s"][0] > envelope["max_com_speed_m_s"]
          or initial["body_rate_norm_rad_s"][0] > envelope["max_body_rate_rad_s"]
          or initial["tilt_deg"][0] > envelope["max_tilt_deg"]):
        hard_failure = "INITIAL_FLIGHT_ENVELOPE"
    for k in range(steps):
        if hard_failure:
            break
        if commands is not None and k % period == 0:
            cmd = commands[k//period]
            saturated = bool(plant.set_ctbr(cmd))
            applied.append(cmd.copy()); apply_times.append(float(plant.data.time)); clipped.append(saturated)
            if saturated:
                hard_failure = "ALLOCATION_SATURATION"
                break
        try:
            rows = plant.step_physics()
        except RuntimeError as exc:
            hard_failure = f"NATIVE_INTEGRATION_ERROR: {exc}"
            break
        if plant.tick != start_tick + k + 1 or not np.isclose(
                plant.data.time, start_time+(k+1)*plant.dt, atol=1e-10, rtol=0):
            raise ValueError("Plant time/tick discontinuity")
        capture()
        is_signed = any(r["distance_m"] <= 0 for r in rows)
        is_loaded = any(r["normal_force_N"] > 0 for r in rows)
        is_designated = any(r["normal_force_N"] > 0 and r["group"] in PATCH_GROUPS
                            and r["other_geom"] in plant.spec.legal_targets for r in rows)
        signed.append(is_signed); loaded.append(is_loaded); designated.append(is_designated)
        if rows:
            contacts.append({"tick": plant.tick, "elapsed_s": (k+1)*plant.dt, "records": copy.deepcopy(rows)})
        scorer.observe(rows, plant.pre_state, plant.tick)  # Latches; never terminates the episode.
        touched = touched or is_signed or is_loaded
        metrics = state_metrics(np.asarray(states[-1:]), plant.spec)
        if not metrics["inside_airspace"][0]:
            hard_failure = "FLIGHT_VOLUME_EXIT"
        elif not touched:
            if metrics["speed_norm_m_s"][0] > envelope["max_com_speed_m_s"]:
                hard_failure = "PRECONTACT_SPEED_LIMIT"
            elif metrics["body_rate_norm_rad_s"][0] > envelope["max_body_rate_rad_s"]:
                hard_failure = "PRECONTACT_BODY_RATE_LIMIT"
            elif metrics["tilt_deg"][0] > envelope["max_tilt_deg"]:
                hard_failure = "PRECONTACT_TILT_LIMIT"
        for values in (motors[-1], targets[-1]):
            if not np.isfinite(values).all() or np.any(values < 0) or np.any(values > plant.profile.max_rotor_thrust_N):
                hard_failure = "ACTUATOR_STATE_LIMIT"
    outcome = copy.deepcopy(scorer.finish())
    metrics = state_metrics(np.asarray(states), plant.spec)
    trace = dict(time_s=np.asarray(times), **metrics,
                 signed_contact=np.asarray(signed), loaded_contact=np.asarray(loaded),
                 designated_loaded_contact=np.asarray(designated))
    verdict = "QUALIFIED" if outcome["qualified"] else "REJECTED"
    if len(times) > 1:
        recovered = recovery_metrics(trace, recovery, native_first_contact=verdict, expected_dt_s=plant.dt)
    else:
        recovered = {"recovery": "NOT_EVALUATED", "qualified_contact_and_recovery": "NOT_EVALUATED",
                     "trailing_clear_stable_s": 0., "reason": hard_failure}
    completed = plant.tick-start_tick == steps and not hard_failure
    return dict(states=np.asarray(states), motor_thrust_N=np.asarray(motors), motor_targets_N=np.asarray(targets),
                time_s=np.asarray(times), elapsed_s=np.asarray(times)-start_time, contacts=contacts,
                ctbr_Tpqr=np.asarray(applied).reshape(-1, 4), command_apply_time_s=np.asarray(apply_times),
                allocation_saturated=np.asarray(clipped, dtype=bool), integration_states=np.asarray(full),
                metrics=trace, contact=outcome, recovery=recovered, hard_failure=hard_failure,
                consumed_steps=plant.tick-start_tick, completed=bool(completed),
                qualified_contact_and_recovery=bool(completed and outcome["qualified"] and recovered["recovery"] == "PASS"))


def shooting_cost(episode, spec, profile, recovery):
    """Bounded within-tier physical-region surrogate, never an RL reward."""
    x = np.asarray(episode["states"])
    metrics = state_metrics(x, spec)
    rotation = rotation_matrix(x[:, 3:7])
    bottom = np.array([0., 0., spec.patch_face_z_m])
    point = x[:, :3] + np.einsum("nij,j->ni", rotation, bottom)
    local = (point-spec.target_center) @ spec.target_rotation
    velocity = x[:, 7:10] + np.einsum("nij,nj->ni", rotation, np.cross(x[:, 10:13], bottom))
    normal_speed = -(velocity @ spec.target_normal)
    tangent_speed = np.linalg.norm(velocity + normal_speed[:, None]*spec.target_normal, axis=1)
    angle = np.degrees(np.arccos(np.clip(rotation[:, :, 2] @ spec.target_normal, -1, 1)))
    t = spec.config["thresholds"]
    violation = (np.sum((local[:, :2]/spec.region_halfsize_m)**2, axis=1)
                 + (local[:, 2]/OBJECTIVE["search_gap_scale_m"])**2
                 + (angle/t["alignment_max_deg"])**2
                 + (np.maximum(t["normal_speed_min_m_s"]-normal_speed, 0)/t["normal_speed_max_m_s"])**2
                 + (np.maximum(normal_speed-t["normal_speed_max_m_s"], 0)/t["normal_speed_max_m_s"])**2
                 + (np.maximum(tangent_speed-t["tangent_speed_max_m_s"], 0)/t["tangent_speed_max_m_s"])**2
                 + (np.maximum(metrics["body_rate_norm_rad_s"]-t["body_rate_max_rad_s"], 0)/t["body_rate_max_rad_s"])**2)
    # A single physical state must simultaneously satisfy the approach terms.
    contact = float(np.min(violation)/(1+np.min(violation)))
    n = max(1, round(recovery["clear_stable_duration_s"] / spec.dt))
    window = slice(-n, None)
    r = (np.maximum(metrics["tilt_deg"][window]/recovery["tilt_max_deg"]-1, 0)**2
         + np.maximum(metrics["body_rate_norm_rad_s"][window]/recovery["body_rate_norm_max_rad_s"]-1, 0)**2
         + np.maximum(metrics["speed_norm_m_s"][window]/recovery["speed_norm_max_m_s"]-1, 0)**2)
    window_deficit = max(0., 1-episode["recovery"]["trailing_clear_stable_s"]/recovery["clear_stable_duration_s"])
    r = float(np.mean(r)) + window_deficit
    lag = float(np.linalg.norm(episode["motor_targets_N"][-1]-episode["motor_thrust_N"][-1])/profile.hover_thrust_N)
    u = episode["ctbr_Tpqr"]
    effort = float(np.mean(np.column_stack((u[:, 0]/profile.hover_thrust_N-1, u[:, 1:]/2))**2)) if len(u) else 0.
    components = dict(contact=contact, recovery=r/(1+r), actuator_lag=lag/(1+lag), effort=effort/(1+effort))
    tier = (3 if episode["hard_failure"] or not episode["completed"] else
            0 if episode["qualified_contact_and_recovery"] else 1 if episode["contact"]["qualified"] else 2)
    within = sum(OBJECTIVE["within_tier_weights"][k]*v for k, v in components.items())
    if not np.isfinite(within) or not 0 <= within < 1:
        raise ValueError("Invalid bounded objective")
    return {"cost": tier+within, "tier": tier, "components": components,
            "basis": "Physical-region search heuristic; native contact and recovery decide qualification"}


class BudgetExhausted(RuntimeError):
    pass


class Reservations:
    """Serial, persistent charge-before-call journal. Failed calls are not refunded."""
    def __init__(self, directory, manifest):
        self.directory = Path(directory)
        self.directory.mkdir(parents=True, exist_ok=True)
        self.manifest = manifest
        self.rows = {r["candidate_id"]: r for r in manifest["candidates"]}

    def reserve(self, kind, candidate_id):
        row = self.rows[candidate_id]
        pilot = self.manifest["specification"]["proposed_pilot"]
        caps = {"prelude": pilot["prelude_integrations_cap"],
                "optimization": pilot["optimization_integrations_cap"],
                "validation": pilot["native_validations_cap"]}
        if kind not in caps or kind == "optimization" and row["perturbation_sign"] != 0:
            raise ValueError("Only frozen nominal anchors can be optimized")
        with (self.directory/"reservation.lock").open("a") as lock:
            fcntl.flock(lock, fcntl.LOCK_EX)
            charges = [read_json(p) for p in self.directory.glob("charge-*.json")]
            same = [x for x in charges if x["kind"] == kind]
            cap = pilot["maximum_objective_calls_per_nominal"] if kind == "optimization" else 1
            if len(same) >= caps[kind] or sum(x["candidate_id"] == candidate_id for x in same) >= cap:
                raise BudgetExhausted(f"{kind} allowance exhausted for {candidate_id}")
            charge = dict(index=len(charges)+1, kind=kind, candidate_id=candidate_id, status="CHARGED_NO_REFUND")
            write_result(self.directory/f'charge-{charge["index"]:05d}.json', charge)
            return charge


class NativeBranch:
    """Lazy native adapter. Not constructed by offline preflight or freeze."""
    def __init__(self):
        import mujoco
        from .contact_native import NativeContact
        self.mj = mujoco
        self.plant = NativeContact(load_profile(), load_contact_spec())
        self.mask = mujoco.mjtState.mjSTATE_INTEGRATION

    def integration(self):
        vector = np.empty(self.mj.mj_stateSize(self.plant.model, self.mask))
        self.mj.mj_getState(self.plant.model, self.plant.data, vector, self.mask)
        return vector

    def snapshot(self, *, predecessor_ctbr, remaining_horizon_s):
        p = self.plant
        return dict(model=copy.deepcopy(p.metadata), integration=self.integration(), mask=int(self.mask),
                    tick=p.tick, dt=p.dt, state13=p.state(), actual_motors=p.motor_thrust_N,
                    held_targets=p.data.ctrl.copy(), predecessor_ctbr=np.asarray(predecessor_ctbr).copy(),
                    remaining_horizon_s=remaining_horizon_s, control_phase="BOUNDARY_BEFORE_NEXT_CTBR_APPLY",
                    estimator_history=None, observation_mode="SIMULATOR_STATE_FEASIBILITY_ONLY")

    def restore(self, snapshot):
        p, mj = self.plant, self.mj
        if snapshot["model"] != p.metadata or snapshot["mask"] != int(self.mask) or snapshot["dt"] != p.dt:
            raise ValueError("Native branch model/mask/time-step mismatch")
        v = np.asarray(snapshot["integration"], dtype=float)
        if v.shape != self.integration().shape or not np.isfinite(v).all():
            raise ValueError("Incomplete native integration state")
        if snapshot["control_phase"] != "BOUNDARY_BEFORE_NEXT_CTBR_APPLY" or snapshot["remaining_horizon_s"] <= 0:
            raise ValueError("Invalid branch phase/horizon")
        mj.mj_setState(p.model, p.data, v, self.mask)
        # Update derived kinematics, then retain every integration component,
        # including recorded warmstart and held commands, exactly as captured.
        mj.mj_forward(p.model, p.data)
        mj.mj_setState(p.model, p.data, v, self.mask)
        p.tick = int(snapshot["tick"])
        p.pre_state = p.state().copy()
        np.testing.assert_array_equal(self.integration(), v)
        np.testing.assert_array_equal(p.state(), snapshot["state13"])
        np.testing.assert_array_equal(p.data.act, snapshot["actual_motors"])
        np.testing.assert_array_equal(p.data.ctrl, snapshot["held_targets"])
        if not np.isclose(p.data.time, p.tick*p.dt, atol=1e-12, rtol=0):
            raise ValueError("Restored epoch/tick mismatch")
        return self.integration()

    def clearance(self):
        def finite_registered_gap(model, data, aircraft, finite):
            best = float("inf"); pair = None
            for a in aircraft:
                for b in finite:
                    gap = self.mj.mj_geomDistance(model, data, a, b, max(best, 1.), None)
                    if gap < best: best, pair = float(gap), (a, b)
            return best, pair, len(aircraft) * len(finite)
        p = self.plant
        # This reuses only the numerical geometry routine, not the rejected R4
        # potential. Finite field objects plus planes are all checked.
        aircraft = [p.model.geom(n).id for n in p.spec.entries]
        field = [i for i in range(p.model.ngeom) if p.model.geom(i).name not in p.spec.entries
                 and (p.model.geom_contype[i] or p.model.geom_conaffinity[i])]
        plane_type = int(self.mj.mjtGeom.mjGEOM_PLANE)
        finite = [i for i in field if p.model.geom_type[i] != plane_type]
        planes = [i for i in field if p.model.geom_type[i] == plane_type]
        best, queries, pair = float("inf"), 0, None
        for start in range(0, len(aircraft), 256):
            if finite:
                gap, closest, count = finite_registered_gap(p.model, p.data, aircraft[start:start+256], finite)
                queries += count
                if gap < best:
                    best, pair = gap, closest
        for a in aircraft:
            for b in planes:
                gap = self.mj.mj_geomDistance(p.model, p.data, a, b, max(best, 1.), None)
                queries += 1
                if gap < best:
                    best, pair = float(gap), (a, b)
        if pair is None or not np.isfinite(best):
            raise ValueError("Finite-body clearance unavailable")
        return dict(gap_m=best, pair=[p.model.geom(i).name for i in pair], queries=queries)


def prepare_candidate(branch, candidate_id, manifest, reservations):
    """A charged, normal moving-flight prelude; no handover state overwrite.

    This native path is implemented but not executed by CPU preflight. It
    returns the reached boundary and complete prelude history, including any
    invalid outcome. It never patches the reached state to match the proposal.
    """
    row = next(r for r in manifest["candidates"] if r["candidate_id"] == candidate_id)
    cfg = manifest["specification"]
    charge = reservations.reserve("prelude", candidate_id)
    p = branch.plant
    initial = np.asarray(row["state13_proposal"], dtype=float).copy()
    initial[:3] = row["prelude_start_position_world_m_proposal"]
    initial_contacts = p.reset(initial)
    # This is the sole scenario initialization, before the normal-flight
    # prelude. No pose/motor reset is permitted at handover or first touch.
    np.testing.assert_array_equal(p.data.act, row["actual_motor_thrust_N_proposal"])
    np.testing.assert_array_equal(p.data.ctrl, row["held_motor_targets_N_proposal"])
    gap = branch.clearance()
    if gap["gap_m"] <= 0 or any(r["distance_m"] <= 0 or r["normal_force_N"] > 0 for r in initial_contacts):
        return dict(charge=charge, status="INVALID_INITIAL_CLEARANCE", initial_clearance=gap, boundary=None, prelude=None)
    command = np.asarray(row["predecessor_executed_CTBR_Tpqr_proposal"])
    duration = cfg["initialization"]["normal_flight_prelude_s"]
    commands = np.tile(command, (round(duration/p.profile.policy_dt_s), 1))
    episode = continuous_episode(p, commands, steps=round(duration/p.dt), recovery=cfg["recovery"],
                                 envelope=read_json(ROOT/"configs/rm27_asm2_handover.json")["flight_envelope"],
                                 capture_integration=branch.integration)
    boundary = None
    if episode["completed"] and not episode["contacts"]:
        gap_after = branch.clearance()
        if gap_after["gap_m"] > 0:
            boundary = branch.snapshot(predecessor_ctbr=command,
                                       remaining_horizon_s=cfg["proposed_pilot"]["episode_horizon_s"])
            boundary["candidate_id"] = candidate_id
            boundary["proposal_residual_state13"] = (p.state()-row["state13_proposal"]).tolist()
            branch.restore(boundary)  # exact native readback, no additional step
    else:
        gap_after = None
    return dict(charge=charge, status="BOUNDARY_READY" if boundary is not None else "PRELUDE_REJECTED",
                initial_clearance=gap, boundary_clearance=gap_after, boundary=boundary, prelude=episode)


def optimize_candidate(branch, boundary, candidate_id, manifest, reservations, *, on_evaluation):
    """One bounded search. Caller must first validate/freeze native prelude.

    No automatic campaign, retries, extra final rollout or validation here.
    `on_evaluation` must retain every failed outcome and the best trajectory.
    """
    row = next(r for r in manifest["candidates"] if r["candidate_id"] == candidate_id)
    if row["perturbation_sign"]:
        raise ValueError("Perturbations reuse their nominal controls")
    cfg = manifest["specification"]
    pilot = cfg["proposed_pilot"]
    horizon = pilot["episode_horizon_s"]
    if boundary["candidate_id"] != candidate_id or boundary["remaining_horizon_s"] != horizon:
        raise ValueError("Remaining horizon differs from frozen complete-task horizon")
    best = None
    def objective(parameters):
        nonlocal best
        charge = reservations.reserve("optimization", candidate_id)
        # Charge is durable before restore, decoding, simulation or callback.
        try:
            branch.restore(boundary)
            plant = branch.plant
            commands = spline_commands(parameters, controls=round(horizon/plant.profile.policy_dt_s),
                                       hover_thrust_N=plant.profile.hover_thrust_N)
            episode = continuous_episode(plant, commands, steps=round(horizon/plant.dt), recovery=cfg["recovery"],
                                         envelope=read_json(ROOT/"configs/rm27_asm2_handover.json")["flight_envelope"])
            score = shooting_cost(episode, plant.spec, plant.profile, cfg["recovery"])
        except Exception as exc:
            on_evaluation(dict(charge=charge, parameters=np.asarray(parameters).tolist(),
                               status="TECHNICAL_FAILURE", error=f"{type(exc).__name__}: {exc}"), None)
            raise  # Stop the invalid search; no retry or disguised objective.
        entry = dict(charge=charge, parameters=np.asarray(parameters).tolist(), **score)
        on_evaluation(entry, episode)
        if episode["hard_failure"] and episode["hard_failure"].startswith("NATIVE_INTEGRATION_ERROR"):
            raise RuntimeError(episode["hard_failure"])
        if best is None or entry["cost"] < best["cost"]:
            best = entry
        return entry["cost"]
    status = "SOLVER_FINISHED"
    try:
        result = minimize(objective, np.zeros(24), method="Powell", bounds=[(-1., 1.)]*24,
                          options=dict(maxfev=pilot["maximum_objective_calls_per_nominal"],
                                       xtol=OBJECTIVE["powell_xtol"], ftol=OBJECTIVE["powell_ftol"]))
        status = str(result.message)
    except BudgetExhausted:
        status = "CALL_BUDGET_EXHAUSTED"
    return dict(status=status, best=best, native_validation="NOT_RUN", learned_policy_success=False)


def validate_candidate(branch, boundary, candidate_id, parameters, manifest, reservations):
    """Exactly one fresh native integration of saved controls; no extra replay."""
    charge = reservations.reserve("validation", candidate_id)
    if boundary["candidate_id"] != candidate_id:
        raise ValueError("Validation belongs to another physical boundary")
    cfg = manifest["specification"]
    horizon = cfg["proposed_pilot"]["episode_horizon_s"]
    if boundary["remaining_horizon_s"] != horizon:
        raise ValueError("Validation horizon changed")
    branch.restore(boundary)
    p = branch.plant
    commands = spline_commands(parameters, controls=round(horizon/p.profile.policy_dt_s), hover_thrust_N=p.profile.hover_thrust_N)
    result = continuous_episode(p, commands, steps=round(horizon/p.dt), recovery=cfg["recovery"],
                                envelope=read_json(ROOT/"configs/rm27_asm2_handover.json")["flight_envelope"],
                                capture_integration=branch.integration)
    return dict(charge=charge, result=result, learned_policy_success=False)


def save_episode(directory, episode):
    """Retain arrays and every reported contact; no physics replay for export."""
    directory = Path(directory)
    directory.mkdir(parents=True, exist_ok=False)
    arrays = {k: v for k, v in episode.items() if isinstance(v, np.ndarray)}
    arrays.update({"metric_"+k: v for k, v in episode["metrics"].items()})
    with (directory/"trajectory.npz").open("xb") as stream:
        np.savez_compressed(stream, **arrays)
    summary = {k: v for k, v in episode.items() if k not in arrays and k not in ("metrics", "contacts")}
    write_result(directory/"contacts.json", episode["contacts"])
    write_result(directory/"outcome.json", summary)
    return summary


def run_pilot(output, execution_manifest):
    """Future explicitly authorized entry point. Never called by freeze/tests.

    Serial write-once campaign, no automatic restart, replacement or extension.
    Native prelude/restore checks are charged within the proposed allowances.
    """
    execution = read_json(execution_manifest)
    verify_pins(execution)
    if digest(RUN/"candidate_manifest.json") != execution["candidate_manifest_sha256"]:
        raise ValueError("Candidate design revision changed")
    manifest = read_json(RUN/"candidate_manifest.json")
    if execution["objective"] != OBJECTIVE or execution["budget"] != manifest["specification"]["proposed_pilot"]:
        raise ValueError("Execution objective/budget differs from the reviewed freeze")
    output = Path(output)
    output.mkdir(parents=True, exist_ok=False)
    write_result(output/"started.json", dict(execution_manifest_sha256=digest(execution_manifest),
                                             candidate_manifest_sha256=execution["candidate_manifest_sha256"],
                                             ppo_transitions=0, replay_reruns=0))
    reservations = Reservations(output/"reservations", manifest)
    outcomes, best = [], {}
    try:
        branch = NativeBranch()
        # Stable order is predeclared, never changed after observing outcomes.
        ordered = sorted(manifest["candidates"], key=lambda r: (r["perturbation_sign"] != 0, r["sobol_index"], r["perturbation_sign"]))
        for row in ordered:
            candidate_id = row["candidate_id"]
            folder = output/candidate_id
            folder.mkdir(parents=True, exist_ok=False)
            nominal_id = row["anchor_id"] + "/nominal"
            if row["perturbation_sign"] and nominal_id not in best:
                record = dict(candidate_id=candidate_id, status="NOT_RUN_PARENT_HAS_NO_SEQUENCE")
                write_result(folder/"result.json", record); outcomes.append(record)
                continue
            prepared = prepare_candidate(branch, candidate_id, manifest, reservations)
            episode = prepared.pop("prelude")
            boundary = prepared.pop("boundary")
            write_result(folder/"prelude_result.json", prepared)
            if episode is not None:
                save_episode(folder/"prelude", episode)
            if boundary is None:
                record = dict(candidate_id=candidate_id, status=prepared["status"], evaluated=False)
                write_result(folder/"result.json", record); outcomes.append(record)
                continue
            write_result(folder/"boundary.json", {k: v.tolist() if isinstance(v, np.ndarray) else v for k, v in boundary.items()})
            best_saved = None
            if not row["perturbation_sign"]:
                def record_evaluation(entry, trajectory):
                    nonlocal best_saved
                    location = folder/"optimization"/f'{entry["charge"]["index"]:05d}'
                    location.mkdir(parents=True, exist_ok=False)
                    write_result(location/"objective.json", entry)
                    if trajectory is not None:
                        summary = {k: trajectory[k] for k in ("contact", "recovery", "hard_failure", "completed", "consumed_steps", "qualified_contact_and_recovery")}
                        write_result(location/"outcome.json", summary)
                        if best_saved is None or entry["cost"] < best_saved["cost"]:
                            save_episode(location/"best_trace", trajectory)
                            best_saved = dict(cost=entry["cost"], path=location/"best_trace/trajectory.npz")
                result = optimize_candidate(branch, boundary, candidate_id, manifest, reservations, on_evaluation=record_evaluation)
                write_result(folder/"optimization_result.json", result)
                if result["best"] is None:
                    raise RuntimeError("No optimizer evaluation returned an outcome")
                best[candidate_id] = result["best"]["parameters"]
            parameters = best[nominal_id]
            validated = validate_candidate(branch, boundary, candidate_id, parameters, manifest, reservations)
            episode = validated["result"]
            summary = save_episode(folder/"validation", episode)
            reproduction = None
            if not row["perturbation_sign"]:
                with np.load(best_saved["path"], allow_pickle=False) as saved:
                    reproduction = {k: bool(np.array_equal(saved[k], episode[k])) for k in
                                    ("states", "motor_thrust_N", "motor_targets_N", "ctbr_Tpqr", "time_s")}
                if not all(reproduction.values()):
                    write_result(folder/"reproduction_failure.json", reproduction)
                    raise RuntimeError("Optimized sequence failed exact native validation reproduction")
            # Legacy viewer export is retired from the Recovery tree.
            raise RuntimeError("Legacy replay export is unavailable in Recovery")
            # Existing viewer-compatible file, made from the stored rollout.
            index = np.unique(np.r_[np.arange(0, len(episode["states"]), 50), len(episode["states"])-1])
            replay_result = dict(contact=episode["contact"], reason=("QUALIFIED_CONTACT_AND_RECOVERY" if episode["qualified_contact_and_recovery"]
                                 else episode["hard_failure"] or episode["contact"]["reason"]+" / "+episode["recovery"]["reason"]))
            save_replay(folder/"replay.npz", candidate_id,
                        (episode["states"][index], episode["elapsed_s"][index], episode["ctbr_Tpqr"]),
                        replay_result, branch.plant.spec.target_center,
                        target_mesh(branch.plant, branch.plant.spec.legal_targets), branch.plant.profile.policy_dt_s)
            record = dict(candidate_id=candidate_id, status="EVALUATED", evaluated=True, charge=validated["charge"],
                          result=summary, native_reproduction=reproduction, learned_policy_success=False)
            write_result(folder/"result.json", record); outcomes.append(record)
        write_result(output/"results.json", dict(candidates=outcomes, selected_design_ids=16,
                                                 evaluated=sum(r.get("evaluated", False) for r in outcomes),
                                                 short_term_goal_met=any(r.get("result", {}).get("qualified_contact_and_recovery", False) for r in outcomes),
                                                 generalized_region="NOT_ESTABLISHED", ppo_transitions=0, replay_reruns=0))
    except Exception as exc:
        write_result(output/"technical_failure.json", dict(error=f"{type(exc).__name__}: {exc}",
                                                           completed_outcomes=outcomes,
                                                           unevaluated_ids=[r["candidate_id"] for r in manifest["candidates"]
                                                                            if r["candidate_id"] not in {x["candidate_id"] for x in outcomes}],
                                                           automatic_retry=False))
        raise
    return outcomes


def freeze_execution(output):
    """Write a reviewable execution specification; no native imports or calls."""
    manifest = read_json(RUN/"candidate_manifest.json")
    verify_pins(manifest)
    paths = [Path(__file__), ROOT/"tests/test_asm2_entry_feasibility.py",
             ROOT/"src/rm27_asm2/contact_native.py", ROOT/"src/rm27_asm2/native.py",
             ROOT/"src/rm27_asm2/native_resolution.py", ROOT/"src/rm27_asm2/flight_native.py",
             ROOT/"src/rm27_asm2/flight_suite.py",
             ROOT/"src/rm27_asm2/contact_witness.py",
             ROOT/"configs/rm27_asm2_handover.json"]
    result = dict(schema="rm27.local_normal_entry_execution/1", study_id=manifest["study_id"],
                  status="OFFLINE_FREEZE_NATIVE_PREFLIGHT_AND_BUDGET_APPROVAL_REQUIRED",
                  candidate_manifest_sha256=digest(RUN/"candidate_manifest.json"),
                  source_pins={**manifest["source_pins"], **{str(p.relative_to(ROOT)): digest(p) for p in paths}},
                  objective=OBJECTIVE, budget=manifest["specification"]["proposed_pilot"],
                  short_term_goal="One model-feasible normal moving entry with native-qualified first contact and final stable free flight, plus saved-data replay; not an RL success or robustness claim",
                  native_preflight=["real prelude full-body clearance and trim",
                                    "exact mjSTATE_INTEGRATION restore at each control boundary",
                                    "first-command timing, held targets and continuous clock",
                                    "one charged replay comparison within first nominal validation; no extra rollouts"],
                  contact_termination="Never stop solely on signed/load/scorer event; latch original verdict",
                  hard_stops="Crop exit, native numerical failure, actuator limit/saturation; old speed/rate/tilt limits before first contact only",
                  observation="Simulator-state feasibility only; no actor or invented EstimatedState",
                  freeze_consumed=dict(native_rollouts=0, simulator_steps=0, policy_inferences=0, ppo_transitions=0),
                  pilot_execution_authorized=False)
    write_result(output, result)
    return result


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--freeze", required=True, type=Path)
    freeze_execution(parser.parse_args().freeze)
