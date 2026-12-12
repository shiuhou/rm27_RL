"""Local design candidates and offline recovery accounting; never runs a plant.

This is not a G0 schema, reset admission service, controller, or task environment.
The synthetic states are analytic trim *proposals*. Native clearance, force
balance, history and integration-state restore remain separate execution gates.
"""
from __future__ import annotations

import argparse
import copy
import json
from pathlib import Path

import numpy as np
import scipy
from scipy.stats import qmc

from .asset import ROOT, digest, write_result
from .contact_task import load_contact_spec
from .flight import load_profile

CONFIG = ROOT / "configs/rm27_asm2_normal_entry.json"


def approach_axes(target_rotation):
    """Outward horizontal axis, transverse axis, gravity-up; right handed.

    Standoff is measured along the horizontal projection of outward normal.
    Velocity approaches in the opposite direction; height is not normal gap.
    """
    rotation = np.asarray(target_rotation, dtype=float)
    if (rotation.shape != (3, 3) or not np.isfinite(rotation).all()
            or not np.allclose(rotation.T @ rotation, np.eye(3), atol=1e-12, rtol=0)
            or np.linalg.det(rotation) < 0):
        raise ValueError("Expected registered right-handed target rotation")
    up = np.array([0., 0., 1.])
    outward = rotation[:, 2] - (rotation[:, 2] @ up) * up
    if np.linalg.norm(outward) < 1e-8:
        raise ValueError("Horizontal approach direction is undefined for this target")
    outward /= np.linalg.norm(outward)
    across = rotation[:, 1]
    if abs(across @ up) > 1e-10 or abs(across @ outward) > 1e-10:
        raise ValueError("This centered entry family requires horizontal across tangent")
    # Body X points toward the target, body Z remains gravity-up.
    forward = -outward
    body_y = np.cross(up, forward)
    if body_y @ across < 1. - 1e-10:
        raise ValueError("Registered across sign does not match this approach family")
    return outward, across, up


def build_manifest(config_path=CONFIG):
    """Deterministic, outcome-independent selection; file reads and algebra only."""
    config_path = Path(config_path)
    config = json.loads(config_path.read_text())
    if (config["schema"] != "rm27.local_normal_entry_design/1"
            or config["data_kind"] != "LOCAL_SYNTHETIC_DESIGN_NOT_G0"):
        raise ValueError("Not a local normal-entry design")
    expected = ["horizontal_standoff_m", "gravity_height_m", "approach_speed_m_s", "across_offset_m"]
    if [v["name"] for v in config["variables"]] != expected:
        raise ValueError("Design feature order changed")
    bounds = np.asarray([v["bounds"] for v in config["variables"]], dtype=float)
    if (bounds.shape != (4, 2) or not np.isfinite(bounds).all()
            or np.any(bounds[:, 0] >= bounds[:, 1]) or bounds[0, 0] <= 0 or bounds[2, 0] <= 0):
        raise ValueError("Invalid moving-approach domain")
    points = qmc.Sobol(4, scramble=True, seed=config["seed"]).random_base2(config["sobol_power"])
    values = qmc.scale(points, bounds[:, 0], bounds[:, 1])
    profile, spec = load_profile(), load_contact_spec()
    outward, across, up = approach_axes(spec.target_rotation)
    yaw = np.arctan2(-outward[1], -outward[0])
    quaternion = [float(np.cos(yaw / 2)), 0., 0., float(np.sin(yaw / 2))]
    command = [profile.hover_thrust_N, 0., 0., 0.]
    selection = config["sensitivity"]["nominal_indices"]
    if len(set(selection)) != len(selection) or any(i < 0 or i >= len(values) for i in selection):
        raise ValueError("Invalid frozen sensitivity selection")
    crop = spec.field_geometry["selection"]
    lower = np.asarray(crop["safety_lower_target_frame_m"])
    upper = np.asarray(crop["safety_upper_target_frame_m"])
    rows = []
    for index, (distance, height, speed, lateral) in enumerate(values):
        anchor = f"normal-entry-{index:02d}"
        variants = [("nominal", 0)] + ([("across-minus", -1), ("across-plus", 1)] if index in selection else [])
        for variant, sign in variants:
            position = spec.target_center + distance * outward + height * up + lateral * across
            velocity = -speed * outward
            position += sign * config["sensitivity"]["across_position_m"] * across
            velocity += sign * config["sensitivity"]["across_velocity_m_s"] * across
            local = spec.target_rotation.T @ (position - spec.target_center)
            state = [*position.tolist(), *quaternion, *velocity.tolist(), 0., 0., 0.]
            rows.append({
                "candidate_id": f"{anchor}/{variant}", "anchor_id": anchor,
                "source_family": "local-level-translating-trim-v0", "split": "development_design",
                "sobol_index": index, "unit_sobol": points[index].tolist(),
                "design_variables": dict(zip(expected, values[index].tolist())),
                "perturbation_sign": sign, "state13_proposal": state,
                "position_target_slope_across_normal_m": local.tolist(),
                "actual_motor_thrust_N_proposal": profile.hover_motor_thrust_N.tolist(),
                "held_motor_targets_N_proposal": profile.hover_motor_thrust_N.tolist(),
                "predecessor_executed_CTBR_Tpqr_proposal": command,
                "prelude_start_position_world_m_proposal": (position - velocity * config["initialization"]["normal_flight_prelude_s"]).tolist(),
                "optimizer_role": "optimize" if sign == 0 else "reuse_nominal_sequence_no_reoptimization",
                "checks": {"com_inside_crop": bool(np.all((local >= lower) & (local <= upper))),
                           "algebraic_motor_limits": bool(np.all((profile.hover_motor_thrust_N > 0) & (profile.hover_motor_thrust_N < profile.max_rotor_thrust_N))),
                           "finite_body_clearance": "NOT_RUN", "native_trim_and_history": "NOT_RUN",
                           "physical_branch_ready": "BLOCKED", "native_outcome": "NOT_EVALUATED"},
                "native_integration_state": None, "estimator_history": None,
                "remaining_episode_horizon_s_proposal": config["proposed_pilot"]["episode_horizon_s"],
            })
    pilot = config["proposed_pilot"]
    if (len(values) != pilot["nominal_count"] or len(rows) - len(values) != pilot["sensitivity_count"]
            or len(rows) != pilot["native_validations_cap"]
            or len(rows) != pilot["prelude_integrations_cap"]
            or pilot["optimization_integrations_cap"] != len(values) * pilot["maximum_objective_calls_per_nominal"]
            or pilot["ppo_transitions_cap"] != 0 or pilot["replay_reruns_cap"] != 0):
        raise ValueError("Candidate counts and frozen budget disagree")
    paths = [config_path, Path(__file__), ROOT / "src/rm27_asm2/flight.py",
             ROOT / "src/rm27_asm2/contact_task.py", ROOT / "src/rm27_asm2/asset.py",
             ROOT / "configs/rm27_asm2_flight.json", ROOT / "configs/rm27_asm2_contact.json",
             ROOT / "configs/rm27_asm2_collision.json"]
    paths += [ROOT / path for path in profile.source_pins]
    paths += [ROOT / spec.config[k]["path"] for k in ("field_geometry", "registration", "field_fixture", "diagnostic_fixtures")]
    collision = json.loads((ROOT / "configs/rm27_asm2_collision.json").read_text())
    paths += [ROOT / collision["asset_root"] / path for path in collision["pins"]]
    paths += [ROOT / collision["candidate_usd"], ROOT / collision["field_usd"]]
    pins = {str(p.relative_to(ROOT)): digest(p) for p in paths}
    return {"schema": config["schema"], "study_id": config["study_id"],
            "status": "FROZEN_DESIGN_EXECUTION_NOT_AUTHORIZED", "data_kind": config["data_kind"],
            "runtime": {"numpy": np.__version__, "scipy": scipy.__version__},
            "source_pins": pins, "specification": copy.deepcopy(config),
            "frame": {"target_center_world_m": spec.target_center.tolist(),
                      "target_rotation_columns_slope_across_outward": spec.target_rotation.tolist(),
                      "horizontal_outward_world": outward.tolist(), "gravity_up_world": up.tolist()},
            "timing": {"native_dt_s": spec.dt, "control_dt_s": profile.policy_dt_s},
            "counts": {"nominal_anchors": len(values), "correlated_variants": len(rows) - len(values),
                       "independent_source_families": 1, "eligible": 0, "evaluated": 0},
            "candidates": rows}


def verify_pins(manifest, root=ROOT):
    for relative, expected in manifest["source_pins"].items():
        path = (Path(root) / relative).resolve()
        if not path.is_relative_to(Path(root).resolve()) or digest(path) != expected:
            raise ValueError(f"Design source changed: {relative}")


def recovery_metrics(trace, thresholds, *, native_first_contact, expected_dt_s):
    """Assess complete saved/synthetic samples, without changing native scoring.

    Row i contact flags cover the preceding physics interval (t[i-1], t[i]].
    Endpoint tilt/rate/speed must both satisfy the stable interval gate. Signed
    contact OR positive-gap loading interrupts free flight. A later recontact
    restarts the 0.5 s clock but does not veto eventual recovery. The trailing
    window must qualify: an earlier recovery followed by relapse is not PASS.
    No interpolation across missing samples or fallback for absent fields.
    """
    if native_first_contact not in ("QUALIFIED", "REJECTED", "NOT_EVALUATED"):
        raise ValueError("Pass the unchanged native verdict separately")
    time = np.asarray(trace["time_s"], dtype=float)
    if (time.ndim != 1 or len(time) < 2 or not np.isfinite(time).all()
            or not np.isfinite(expected_dt_s) or expected_dt_s <= 0
            or not np.allclose(np.diff(time), expected_dt_s, atol=1e-10, rtol=0)):
        raise ValueError("Recovery needs contiguous finite physics samples")
    scalars = {}
    for key in ("tilt_deg", "body_rate_norm_rad_s", "speed_norm_m_s"):
        value = np.asarray(trace[key], dtype=float)
        if value.shape != time.shape or not np.isfinite(value).all() or np.any(value < 0):
            raise ValueError(f"Invalid physical metric: {key}")
        scalars[key] = value
    flags = {}
    for key in ("signed_contact", "loaded_contact", "designated_loaded_contact", "inside_airspace"):
        value = np.asarray(trace[key])
        if value.shape != time.shape or value.dtype != np.bool_:
            raise ValueError(f"Missing or non-boolean evidence: {key}")
        flags[key] = value
    if np.any(flags["designated_loaded_contact"] & ~flags["loaded_contact"]):
        raise ValueError("Designated loading requires actual loading")
    if native_first_contact == "QUALIFIED" and not flags["designated_loaded_contact"].any():
        raise ValueError("Qualified receipt inconsistent with designated-load trace")
    names = ("clear_stable_duration_s", "tilt_max_deg", "body_rate_norm_max_rad_s", "speed_norm_max_m_s")
    if any(not np.isfinite(thresholds[k]) or thresholds[k] <= 0 for k in names):
        raise ValueError("Invalid preregistered recovery thresholds")
    stable = ((scalars["tilt_deg"] <= thresholds["tilt_max_deg"])
              & (scalars["body_rate_norm_rad_s"] <= thresholds["body_rate_norm_max_rad_s"])
              & (scalars["speed_norm_m_s"] <= thresholds["speed_norm_max_m_s"])
              & flags["inside_airspace"])
    touching = flags["signed_contact"] | flags["loaded_contact"]
    seen_loaded = bool(flags["loaded_contact"][0])
    start = None
    longest = 0.
    for i in range(1, len(time)):
        seen_loaded = seen_loaded or bool(flags["loaded_contact"][i])
        if seen_loaded and not touching[i] and stable[i - 1] and stable[i]:
            if start is None:
                start = float(time[i - 1])
            longest = max(longest, float(time[i]) - start)
        else:
            start = None
    trailing = 0. if start is None else float(time[-1]) - start
    recovered = bool(seen_loaded and trailing + 1e-10 >= thresholds["clear_stable_duration_s"]
                     and flags["inside_airspace"].all())
    reason = ("RECOVERED_FREE_FLIGHT" if recovered else
              "AIRSPACE_EXIT" if not flags["inside_airspace"].all() else
              "NO_LOADED_CONTACT" if not seen_loaded else "NO_TRAILING_STABLE_FREE_FLIGHT_WINDOW")
    return {"recovery": "PASS" if recovered else "FAIL", "reason": reason,
            "native_first_contact": native_first_contact,
            "qualified_contact_and_recovery": ("NOT_EVALUATED" if native_first_contact == "NOT_EVALUATED" else
                                               "PASS" if recovered and native_first_contact == "QUALIFIED" else "FAIL"),
            "designated_loaded_contact_observed": bool(flags["designated_loaded_contact"].any()),
            "trailing_clear_stable_s": trailing, "longest_clear_stable_s": longest,
            "structural_survival": "UNKNOWN", "runtime_handover_to_navigation": "NOT_EVALUATED"}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    if args.output.exists():
        raise FileExistsError("Design manifests are write-once; use the saved file")
    write_result(args.output, build_manifest())


if __name__ == "__main__":
    main()
