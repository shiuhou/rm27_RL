"""Balanced current-state approach potential; no dynamics or policy execution.

Every condition is bounded before aggregation, so a distant position residual
cannot numerically suppress the attitude and contact-point velocity conditions.
Broad scales are calibrated on the existing 63 reset states, not future states
or successful evaluation outcomes. This remains a learning proxy, not contact
qualification, collision checking, or a reachability certificate.
"""
from __future__ import annotations

import json

import numpy as np

from .asset import ROOT
from .flight_suite import rotation_matrix
from .full_task_approach import patch_points


PROFILE = "balanced_potential_v2"
SCALES_CONFIG = ROOT / "configs/rm27_asm2_approach_scales_v2.json"
CONDITIONS = ("position", "alignment", "normal_speed", "tangent_speed", "body_rate")
GATE_KEYS = ("normal_speed_min_m_s", "normal_speed_max_m_s", "tangent_speed_max_m_s",
             "body_rate_max_rad_s", "alignment_max_deg")


def get_parameters():
    """Load lazily: preparation can import calibration before writing its freeze."""
    document = json.loads(SCALES_CONFIG.read_text())
    if document.get("schema") != "rm27.approach_scales_v2/1":
        raise ValueError("Unknown approach v2 scale document")
    parameters = document.get("parameters")
    if not isinstance(parameters, dict) or parameters.get("profile") != PROFILE:
        raise ValueError("Missing frozen approach v2 parameters")
    return parameters


def _geometry(states, spec):
    x = np.asarray(states, dtype=float)
    if (x.ndim != 2 or not len(x) or x.shape[1] != 13 or not np.isfinite(x).all()
            or not np.allclose(np.linalg.norm(x[:, 3:7], axis=1), 1., atol=1e-8, rtol=0)):
        raise ValueError("Finite state13 with unit body-to-world quaternion required")
    r = rotation_matrix(x[:, 3:7])
    offsets = np.einsum("nij,pj->npi", r, patch_points(spec))
    local = (x[:, None, :3] + offsets - spec.target_center) @ spec.target_rotation
    omega_world = np.einsum("nij,nj->ni", r, x[:, 10:13])
    velocity = x[:, None, 7:10] + np.cross(omega_world[:, None, :], offsets)
    normal = velocity @ spec.target_normal
    tangent = np.linalg.norm(velocity - normal[:, :, None]*spec.target_normal, axis=2)
    cosine = np.clip(r[:, :, 2] @ spec.target_normal, -1., 1.)
    result = dict(gap_m=local[:, :, 2],
        outside_m=np.maximum(np.abs(local[:, :, :2])-spec.region_halfsize_m, 0.),
        alignment_deg=np.degrees(np.arccos(cosine)), approach_speed_m_s=-normal,
        tangent_speed_m_s=tangent, body_rate_norm_rad_s=np.linalg.norm(x[:, 10:13], axis=1))
    if not all(np.isfinite(value).all() for value in result.values()):
        raise ValueError("Nonfinite derived approach geometry")
    return result


def _excess(geometry, gates):
    u = geometry["approach_speed_m_s"]
    return dict(normal_speed=np.maximum(gates["normal_speed_min_m_s"]-u, 0.)
                + np.maximum(u-gates["normal_speed_max_m_s"], 0.),
        tangent_speed=np.maximum(geometry["tangent_speed_m_s"]-gates["tangent_speed_max_m_s"], 0.),
        body_rate=np.maximum(geometry["body_rate_norm_rad_s"]-gates["body_rate_max_rad_s"], 0.))


def calibrate_parameters(states, spec):
    """One empirical scale calculation on exactly the registered 63 reset rows.

    For each reset, use the largest residual among its 15 representative points
    before the percentile; these points do not become independent source rows.
    The caller must verify reset provenance and pin the resulting document.
    ``amplitude=1`` is the unscaled diagnostic setting, to be calibrated once by
    the caller's preregistered advantage-scale rule before freezing execution.
    """
    geometry = _geometry(states, spec)
    if len(geometry["gap_m"]) != 63:
        raise ValueError("Calibration requires the existing 63 reset rows")
    gates = {key: float(spec.config["thresholds"][key]) for key in GATE_KEYS}
    narrow = np.r_[spec.region_halfsize_m, 2*np.max(spec.region_halfsize_m)]
    residual = np.concatenate((geometry["outside_m"], np.abs(geometry["gap_m"])[..., None]), axis=2)
    broad = np.maximum(narrow, np.percentile(residual.max(axis=1), 95, axis=0, method="linear"))
    excess = _excess(geometry, gates)

    def scales(values, lower):
        if values.ndim == 2:
            values = values.max(axis=1)
        return [lower, max(lower, float(np.percentile(values, 95, method="linear")))]

    return dict(profile=PROFILE, gamma=.995, amplitude=1.,
        quality_weights={key: .2 for key in CONDITIONS}, native_gates=gates,
        position_narrow_scale_m=narrow.tolist(), position_broad_scale_m=broad.tolist(),
        alignment_scales_deg=scales(geometry["alignment_deg"], gates["alignment_max_deg"]),
        normal_excess_scales_m_s=scales(excess["normal_speed"], gates["normal_speed_max_m_s"]),
        tangent_excess_scales_m_s=scales(excess["tangent_speed"], gates["tangent_speed_max_m_s"]),
        rate_excess_scales_rad_s=scales(excess["body_rate"], gates["body_rate_max_rad_s"]),
        calibration=dict(rows=63, percentile=95., percentile_method="linear",
            point_reduction="maximum_residual_per_state_before_percentile",
            data="REGISTERED_RESET_STATES_ONLY_NO_FUTURE_OR_EVALUATION_LABELS"))


def _validate(parameters, spec):
    if (not isinstance(parameters, dict) or parameters.get("profile") != PROFILE
            or parameters.get("gamma") != .995
            or parameters.get("quality_weights") != {key: .2 for key in CONDITIONS}):
        raise ValueError("Unknown or altered balanced approach definition")
    amplitude = parameters.get("amplitude")
    if (isinstance(amplitude, bool) or not isinstance(amplitude, (int, float))
            or not np.isfinite(amplitude) or not 0 <= amplitude <= 1):
        raise ValueError("Frozen approach amplitude must be finite in [0,1]")
    gates = {key: float(spec.config["thresholds"][key]) for key in GATE_KEYS}
    if parameters.get("native_gates") != gates:
        raise ValueError("Approach scale document uses different native gates")
    narrow = np.r_[spec.region_halfsize_m, 2*np.max(spec.region_halfsize_m)]
    for key, shape in (("position_narrow_scale_m", (3,)), ("position_broad_scale_m", (3,)),
                       ("alignment_scales_deg", (2,)), ("normal_excess_scales_m_s", (2,)),
                       ("tangent_excess_scales_m_s", (2,)), ("rate_excess_scales_rad_s", (2,))):
        value = np.asarray(parameters.get(key), dtype=float)
        if value.shape != shape or not np.isfinite(value).all() or np.any(value <= 0):
            raise ValueError("Invalid approach learning scale: " + key)
    if (not np.array_equal(parameters["position_narrow_scale_m"], narrow)
            or np.any(np.asarray(parameters["position_broad_scale_m"]) < narrow)):
        raise ValueError("Approach position scales disagree with registered region")
    for key, gate in (("alignment_scales_deg", "alignment_max_deg"),
                       ("normal_excess_scales_m_s", "normal_speed_max_m_s"),
                       ("tangent_excess_scales_m_s", "tangent_speed_max_m_s"),
                       ("rate_excess_scales_rad_s", "body_rate_max_rad_s")):
        a, b = parameters[key]
        if a != gates[gate] or b < a:
            raise ValueError("Approach narrow/broad scales disagree: " + key)
    return gates


def _quality(error, scale):
    # Taking the reciprocal before squaring keeps the bounded quality finite.
    with np.errstate(over="ignore"):
        return np.square(1./np.hypot(1., error/scale))


def approach_components(states, spec, parameters=None):
    """Expose same-point qualities for static diagnostics, never Actor features."""
    parameters = get_parameters() if parameters is None else parameters
    gates = _validate(parameters, spec)
    geometry = _geometry(states, spec)
    residual = np.concatenate((geometry["outside_m"], geometry["gap_m"][..., None]), axis=2)
    position = np.zeros(geometry["gap_m"].shape)
    for key in ("position_narrow_scale_m", "position_broad_scale_m"):
        with np.errstate(over="ignore"):
            norm = np.hypot.reduce(residual/parameters[key], axis=2)
        position += .5*_quality(norm, 1.)
    errors = _excess(geometry, gates)
    errors["alignment"] = geometry["alignment_deg"]
    qualities = dict(position=position)
    keys = dict(alignment="alignment_scales_deg", normal_speed="normal_excess_scales_m_s",
                tangent_speed="tangent_excess_scales_m_s", body_rate="rate_excess_scales_rad_s")
    for condition, key in keys.items():
        error = errors[condition]
        q = sum(.5*_quality(error, scale) for scale in parameters[key])
        qualities[condition] = np.broadcast_to(q[:, None], position.shape) if q.ndim == 1 else q
    joint = sum(parameters["quality_weights"][key]*qualities[key] for key in CONDITIONS)
    return dict(**geometry, qualities=qualities, joint_quality=joint)


def approach_metrics(states, spec, parameters=None):
    values = approach_components(states, spec, parameters)
    joint = values["joint_quality"]
    best = joint.argmax(axis=1)
    ix = np.arange(len(best))
    result = dict(approach_potential=joint[ix, best], approach_point_index=best,
        approach_gap_m=values["gap_m"][ix, best],
        approach_speed_m_s=values["approach_speed_m_s"][ix, best],
        approach_tangent_speed_m_s=values["tangent_speed_m_s"][ix, best],
        approach_alignment_deg=values["alignment_deg"],
        approach_outside_m=np.linalg.norm(values["outside_m"][ix, best], axis=1))
    result.update({"approach_quality_"+key: values["qualities"][key][ix, best] for key in CONDITIONS})
    return result
