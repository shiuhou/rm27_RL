"""Analytic, current-state contact preparation; no solver or policy dependency.

PerchRL motivates joint pose/point-velocity preparation. This finite-patch,
discounted-potential formulation is an RM27 adaptation, not a reproduction or
a learned success classifier. The unchanged native scorer decides success.
"""
from functools import lru_cache

import numpy as np

from .asset import obj_mesh
from .contact_task import PATCH_GROUPS
from .flight_suite import rotation_matrix


PROFILE = "joint_potential_v1"
PARAMETERS = dict(amplitude=1., gamma=.995, alignment_scale_deg=45.,
    distance_scale="maximum_full_registered_region_dimension_m",
    point_set="bottom_vertex_barycentre_of_each_of_15_CAD_patch_colliders",
    velocity_scales="frozen_native_speed_maxima",
    aggregation="maximum_joint_quality_over_same_point",
    event_gate="absorbing_after_first_signed_touch",
    terminal="zero_potential_on_true_terminal_only")


@lru_cache(maxsize=2)
def _points(source, entries, face_z):
    points = []
    for name, mesh in entries:
        vertices, _ = obj_mesh(source / mesh)
        bottom = vertices[np.isclose(vertices[:, 2], face_z, atol=1e-9, rtol=0)]
        if not len(bottom):
            raise ValueError("Missing CAD bottom-plane vertices: " + name)
        points.append(np.mean(np.unique(bottom, axis=0), axis=0))
    if len(points) != 15:
        raise ValueError("Expected the frozen 14 front and one rear patch colliders")
    result = np.asarray(points)
    result.setflags(write=False)
    return result


def patch_points(spec):
    entries = tuple(sorted((name, e["mesh"]) for name, e in spec.entries.items()
                           if e["group"] in PATCH_GROUPS))
    return _points(spec.source / "mujoco", entries, spec.patch_face_z_m)


def approach_metrics(states, spec):
    """Bounded geometry quality, using COM world velocity and FLU body rates.

    Each actual CAD patch supplies one representative point. This is a smooth
    learning proxy, NOT finite-body collision checking or a contact certificate.
    Any legal in-plane location has zero footprint error; center is not a gate.
    """
    x = np.asarray(states, dtype=float)
    if (x.ndim != 2 or x.shape[1] != 13 or not np.isfinite(x).all()
            or not np.allclose(np.linalg.norm(x[:, 3:7], axis=1), 1., atol=1e-8, rtol=0)):
        raise ValueError("Finite state13 with unit body-to-world quaternion required")
    r = rotation_matrix(x[:, 3:7])
    points = patch_points(spec)
    offsets = np.einsum("nij,pj->npi", r, points)
    local = (x[:, None, :3] + offsets - spec.target_center) @ spec.target_rotation
    omega_world = np.einsum("nij,nj->ni", r, x[:, 10:13])
    velocity = x[:, None, 7:10] + np.cross(omega_world[:, None, :], offsets)
    normal = velocity @ spec.target_normal
    tangent = np.linalg.norm(velocity - normal[:, :, None]*spec.target_normal, axis=2)
    limits = spec.config["thresholds"]
    length = float(2*np.max(spec.region_halfsize_m))
    gap = local[:, :, 2]
    outside = np.maximum(np.abs(local[:, :, :2])-spec.region_halfsize_m, 0.)
    position_error = (gap/length)**2 + np.sum((outside/spec.region_halfsize_m)**2, axis=2)
    near = 1./(1.+(gap/length)**2)
    cosine = np.clip(r[:, :, 2] @ spec.target_normal, -1., 1.)
    alignment_error = (1.-cosine)/(1.-np.cos(np.radians(PARAMETERS["alignment_scale_deg"])))
    approach = -normal
    normal_error = (np.maximum(limits["normal_speed_min_m_s"]-approach, 0.)
                    + np.maximum(approach-limits["normal_speed_max_m_s"], 0.)) / limits["normal_speed_max_m_s"]
    tangent_error = np.maximum(tangent/limits["tangent_speed_max_m_s"]-1., 0.)
    rate_error = np.maximum(np.linalg.norm(x[:, 10:13], axis=1)/limits["body_rate_max_rad_s"]-1., 0.)
    joint = alignment_error[:, None] + normal_error**2 + tangent_error**2 + rate_error[:, None]**2
    quality = 1./(1.+position_error+near*joint)
    best = quality.argmax(axis=1)
    ix = np.arange(len(x))
    return dict(approach_potential=quality[ix, best], approach_point_index=best,
        approach_gap_m=gap[ix, best], approach_speed_m_s=approach[ix, best],
        approach_tangent_speed_m_s=tangent[ix, best],
        approach_alignment_deg=np.degrees(np.arccos(cosine)),
        approach_outside_m=np.linalg.norm(outside[ix, best], axis=1))
