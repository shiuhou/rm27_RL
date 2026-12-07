"""Small Recovery-owned native interfaces.

This module keeps the local recovery scorer independent from the historical
entry-shooting and full-task adapters.
"""
from __future__ import annotations

import copy
import numpy as np


def state_metrics(states, spec):
    x = np.asarray(states, dtype=float)
    if x.ndim != 2 or x.shape[1] != 13 or not np.isfinite(x).all():
        raise ValueError("Expected complete finite state13 trajectory")
    if not np.allclose(np.linalg.norm(x[:, 3:7], axis=1), 1, atol=1e-8, rtol=0):
        raise ValueError("Invalid quaternion history")
    region = spec.field_geometry["selection"]
    local = (x[:, :3] - spec.target_center) @ spec.target_rotation
    return dict(
        tilt_deg=np.degrees(np.arccos(np.clip(1 - 2 * np.sum(x[:, 4:6] ** 2, axis=1), -1, 1))),
        body_rate_norm_rad_s=np.linalg.norm(x[:, 10:13], axis=1),
        speed_norm_m_s=np.linalg.norm(x[:, 7:10], axis=1),
        inside_airspace=np.all(
            (local >= region["safety_lower_target_frame_m"])
            & (local <= region["safety_upper_target_frame_m"]), axis=1),
    )


def native_observation45(state, goal):
    state, goal = np.asarray(state), np.asarray(goal)
    if state.shape != (13,) or goal.shape != (3,) or not np.isfinite(state).all() or not np.isfinite(goal).all():
        raise ValueError("Complete finite state13 and goal required")
    if not np.isclose(np.linalg.norm(state[3:7]), 1., atol=1e-8, rtol=0):
        raise ValueError("Complete registered COM state with unit wxyz required")
    from .flight_suite import rotation_matrix
    return np.r_[np.tile(goal - state[:3], 10), state[7:10],
                 rotation_matrix(state[3:7]).T.ravel(), state[10:13]].astype(np.float32)


def _before(data):
    import mujoco
    rotation = np.empty(9)
    mujoco.mju_quat2Mat(rotation, data.qpos[3:7])
    return (data.qpos[:3].copy(), data.qvel[:3].copy(),
            rotation.reshape(3, 3) @ data.qvel[3:6])


class NativeBranch:
    """Recovery-owned lazy adapter around the frozen ASM2 native plant."""
    def __init__(self):
        import mujoco
        from .contact_native import NativeContact
        from .contact_task import load_contact_spec
        from .flight import load_profile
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
        vector = np.asarray(snapshot["integration"], dtype=float)
        if vector.shape != self.integration().shape or not np.isfinite(vector).all():
            raise ValueError("Incomplete native integration state")
        if snapshot["control_phase"] != "BOUNDARY_BEFORE_NEXT_CTBR_APPLY" or snapshot["remaining_horizon_s"] <= 0:
            raise ValueError("Invalid branch phase/horizon")
        mj.mj_setState(p.model, p.data, vector, self.mask)
        mj.mj_forward(p.model, p.data)
        mj.mj_setState(p.model, p.data, vector, self.mask)
        p.tick = int(snapshot["tick"]); p.pre_state = p.state().copy()
        np.testing.assert_array_equal(self.integration(), vector)
        np.testing.assert_array_equal(p.state(), snapshot["state13"])
        np.testing.assert_array_equal(p.data.act, snapshot["actual_motors"])
        np.testing.assert_array_equal(p.data.ctrl, snapshot["held_targets"])
        if not np.isclose(p.data.time, p.tick * p.dt, atol=1e-12, rtol=0):
            raise ValueError("Restored epoch/tick mismatch")
        return self.integration()

    def clearance(self):
        p = self.plant
        aircraft = [p.model.geom(n).id for n in p.spec.entries]
        field = [i for i in range(p.model.ngeom) if p.model.geom(i).name not in p.spec.entries
                 and (p.model.geom_contype[i] or p.model.geom_conaffinity[i])]
        best, pair = float("inf"), None
        for a in aircraft:
            for b in field:
                gap = self.mj.mj_geomDistance(p.model, p.data, a, b, max(best, 1.), None)
                if gap < best:
                    best, pair = float(gap), (a, b)
        if pair is None or not np.isfinite(best):
            raise ValueError("Finite-body clearance unavailable")
        return dict(gap_m=best, pair=[p.model.geom(i).name for i in pair], queries=len(aircraft) * len(field))
