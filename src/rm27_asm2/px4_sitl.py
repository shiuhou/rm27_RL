"""ASM2 detailed plant adapter for the separately pinned rm27_px4_sitl backend.

No alternate allocator: normalized PX4 HIL motor output goes directly to the
original four filtered force actuators. Simulator truth is exposed to numerical
sensor generation; this is not a qualified estimated-observation Actor interface.
"""
from dataclasses import dataclass
import time

from rm27_px4_sitl.runtime import Runtime

import mujoco
import numpy as np

from .contact_native import NativeContact
from .contact_task import ContactScorer
from .flight_suite import rotation_matrix


FLIP = np.diag([1., -1., -1.])


@dataclass(frozen=True)
class RateThrust:
    collective_force_N: float
    body_rates_flu_rad_s: tuple[float, float, float]


def action_from_ctbr(command):
    """The local physical order is [T_N,p_FLU,q_FLU,r_FLU]."""
    value = np.asarray(command, dtype=float)
    if value.shape != (4,) or not np.isfinite(value).all() or value[0] < 0:
        raise ValueError('Expected finite physical CTBR [T_N,p,q,r]')
    return RateThrust(float(value[0]), tuple(float(v) for v in value[1:]))


class ContactTerminal(RuntimeError):
    """Leave the HIL substep loop immediately after persisting the event tick."""


class NativePx4Plant:
    def __init__(self, native: NativeContact, *, contact_only=True, step_limit=300000):
        self.native = native
        self.model, self.data = native.model, native.data
        self.body = self.model.body('drone').id
        self.motors = np.arange(4)
        self.maximum = np.full(4, native.profile.max_rotor_thrust_N)
        self.contact_only = contact_only
        self.step_limit = int(step_limit)
        self.physics_steps = 0
        self.fixture_clock_steps = 0
        self.fixture_locked = False
        self.scorer = ContactScorer(native.spec)
        self.terminal = None
        self.contacts, self.samples = [], []
        self.before_physics = None
        if (self.model.nu, self.model.na) != (4,4):
            raise ValueError('Expected original four filtered motor actuators')

    def step_normalized(self, controls):
        u = np.asarray(controls, dtype=float)
        if u.shape != (4,) or not np.isfinite(u).all() or np.any((u < 0) | (u > 1)):
            raise ValueError('Invalid PX4 normalized motor output')
        if self.terminal is not None:
            raise ContactTerminal(self.terminal)
        if self.fixture_locked:
            # Explicit kinematic initialization fixture, NOT integrated flight.
            # This supports sensor/controller boot only. Neither pose nor motor
            # state is presented as a physically reached flight initial state.
            self.native.tick += 1
            self.data.time = self.native.tick * self.native.dt
            self.fixture_clock_steps += 1
            return
        if self.physics_steps >= self.step_limit:
            raise RuntimeError('Physics step budget exhausted')
        if self.before_physics is not None:
            self.before_physics(self)
        self.data.ctrl[:] = u * self.maximum
        rows = self.native.step_physics()
        self.physics_steps += 1
        state = self.native.state().copy()
        self.samples.append(np.r_[self.data.time,state,self.data.act.copy(),self.data.ctrl.copy()])
        if rows:
            self.contacts.append(dict(tick=self.native.tick,records=rows))
        result = self.scorer.observe(rows,self.native.pre_state,self.native.tick)
        if self.contact_only and result is not None:
            self.terminal = 'QUALIFIED_CONTACT' if result['qualified'] else 'REJECTED_FIRST_CONTACT'
            raise ContactTerminal(self.terminal)

    def state(self):
        s = self.native.state()
        w,x,y,z = s[3:7]
        rotation = rotation_matrix(s[3:7])
        specific_force = rotation.T @ (self.data.qacc[:3]-self.model.opt.gravity)
        return dict(timestamp=float(self.data.time),
                    position=(FLIP@s[:3]).tolist(),
                    velocity=(FLIP@s[7:10]).tolist(),
                    quaternion=[float(w),float(x),float(-y),float(-z)],
                    imu=dict(gyro=(FLIP@s[10:13]).tolist(),
                             accel_body=(FLIP@specific_force).tolist()))

    def truth(self):
        s = self.native.state()
        return dict(position_nwu=s[:3].tolist(),velocity_nwu=s[7:10].tolist(),
                    quaternion_flu_to_nwu=s[3:7].tolist(),body_rates_flu=s[10:13].tolist(),
                    actual_thrust_n=self.data.act.copy().tolist(),
                    fixture_locked=self.fixture_locked,physics_steps=self.physics_steps)



class ContactRuntime(Runtime):
    """Capture even the partial HIL interval interrupted by contact termination."""
    def _apply_actuators(self, controls, message=None):
        if self.actuator_recorder is None:
            return self.advance(controls)
        record=dict(application_index=self.actuator_application_count,
            source_kind='STARTUP_ZERO' if message is None else 'HIL_ACTUATOR_CONTROLS',
            source_time_usec=None if message is None else int(message.time_usec),
            source_system=None if message is None else message.get_srcSystem(),
            source_component=None if message is None else message.get_srcComponent(),
            source_message_sequence=None if message is None else message.get_seq(),
            source_mode=None if message is None else int(message.mode),
            source_flags=None if message is None else int(message.flags),
            controls_normalized=[float(value) for value in controls],
            apply_start_sim_s=float(self.plant.data.time),
            host_apply_start_monotonic_s=time.monotonic(),complete_interval=False)
        try:
            self.advance(controls)
            record['complete_interval']=True
        finally:
            record.update(apply_end_sim_s=float(self.plant.data.time),
                          host_apply_end_monotonic_s=time.monotonic(),
                          terminal=self.plant.terminal)
            self.actuator_application_count+=1
            self.actuator_recorder(record)


