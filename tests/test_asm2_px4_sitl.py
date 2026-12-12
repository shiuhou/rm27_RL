"""Interface signs and event-tick termination; no full-flight claim."""
import unittest
from importlib.util import find_spec
from types import SimpleNamespace
from unittest.mock import Mock
import numpy as np
BACKEND_AVAILABLE = find_spec('rm27_px4_sitl') is not None
if BACKEND_AVAILABLE:
    from rm27_asm2.px4_sitl import NativePx4Plant, ContactRuntime, ContactTerminal, action_from_ctbr


@unittest.skipUnless(BACKEND_AVAILABLE, 'Optional pinned rm27_px4_sitl backend is not on PYTHONPATH')
class Px4InterfaceTest(unittest.TestCase):
    def test_frame_and_force_conversion_uses_recorded_backend(self):
        from rm27_px4_sitl.control import ForceMapping,PX4Adapter
        adapter=PX4Adapter(ForceMapping(4.4145),target_system=95)
        packet=adapter.packet(action_from_ctbr([1.39302,.1,.2,-.3]),1.25)
        self.assertEqual(packet['type_mask'],128)
        self.assertEqual(packet['target_system'],95)
        np.testing.assert_allclose([packet['body_roll_rate'],packet['body_pitch_rate'],packet['body_yaw_rate']],[.1,-.2,.3])
        self.assertAlmostEqual(packet['thrust'],1.39302/4.4145)
        with self.assertRaises(ValueError):adapter.packet(action_from_ctbr([5,0,0,0]),0)

    def test_terminal_contact_cannot_finish_extra_hil_substeps(self):
        # Run the real adapter loop against a plant whose first step supplies a
        # terminal scorer event: even a 40-substep HIL interval must stop at one.
        p=NativePx4Plant.__new__(NativePx4Plant)
        p.terminal=None;p.fixture_locked=False;p.physics_steps=0;p.step_limit=40;p.before_physics=None
        p.maximum=np.full(4,1.103625);p.contact_only=True;p.samples=[];p.contacts=[]
        p.data=SimpleNamespace(time=.0001,ctrl=np.zeros(4),act=np.zeros(4))
        p.native=SimpleNamespace(tick=1,pre_state=np.zeros(13),state=lambda:np.zeros(13),step_physics=Mock(return_value=[]))
        p.scorer=SimpleNamespace(observe=lambda *args:{'qualified':True})
        with self.assertRaisesRegex(ContactTerminal,'QUALIFIED_CONTACT'):
            for _ in range(40):p.step_normalized([.1,.2,.3,.4])
        self.assertEqual(p.native.step_physics.call_count,1)
        self.assertEqual(len(p.samples),1)
        np.testing.assert_allclose(p.data.ctrl,1.103625*np.array([.1,.2,.3,.4]))
        with self.assertRaises(ContactTerminal):p.step_normalized([0,0,0,0])
        self.assertEqual(p.native.step_physics.call_count,1)

    def test_actual_runtime_persists_partial_contact_interval(self):
        runtime=ContactRuntime.__new__(ContactRuntime)
        records=[];runtime.actuator_recorder=records.append;runtime.actuator_application_count=0
        runtime.plant=SimpleNamespace(data=SimpleNamespace(time=1.),terminal=None)
        def advance(controls):
            runtime.plant.data.time=1.0001
            runtime.plant.terminal='QUALIFIED_CONTACT'
            raise ContactTerminal('QUALIFIED_CONTACT')
        runtime.advance=advance
        with self.assertRaises(ContactTerminal):runtime._apply_actuators([.1]*4)
        self.assertEqual(len(records),1)
        self.assertFalse(records[0]['complete_interval'])
        self.assertEqual(records[0]['terminal'],'QUALIFIED_CONTACT')
        self.assertEqual(records[0]['apply_end_sim_s'],1.0001)

    def test_sensor_frame_and_specific_force(self):
        p=NativePx4Plant.__new__(NativePx4Plant)
        p.data=SimpleNamespace(time=2.,qacc=np.zeros(6))
        p.model=SimpleNamespace(opt=SimpleNamespace(gravity=np.array([0,0,-9.81])))
        p.native=SimpleNamespace(state=lambda:np.array([1,2,3,1,0,0,0,4,5,6,.1,.2,.3]))
        s=p.state()
        np.testing.assert_array_equal(s['position'],[1,-2,-3])
        np.testing.assert_array_equal(s['velocity'],[4,-5,-6])
        np.testing.assert_allclose(s['imu']['gyro'],[.1,-.2,-.3])
        np.testing.assert_allclose(s['imu']['accel_body'],[0,0,-9.81])


if __name__=='__main__':unittest.main()
