"""Simulator mode ownership, radio mapping and real native-plant integration."""
import json
import contextlib
import mujoco
import unittest
from types import SimpleNamespace
from unittest.mock import Mock

import numpy as np
import torch

from rm27_asm2.asset import ROOT
from rm27_asm2.recovery_radio import Radio, mapped_input, normalize
from rm27_asm2.recovery_teleop import ModeSwitch, RecoverySimulation, draw_scene


class RadioModeTests(unittest.TestCase):
    def test_start_high_and_manual_override_require_off_on(self):
        switch = ModeSwitch()
        switch.update(True)
        self.assertEqual(switch.mode, 'MANUAL')
        switch.update(False)
        switch.update(True)
        self.assertEqual(switch.mode, 'RECOVERY')
        switch.update(True, manual_exit=True)
        switch.update(True)
        self.assertEqual(switch.mode, 'MANUAL')
        switch.update(False)
        switch.update(True)
        self.assertEqual(switch.mode, 'RECOVERY')
        switch.update(False)
        self.assertEqual(switch.mode, 'MANUAL')

    def test_disconnected_radio_rejects_cached_inputs(self):
        radio = Radio.__new__(Radio)
        radio.connected = True
        radio.joy = Mock()
        radio.joy.get_instance_id.return_value = 7
        radio.pg = SimpleNamespace(QUIT=1, KEYDOWN=2, JOYDEVICEREMOVED=3,
                                   event=SimpleNamespace(get=lambda: [SimpleNamespace(type=3, instance_id=7)]))
        with self.assertRaises(RuntimeError):
            radio.read()
        radio.joy.get_axis.assert_not_called()

    def test_calibration_and_switch_mapping(self):
        calibration = dict(index=0, low=-.9, center=.1, high=.8, sign=-1, deadzone=.08)
        self.assertEqual(normalize(.1, calibration), 0.)
        self.assertAlmostEqual(normalize(-.9, calibration), 1.)
        self.assertAlmostEqual(normalize(.8, calibration), -1.)
        axes = {name: dict(calibration, index=i) for i, name in enumerate(('right', 'forward', 'up', 'yaw_right'))}
        profile = dict(axis_count=5, axes=axes, recovery_switch=dict(kind='axis', index=4, off=-1., on=1.))
        sticks, requested = mapped_input(profile, [.1]*4+[1.], [])
        self.assertEqual(sticks, [0.]*4)
        self.assertTrue(requested)
        self.assertFalse(mapped_input(profile, [.1]*4+[0.], [])[1])
        profile['recovery_switch'] = dict(kind='button', index=0, off=0, on=1)
        self.assertTrue(mapped_input(profile, [.1]*5, [1])[1])
        with self.assertRaises(ValueError):
            mapped_input(profile, [float('nan')]*5, [1])
        with self.assertRaises(ValueError):
            mapped_input(profile, [.1]*4, [1])


class NativeModeTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        torch.set_num_threads(1)
        cls.sim = RecoverySimulation(json.loads((ROOT/'configs/recovery_teleop.json').read_text()))

    def setUp(self):
        self.sim.reset()

    def test_handover_preserves_motor_history_and_previous_command(self):
        sim = self.sim
        sim.step((.2, .1, .3, .1), False)
        before = np.r_[sim.data.qpos, sim.data.qvel, sim.data.act, sim.data.ctrl, sim.previous, sim.applied_at].copy()
        sim.hidden.fill_(2.)
        sim.select_mode(True)
        after = np.r_[sim.data.qpos, sim.data.qvel, sim.data.act, sim.data.ctrl, sim.previous, sim.applied_at]
        np.testing.assert_array_equal(before, after)
        self.assertEqual(float(sim.hidden.abs().sum()), 0.)
        np.testing.assert_array_equal(sim.target, sim.data.qpos[:3])
        sim.select_mode(False)
        np.testing.assert_array_equal(sim.data.act, before[13:17])

    def test_future_command_rejected_in_actual_policy_path(self):
        sim = self.sim
        sim.step(requested=False)
        sim.applied_at = sim.data.time + .01
        with self.assertRaises(ValueError):
            sim.step(requested=True)

    def test_manual_stick_axes_and_neutral_hover(self):
        sim = self.sim
        for _ in range(100):
            self.assertTrue(sim.step())
        np.testing.assert_allclose(sim.data.qpos[:3], [0, 0, 2], atol=1e-8)
        old = sim.target.copy()
        sim.step((1, 1, 1, 1))
        self.assertGreater(sim.target[0], old[0])
        self.assertLess(sim.target[1], old[1])
        self.assertGreater(sim.target[2], old[2])
        self.assertLess(sim.yaw, 0.)

    def test_disturbed_recovery_then_manual_exit_and_reentry(self):
        sim = self.sim
        sim.step()
        sim.disturb()
        self.assertTrue(sim.step(requested=True))
        for _ in range(450):
            self.assertTrue(sim.step(requested=True))
        self.assertGreater(sim.clearance(), 0.)
        self.assertTrue(sim.step(requested=True, manual_exit=True))
        self.assertEqual(sim.switch.mode, 'MANUAL')
        sim.step(requested=True)
        self.assertEqual(sim.switch.mode, 'MANUAL')
        sim.step(requested=False)
        sim.step(requested=True)
        self.assertEqual(sim.switch.mode, 'RECOVERY')
        self.assertEqual(sim.model.ngeom, 0)

    def test_visual_scene_does_not_change_native_plant(self):
        sim = self.sim
        scene = mujoco.MjvScene(sim.model, maxgeom=32)
        viewer = SimpleNamespace(user_scn=scene, cam=mujoco.MjvCamera(),
                                 lock=contextlib.nullcontext, sync=lambda: None)
        before = np.r_[sim.data.qpos, sim.data.qvel, sim.data.act].copy()
        draw_scene(sim, viewer)
        self.assertEqual(scene.ngeom, 7)
        self.assertEqual(sim.model.ngeom, 0)
        np.testing.assert_array_equal(before, np.r_[sim.data.qpos, sim.data.qvel, sim.data.act])

    def test_manual_exit_does_not_call_actor(self):
        sim = self.sim
        sim.step()
        sim.step(requested=True)
        original = sim.actor
        try:
            sim.actor = Mock(side_effect=AssertionError('Recovery must not own manual tick'))
            self.assertTrue(sim.step(requested=True, manual_exit=True))
            sim.actor.assert_not_called()
        finally:
            sim.actor = original

    def test_ground_touch_latches_and_invalid_sticks_rejected(self):
        sim = self.sim
        sim.data.qpos[2] = 0
        before = sim.data.time
        self.assertFalse(sim.step())
        self.assertEqual(sim.fault, 'GROUND_TOUCH')
        self.assertEqual(sim.data.time, before)
        sim.reset()
        with self.assertRaises(ValueError):
            sim.step([0, 0, 0, float('nan')])
        with self.assertRaises(ValueError):
            sim.step([0, 0, 0, 2])


if __name__ == '__main__':
    unittest.main()
