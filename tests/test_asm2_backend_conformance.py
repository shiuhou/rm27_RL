"""Focused CPU admission tests; no simulator import or stepping."""
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

import numpy as np

from rm27_asm2.backend_conformance import (
    inputs, precision_bound, validate_tape, startup_admitted,
    diagnostic_state_metrics, save_batch_records,
)
from rm27_asm2.contact_task import load_contact_spec
from rm27_asm2.entry_feasibility import state_metrics


class BackendConformanceTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.cases = inputs()

    def test_actual_tapes_same_complete_entry_and_distinct_commands(self):
        self.assertEqual([c['id'] for c in self.cases], ['high-normal', 'low-normal'])
        for c in self.cases:
            self.assertEqual(c['arrays']['ctbr_Tpqr'].shape, (600, 4))
            self.assertEqual(c['outcome']['contact']['reason'], 'QUALIFIED')
            self.assertEqual(c['outcome']['recovery']['recovery'], 'PASS')
        self.assertFalse(np.array_equal(self.cases[0]['arrays']['ctbr_Tpqr'], self.cases[1]['arrays']['ctbr_Tpqr']))

    def test_missing_memory_future_clock_and_control_limit_are_rejected(self):
        for key in ('states', 'motor_thrust_N', 'motor_targets_N', 'integration_states'):
            a = dict(self.cases[0]['arrays']); a.pop(key)
            with self.subTest(key=key), self.assertRaises(ValueError): validate_tape(a)
        for key, at, value in (('integration_states', (0, 18), 1.),
                               ('command_apply_time_s', (0,), .005),
                               ('ctbr_Tpqr', (0, 1), 2.1)):
            a = dict(self.cases[0]['arrays']); a[key] = a[key].copy(); a[key][at] = value
            with self.subTest(key=key), self.assertRaises(ValueError): validate_tape(a)

    def test_rounding_scale_uses_state_and_external_force_not_contact_reports(self):
        a = np.zeros((2, 13)); b = a.copy(); b[:, 7] = 1.
        force = np.zeros((2, 3))
        bound = precision_bound(a, b, force, .142, .0001)
        np.testing.assert_array_equal(bound, np.full(2, 128*float(np.finfo(np.float32).eps)*.142))
        self.assertTrue(np.isfinite(bound).all() and (bound > 0).all())

    def test_constructor_warmup_budget_and_unapproved_extra_step_rejected(self):
        self.assertTrue(startup_admitted(4))
        self.assertTrue(startup_admitted(2))
        self.assertFalse(startup_admitted(6))
        self.assertFalse(startup_admitted(-2))
        self.assertFalse(startup_admitted(4.0))

    def test_actual_float32_orientation_analysis_preserves_raw_state(self):
        path = Path(__file__).resolve().parents[1] / '.agents/runs/n1-r9-normal-entry/backend-conformance-v2/high-normal/trajectory.npz'
        with np.load(path, allow_pickle=False) as data:
            states = data['states']
        original = states.copy(); spec = load_contact_spec()
        with self.assertRaisesRegex(ValueError, 'quaternion'):
            state_metrics(states, spec)
        metrics, encoding = diagnostic_state_metrics(states, spec)
        self.assertEqual(encoding['strict_native_encoding'], 'FAIL_SOURCE_NATIVE_QUATERNION_PRECISION_GATE')
        self.assertEqual(encoding['mode'], 'NORMALIZED_COPY_DIAGNOSTIC_ONLY_RAW_PRESERVED')
        self.assertTrue(np.isfinite(metrics['tilt_deg']).all())
        np.testing.assert_array_equal(states, original)

    def test_both_worlds_saved_before_first_world_metric_failure(self):
        states = np.zeros((2, 2, 13), dtype=np.float32)
        states[:, :, 3] = np.float32(1.0000001192092896)
        arrays = {'states': states, 'time_s': np.array([0., .0001])}
        with tempfile.TemporaryDirectory() as d:
            save_batch_records(d, arrays, [[], []], ['high-normal', 'low-normal'])
            with self.assertRaises(ValueError):
                state_metrics(states[:, 0], load_contact_spec())
            for case_id in ('high-normal', 'low-normal'):
                with np.load(Path(d)/case_id/'trajectory.npz', allow_pickle=False) as data:
                    np.testing.assert_array_equal(data['states'], states[:, 0])
                self.assertTrue((Path(d)/case_id/'contacts.json').exists())

    def test_import_and_admission_do_not_import_simulators(self):
        code = '''
import importlib.abc,sys
class Deny(importlib.abc.MetaPathFinder):
 def find_spec(self, fullname, path=None, target=None):
  if fullname.split('.')[0] in ('mujoco','omni','isaaclab','isaacsim','pxr'):
   raise AssertionError(fullname)
sys.meta_path.insert(0,Deny())
from rm27_asm2.backend_conformance import inputs
assert len(inputs()) == 2
'''
        result = subprocess.run([sys.executable, '-c', code], capture_output=True, text=True)
        self.assertEqual(result.returncode, 0, result.stdout+result.stderr)


if __name__ == '__main__':
    unittest.main()
