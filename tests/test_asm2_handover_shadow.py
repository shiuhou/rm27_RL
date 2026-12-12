"""CPU-only tests; synthetic tensors do not count as recorded policy inference."""
import json
from hashlib import sha256
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

import numpy as np

from rm27_asm2.handover_shadow import decode_action, projection_rows, read_pinned_json


class ShadowTests(unittest.TestCase):
    def test_decode_native_order_scaling_and_dtype(self):
        a = np.array([.25, -.5, 1, -.25], np.float32)
        actual = decode_action(a, 1.39302)
        expected = np.r_[1.39302*(1.+.5*a[3]), 2.*a[:3]]
        np.testing.assert_array_equal(actual, expected)
        np.testing.assert_array_equal(actual[1:], [.5, -1, 2])

    def test_bad_action_rejected(self):
        for a in [np.zeros(3, np.float32), np.full(4, np.nan, np.float32),
                  np.full(4, 1.01, np.float32), np.zeros(4, np.float64)]:
            with self.assertRaises(ValueError):
                decode_action(a, 1.39302)

    def test_identity_pin_rejects_changed_content(self):
        with TemporaryDirectory() as d:
            p = Path(d)/'receipt.json'; p.write_text('{}')
            pin = sha256(p.read_bytes()).hexdigest()
            self.assertEqual(read_pinned_json(p, pin), {})
            p.write_text('{"status":"PASS"}')
            with self.assertRaises(ValueError):
                read_pinned_json(p, pin)

    def test_scope_identity_and_nonfinite_rejected(self):
        fixture = dict(status='PASS',
            scope='RECORDED_SIMULATION_STATIC_REFERENCE_OFFLINE_PROJECTION_ONLY',
            rows=[dict(snapshot_id='SYNTHETIC_TEST', status='PASS',
                       inputs=dict(trusted=False), observation_45=[0.]*45)])
        self.assertEqual(len(projection_rows(fixture, ['SYNTHETIC_TEST'])), 1)
        for key, value in [('scope', 'GROUND_TRUTH'), ('status', 'BLOCKED')]:
            changed = dict(fixture, **{key: value})
            with self.assertRaises(ValueError): projection_rows(changed, ['SYNTHETIC_TEST'])
        with self.assertRaises(ValueError): projection_rows(fixture, ['wrong'])
        fixture['rows'][0]['observation_45'][0] = float('nan')
        with self.assertRaises(ValueError): projection_rows(fixture, ['SYNTHETIC_TEST'])


if __name__ == '__main__':
    unittest.main()
