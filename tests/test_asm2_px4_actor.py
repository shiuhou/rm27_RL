"""Actual packet adapter with missing, stale and matching FC publications."""
import unittest
from importlib.util import find_spec
from types import SimpleNamespace
from unittest.mock import Mock
import numpy as np

AVAILABLE=find_spec('rm27_px4_sitl') is not None
if AVAILABLE:
    from rm27_asm2.px4_actor import AcceptedCTBR,parse_rate_publication
    from rm27_px4_sitl.control import PX4Adapter,ForceMapping


@unittest.skipUnless(AVAILABLE,'Pinned optional PX4 backend required')
class AcceptanceTest(unittest.TestCase):
    def boundary(self):
        runtime=SimpleNamespace(mav=SimpleNamespace(set_attitude_target_send=Mock()))
        return AcceptedCTBR(runtime,PX4Adapter(ForceMapping(4.4145),target_system=95),max_attempts=1)

    def output(self,stamp=1000000):
        return f'timestamp: {stamp} (0.000000 seconds ago)\nroll: 0.10000\npitch: -0.20000\nyaw: 0.30000\nthrust_body: [0.00000, 0.00000, -0.31556]\n'

    def test_confirmed_predecessor_uses_float32_wire_not_rounded_listener(self):
        b=self.boundary();b.listener=lambda:self.output()
        actual=b.submit([1.39302,.1,.2,-.3],1.001)
        expected=[float(np.float32(1.39302/4.4145))*4.4145,*np.asarray([.1,.2,-.3],dtype=np.float32).astype(float)]
        np.testing.assert_array_equal(actual,expected)
        self.assertTrue(b.records[-1]['accepted'])
        self.assertEqual(b.last_publication_us,1000000)

    def test_stale_publication_does_not_commit_next_command(self):
        b=self.boundary();b.listener=lambda:self.output()
        before=b.submit([1.39302,.1,.2,-.3],1.001)
        with self.assertRaises(RuntimeError):b.submit([1.39302,.1,.2,-.3],1.006)
        np.testing.assert_array_equal(b.previous,before)
        self.assertEqual(b.previous_submit_s,1.001)
        self.assertFalse(b.records[-1]['accepted'])

    def test_wrong_collective_cannot_pass_on_correct_rates(self):
        b=self.boundary();b.listener=lambda:self.output()
        with self.assertRaises(RuntimeError):b.submit([1.8,.1,.2,-.3],1.001)
        self.assertIsNone(b.previous)

    def test_absent_or_nonfinite_publication_rejected(self):
        for raw in ('never published',self.output().replace('0.10000','nan')):
            with self.assertRaises(ValueError):parse_rate_publication(raw)


if __name__=='__main__':unittest.main()
