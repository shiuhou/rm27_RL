import copy
import unittest
import numpy as np
from rm27_asm2.branch_boundary import filter_endpoint, inspect_interval, join_shadow


class BoundaryTests(unittest.TestCase):
    def test_filter_convergence_and_bad_inputs(self):
        result = filter_endpoint(np.zeros(4),np.ones(4),.04,.04)
        np.testing.assert_allclose(result,1-np.exp(-1),rtol=0,atol=1e-15)
        for duration,tau in [(0,.04),(.005,0),(.005,float('nan'))]:
            with self.assertRaises(ValueError): filter_endpoint(np.zeros(4),np.ones(4),duration,tau)

    def fixture(self):
        first = np.zeros(63); first[0]=.82; first[16:20]=.3; first[28:32]=.31
        nxt=first.copy(); nxt[0]+=.005; nxt[16:20]=filter_endpoint(first[16:20],np.full(4,.4),.005,.04); nxt[28:32]=.4
        branch=dict(integration=dict(values=first.tolist(),layout=dict(act=[16,20],ctrl=[27,32])),
                    actuator_timing=dict(filter='filterexact',actearly=False,control_dt_s=.005,
                    time_constant_s=.04,actual_activation_N=[.3]*4,
                    predecessor_held_targets_N=[.31]*4,same_boundary_next_targets_N=[.4]*4))
        return branch,nxt

    def test_synthetic_interval_detects_wrong_command_timing(self):
        branch,nxt=self.fixture(); r=inspect_interval(branch,nxt)
        self.assertLess(r['max_correct_error_N'],1e-12)
        self.assertGreater(r['max_wrong_held_error_N'],.001)

    def test_reject_wrong_boundary_or_command(self):
        branch,nxt=self.fixture()
        for column,offset in [(0,.005),(28,.001)]:
            bad=nxt.copy(); bad[column]+=offset
            with self.assertRaises(ValueError): inspect_interval(branch,bad)

    def test_join_refuses_identity_or_gt_promotion(self):
        branch=dict(scenario_id='SYNTHETIC_TEST',snapshot_sha256='s',source_family_id='f',truth_native=dict(native_time_s=.82))
        shadow=dict(snapshot_id='SYNTHETIC_TEST',snapshot_sha256='s',source_family='f',state_time_s=.82,
                    observation_origin='ESTIMATED, not diagnostic truth',shadow_allocated_motor_targets_N=[.3]*4)
        original=copy.deepcopy(shadow); join_shadow(branch,shadow); self.assertEqual(shadow,original)
        for key,value in [('snapshot_sha256','other'),('source_family','other'),('state_time_s',.825),('observation_origin','GROUND_TRUTH')]:
            bad=dict(shadow,**{key:value})
            with self.assertRaises(ValueError): join_shadow(branch,bad)


if __name__=='__main__': unittest.main()
