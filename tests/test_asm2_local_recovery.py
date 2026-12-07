import copy
import unittest
from types import SimpleNamespace
import numpy as np
from rm27_asm2.local_recovery import assess_local


class LocalRecoveryTests(unittest.TestCase):
    def setUp(self):
        self.spec=SimpleNamespace(target_center=np.zeros(3),target_rotation=np.eye(3),
            field_geometry={'selection':{'safety_lower_target_frame_m':[-1,-1,-1],
                                         'safety_upper_target_frame_m':[1,1,1]}})
        self.thresholds=dict(clear_stable_duration_s=.5,tilt_max_deg=25.,body_rate_norm_max_rad_s=1.,speed_norm_max_m_s=1.)
        self.arrays=dict(time_s=np.arange(30001)*.0001,states=np.zeros((30001,13)))
        self.arrays['states'][:,3]=1.
        for key in ('signed_contact','loaded_contact','designated_loaded_contact','body_loaded_contact'):
            self.arrays[key]=np.zeros(30001,dtype=bool)
        self.receipt=dict(hard_failure=None,completed=True)

    def assess(self):return assess_local(self.arrays,self.receipt,self.thresholds,self.spec)

    def test_synthetic_clear_start_needs_no_fictional_contact(self):
        result=self.assess()
        self.assertEqual(result['status'],'PASS')
        self.assertEqual(result['contact_success'],'NOT_EVALUATED_SYNTHETIC_START')
        self.assertEqual(result['loaded_samples'],0)

    def test_last_window_relapse_fails_despite_earlier_stability(self):
        self.arrays['states'][-1,10]=1.01
        self.assertEqual(self.assess()['status'],'FAIL')

    def test_positive_separation_loading_breaks_window(self):
        self.arrays['loaded_contact'][-100]=True
        self.assertEqual(self.assess()['status'],'FAIL')
        self.arrays['loaded_contact'][-100]=False
        self.arrays['signed_contact'][-100]=True
        self.assertEqual(self.assess()['status'],'FAIL')

    def test_early_recontact_can_recover_without_erasing_evidence(self):
        self.arrays['loaded_contact'][1000]=True
        result=self.assess()
        self.assertEqual(result['status'],'PASS');self.assertEqual(result['loaded_samples'],1)

    def test_missing_sample_and_incomplete_receipt_cannot_pass(self):
        self.arrays['time_s'][42]+=.00005
        self.assertEqual(self.assess()['status'],'FAIL')
        self.arrays['time_s'][42]-=.00005
        self.receipt['completed']=False
        self.assertEqual(self.assess()['status'],'FAIL')

    def test_airspace_exit_and_failure_cannot_be_hidden_by_stable_tail(self):
        self.arrays['states'][100,0]=2.
        self.assertEqual(self.assess()['status'],'FAIL')
        self.arrays['states'][100,0]=0.
        self.receipt['hard_failure']='ALLOCATION_SATURATION'
        self.assertEqual(self.assess()['status'],'FAIL')


if __name__=='__main__':unittest.main()
