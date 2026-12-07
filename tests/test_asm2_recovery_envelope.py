import unittest
from types import SimpleNamespace
import numpy as np
from rm27_asm2.recovery_envelope import transplanted_state,validate_boundary,check_geometry


class RecoveryEnvelopeTests(unittest.TestCase):
    def setUp(self):
        self.anchor={'snapshot':{'state13':[0,0,.02,1,0,0,0,0,0,0,0,0,0],
            'actual_motors':[.17]*4,'held_targets':[.17]*4,'predecessor_ctbr':[.68,0,0,0]}}
        self.source={'state13':[.5,.2,.03,1,0,0,0,.01,.02,.03,.1,.2,.3],
            'actual_motor_thrust_N':[.39,.38,.40,.38], 'held_motor_targets_N':[.35,.34,.36,.34],
            'previous_accepted_ctbr':[1.39,.01,.02,.03]}
        self.profile=SimpleNamespace(max_rotor_thrust_N=1.1,hover_thrust_N=1.36)

    def test_velocity_transplant_preserves_actuators_and_all_other_state(self):
        state,motors,held,previous=transplanted_state(self.anchor,self.source,'velocity')
        np.testing.assert_array_equal(state[7:10],self.source['state13'][7:10])
        np.testing.assert_array_equal(np.r_[state[:7],state[10:]],np.r_[self.anchor['snapshot']['state13'][:7],self.anchor['snapshot']['state13'][10:]])
        np.testing.assert_array_equal(motors,self.anchor['snapshot']['actual_motors'])
        np.testing.assert_array_equal(previous,self.anchor['snapshot']['predecessor_ctbr'])

    def test_actuator_transfer_preserves_lag_and_held_not_reallocation(self):
        state,motors,held,previous=transplanted_state(self.anchor,self.source,'actuator')
        np.testing.assert_array_equal(state,self.anchor['snapshot']['state13'])
        np.testing.assert_array_equal(motors,self.source['actual_motor_thrust_N'])
        np.testing.assert_array_equal(held,self.source['held_motor_targets_N'])
        np.testing.assert_array_equal(previous,self.source['previous_accepted_ctbr'])
        self.assertGreater(np.linalg.norm(motors-held),0)

    def test_coupled_is_one_complete_source_except_synthetic_position(self):
        state,*rest=transplanted_state(self.anchor,self.source,'coupled')
        np.testing.assert_array_equal(state[:3],self.anchor['snapshot']['state13'][:3])
        np.testing.assert_array_equal(state[3:],self.source['state13'][3:])
        validate_boundary(state,*rest,self.profile)

    def test_invalid_physics_and_command_rejected(self):
        values=list(transplanted_state(self.anchor,self.source,'actuator'))
        values[1][0]=-1
        with self.assertRaises(ValueError):validate_boundary(*values,self.profile)
        values=list(transplanted_state(self.anchor,self.source,'actuator'));values[3][1]=3
        with self.assertRaises(ValueError):validate_boundary(*values,self.profile)
        with self.assertRaises(ValueError):transplanted_state(self.anchor,self.source,'unregistered')

    def test_geometric_body_contact_cannot_be_called_legal_patch_tangency(self):
        with self.assertRaises(ValueError):check_geometry({'gap_m':1e-8,'pair':['body','target']},'touching',1e-8)
        with self.assertRaises(ValueError):check_geometry({'gap_m':-1e-10,'pair':['contact_front_001','target']},'touching',1e-8)
        check_geometry({'gap_m':1e-8,'pair':['contact_front_001','target']},'touching',1e-8)

if __name__=='__main__':unittest.main()
