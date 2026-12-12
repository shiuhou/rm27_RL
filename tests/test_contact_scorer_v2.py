"""Synthetic contract tests for the independent 27.5 degree Scorer v2."""

import unittest

import mujoco
import numpy as np

from rm27_asm2.contact_environment import PlatformSpec, _euler_xyz
from rm27_asm2.contact_scorer_v2 import ContactScorerV2, ContactScorerV2Config
from rm27_asm2.contacts import contact_record
from rm27_asm2.flight_suite import rotation_matrix


def quaternion_from_matrix(matrix):
    result = np.empty(4)
    mujoco.mju_mat2Quat(result, np.asarray(matrix, dtype=float).reshape(9))
    return result


class ScorerV2Tests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.platform = PlatformSpec.m2_inclined_27p5()
        cls.rotation = cls.platform.rotation
        cls.quaternion = quaternion_from_matrix(cls.rotation)
        cls.state = np.r_[np.array([0., 0., .02]), cls.quaternion,
                          -cls.platform.normal_world * .1, np.zeros(3)]
        cls.config = ContactScorerV2Config(window_s=.001)

    def record(self, tick, *, group="contact_front", point=None, impulse=1e-4,
               distance=-1e-5, other="m2_platform"):
        point = self.platform.surface_center_m if point is None else np.asarray(point)
        normal = self.platform.normal_world
        return contact_record(
            tick=tick, dt=.0001, group=group, geom=f"{group}_000",
            other_geom=other, point=point, normal=normal,
            impulse=normal * impulse, separation=distance,
            pre_position=self.state[:3], pre_linear=self.state[7:10],
            pre_angular_world=[0., 0., 0.])

    def sample(self, tick, records=(), state=None):
        state = self.state if state is None else np.asarray(state)
        return {"tick": tick, "pre_state": state.tolist(), "records": list(records)}

    def test_body_first_contact_then_belly_qualifies(self):
        trace = [
            self.sample(10, [self.record(10, group="body", impulse=0., distance=-1e-5, other="m2_platform")]),
            self.sample(20, [self.record(20, group="contact_front")]),
            self.sample(21, [self.record(21, group="contact_front")]),
            self.sample(22, [self.record(22, group="contact_front")]),
        ]
        result = ContactScorerV2(self.platform, self.config).evaluate(trace)
        self.assertEqual(result["outcome"], "SUCCESS")
        self.assertEqual(result["reason"], "QUALIFIED")
        self.assertEqual(result["tc_minus_one_tick"], 21)
        self.assertAlmostEqual(result["load_delta_ms"], 0.)
        self.assertEqual(result["load_event_group"], "contact_front")
        self.assertEqual(result["first_touch"]["groups"], ["body"])

    def test_out_of_region_is_miss(self):
        point = self.platform.surface_center_m + self.platform.rotation[:, 0] * .16
        trace = [self.sample(20, [self.record(20, point=point)]),
                 self.sample(21, [self.record(21, point=point)]),
                 self.sample(22, [self.record(22, point=point)])]
        result = ContactScorerV2(self.platform, self.config).evaluate(trace)
        self.assertEqual(result["outcome"], "MISS")
        self.assertIn("patch_position", result["kinematic_failures"])

    def test_crash_precedes_success(self):
        trace = [self.sample(10, [self.record(10, group="body", impulse=.1, distance=-.01,
                                               other="m2_platform")]),
                 self.sample(20, [self.record(20, group="contact_front")]),
                 self.sample(21, [self.record(21, group="contact_front")]),
                 self.sample(22, [self.record(22, group="contact_front")])]
        result = ContactScorerV2(self.platform, self.config).evaluate(trace)
        self.assertEqual(result["outcome"], "CRASH")
        self.assertEqual(result["reason"], "BODY_PENETRATION")

    def test_second_group_outside_window_is_secondary_quality_signal(self):
        trace = [self.sample(20, [self.record(20, group="contact_front")]),
                 self.sample(21, [self.record(21, group="contact_front")]),
                 self.sample(22, [self.record(22, group="contact_front")]),
                 self.sample(31, [self.record(31, group="contact_rear")]),
                 self.sample(32, [self.record(32, group="contact_rear")]),
                 self.sample(33, [self.record(33, group="contact_rear")])]
        result = ContactScorerV2(self.platform, self.config).evaluate(trace)
        self.assertEqual(result["outcome"], "SUCCESS")
        self.assertFalse(result["dual_group_within_window"])
        self.assertAlmostEqual(result["dual_group_load_delta_ms"], 1.1)

    def test_single_group_requires_three_consecutive_loaded_steps(self):
        trace = [self.sample(20, [self.record(20)]),
                 self.sample(21, [self.record(21)]),
                 self.sample(22), self.sample(23, [self.record(23)])]
        result = ContactScorerV2(self.platform, self.config).evaluate(trace)
        self.assertEqual(result["outcome"], "MISS")
        self.assertEqual(result["reason"], "FIRST_TOUCH_UNLOADED")

    def test_eight_degree_alignment_is_checked_at_event_preimpact_step(self):
        state = self.state.copy()
        half_angle = np.deg2rad(8.) / 2.
        state[3:7] = quaternion_from_matrix(self.platform.rotation @ rotation_matrix(
            _euler_xyz(np.array([0., 8., 0.]))))
        trace = [self.sample(20, [self.record(20)] , state=state),
                 self.sample(21, [self.record(21)], state=state),
                 self.sample(22, [self.record(22)], state=state)]
        result = ContactScorerV2(self.platform, self.config).evaluate(trace)
        self.assertEqual(result["outcome"], "SUCCESS")
        self.assertLessEqual(result["metrics"]["alignment_deg"], 8.0 + 1e-9)

    def test_incremental_matches_independent_on_collision_and_free_flight(self):
        rng = np.random.default_rng(20261206)
        collision = [self.sample(tick, [self.record(tick, impulse=float(rng.uniform(0.0, 2e-4)))])
                     for tick in (20, 21, 22)]
        free_flight = [self.sample(tick, []) for tick in range(1, 18)]
        for trace in (collision, free_flight):
            independent = ContactScorerV2(self.platform, self.config).evaluate(trace)
            streaming = ContactScorerV2(self.platform, self.config)
            streaming.reset_incremental()
            for begin in range(0, len(trace), 3):
                streaming.update_incremental(trace[begin:begin + 3])
            self.assertEqual(streaming.finalize_incremental(), independent)

    def test_incremental_preserves_crash_precedence_within_one_control_batch(self):
        trace = [self.sample(20, [self.record(20)]),
                 self.sample(21, [self.record(21)]),
                 self.sample(22, [self.record(22)]),
                 self.sample(23, [self.record(23, group="body", impulse=.1, distance=-.01)])]
        independent = ContactScorerV2(self.platform, self.config).evaluate(trace)
        streaming = ContactScorerV2(self.platform, self.config)
        streaming.reset_incremental()
        self.assertEqual(streaming.update_incremental(trace), independent)


if __name__ == "__main__":
    unittest.main()
