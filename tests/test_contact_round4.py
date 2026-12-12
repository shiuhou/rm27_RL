import unittest
import numpy as np
from rm27_asm2.contact_environment import PlatformSpec
from rm27_asm2.contact_recipes import WorldFrameRecipe
from rm27_asm2.contact_reward import counterexample_report
from rm27_asm2.s4_pipeline import ROUND4_CURRICULUM, ReverseCurriculumSampler


class RoundFourTests(unittest.TestCase):
    def test_same_start_discounted_order(self):
        report = counterexample_report()
        for reason in ("KINEMATIC_GATE", "FIRST_TOUCH_UNLOADED"):
            r = report["discounted_returns"][reason]
            self.assertGreater(r["success"], r["marginal"] + 10)
            for timeout in ("hover_timeout", "full_horizon_timeout", "escape_timeout"):
                self.assertGreater(r["marginal"], r[timeout])
                self.assertGreater(r[timeout], max(r["hard_contact"], r["crash"]))
            self.assertLess(abs(r["hard_contact"] - r["crash"]), 1)

    def test_curriculum_joined_ranges_and_frozen_end(self):
        stages = ROUND4_CURRICULUM
        for left, right in zip(stages[:-2], stages[1:-1]):
            self.assertEqual(left.normal_distance_range_m[1], right.normal_distance_range_m[0])
            self.assertEqual(left.difficulty_range[1], right.difficulty_range[0])
        world = WorldFrameRecipe("one", "uphill", "train", 0., .30, .20, .30)
        platform = PlatformSpec.m2_inclined_27p5()
        base = world.to_episode_recipe(platform)
        sampler = ReverseCurriculumSampler([world], platform, seed=7, stages=stages)
        for stage in stages:
            r = sampler.sample(stage.name)
            self.assertTrue(stage.normal_distance_range_m[0] <= r.standoff_m <= stage.normal_distance_range_m[1])
            self.assertTrue(np.all(np.isfinite(r.tangent_offset_m)))
        for name in ("attitude_error_deg", "tangent_velocity_m_s", "tangent_offset_m", "inward_speed_m_s", "standoff_m"):
            np.testing.assert_allclose(getattr(r, name), getattr(base, name))
