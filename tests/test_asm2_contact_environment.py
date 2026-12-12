"""Two-layer M2 contact environment contract checks."""

import unittest

import mujoco
import numpy as np

from rm27_asm2.contact_environment import (AirframeModel, ContactEnvironment, DockingContactEvaluator,
                                            EpisodeRecipe, PlatformSpec)
from rm27_asm2.contacts import contact_record


class ContactEnvironmentContractTests(unittest.TestCase):
    def test_platform_rejects_adhesion(self):
        with self.assertRaises(ValueError):
            PlatformSpec("adhesive", np.zeros(3), np.ones(2), .02, adhesion=True)

    def test_27p5_platform_normal_and_edge_margin(self):
        platform = PlatformSpec.m2_inclined_27p5()
        self.assertAlmostEqual(platform.normal_world[2], np.cos(np.deg2rad(27.5)), places=12)
        self.assertAlmostEqual(platform.edge_margin_m, .03)
        self.assertEqual(platform.half_size_m.tolist(), [.18, .14])

    def test_asm2_model_identity_contains_instance_sources(self):
        model = AirframeModel.asm2()
        self.assertEqual(model.model_id, "rm27_asm2_142g_detailed_v1")
        self.assertEqual(len(model.geom_groups), 11874)
        self.assertEqual(len(model.identity_sha256), 64)

    def test_environment_exposes_22d_observation_and_native_step(self):
        env = ContactEnvironment.asm2((EpisodeRecipe("baseline"),))
        observation = env.observation()
        self.assertEqual(observation["policy"].shape, (1, 22))
        self.assertTrue(np.isfinite(np.asarray(observation["policy"])).all())
        next_observation, reward, terminated, truncated, info = env.step(np.zeros((1, 4)))
        self.assertEqual(next_observation["critic"].shape, (1, 22))
        self.assertEqual(np.asarray(reward).shape, (1,))
        self.assertEqual(np.asarray(terminated).shape, (1,))
        self.assertEqual(np.asarray(truncated).shape, (1,))
        self.assertIn("airframe_identity", info)

    def test_body_first_contact_does_not_veto_later_designated_contact(self):
        platform = PlatformSpec.m2_default()
        evaluator = DockingContactEvaluator(object(), platform, .0001)
        state = np.r_[0., 0., .02, 1., 0., 0., 0., 0., 0., -.1, 0., 0., 0.]

        def sample(group, tick, impulse):
            return contact_record(tick=tick, dt=.0001, group=group, geom=group + "_000",
                                  other_geom="m2_platform", point=[0., 0., 0.], normal=[0., 0., 1.],
                                  impulse=[0., 0., impulse], separation=-1e-6,
                                  pre_position=state[:3], pre_linear=state[7:10],
                                  pre_angular_world=[0., 0., 0.])

        self.assertIsNone(evaluator.observe([sample("body", 1, 0.)], state, 1))
        result = evaluator.observe([sample("contact_front", 2, 1e-6),
                                    sample("contact_rear", 2, 1e-6)], state, 2)
        self.assertTrue(result["qualified"])


if __name__ == "__main__":
    unittest.main()
