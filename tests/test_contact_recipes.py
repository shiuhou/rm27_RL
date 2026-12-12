"""S2 world-frame recipe and frozen-family split checks."""

import hashlib
import json
import unittest

import numpy as np

from rm27_asm2.contact_environment import PlatformSpec, _euler_xyz, _quat_from_matrix
from rm27_asm2.contact_recipes import WorldFrameRecipe, manifest_sha256
from rm27_asm2.flight_suite import rotation_matrix


class ContactRecipeTests(unittest.TestCase):
    def test_world_recipe_converts_uphill_velocity_to_platform_frame(self):
        platform = PlatformSpec.m2_inclined_27p5()
        recipe = WorldFrameRecipe("uphill", "uphill", "test", 0., .6, .2, .3)
        converted = recipe.to_episode_recipe(platform)
        np.testing.assert_allclose(converted.tangent_velocity_m_s, [-.6, 0.])
        self.assertAlmostEqual(converted.inward_speed_m_s, .2)
        self.assertAlmostEqual(converted.standoff_m, .3)
        np.testing.assert_allclose(converted.tangent_offset_m, [.9, 0.], atol=1e-10)
        body_rotation = platform.rotation @ rotation_matrix(_euler_xyz(converted.attitude_error_deg))
        np.testing.assert_allclose(body_rotation, np.eye(3), atol=1e-10)

    def test_zero_world_attitude_is_horizontal_at_reset(self):
        platform = PlatformSpec.m2_inclined_27p5()
        recipe = WorldFrameRecipe("nominal", "uphill", "test", 0., 0., .2, .3)
        converted = recipe.to_episode_recipe(platform)
        body_rotation = platform.rotation @ rotation_matrix(_euler_xyz(converted.attitude_error_deg))
        np.testing.assert_allclose(_quat_from_matrix(body_rotation),
                                   _quat_from_matrix(np.eye(3)), atol=1e-12)
        np.testing.assert_allclose(converted.body_rate_rad_s, np.zeros(3))

    def test_frozen_manifest_has_family_disjoint_splits(self):
        with open("configs/rm27_contact_s2_recipes.json") as stream:
            manifest = json.load(stream)
        recipes = manifest["recipes"]
        self.assertEqual(len(recipes), 36)
        families = {}
        for row in recipes:
            families.setdefault(row["family"], set()).add(row["split"])
        self.assertTrue(all(len(splits) == 1 for splits in families.values()))
        self.assertEqual(manifest["manifest_sha256"], hashlib.sha256(
            json.dumps(recipes, sort_keys=True, separators=(",", ":")).encode()).hexdigest())
        self.assertEqual(manifest["main_splits"]["exploration"], ["downhill"])
        test_angles = {row["approach_azimuth_deg"] for row in recipes if row["split"] == "test"}
        self.assertEqual(test_angles, {30.0, -60.0, 110.0, -110.0})


if __name__ == "__main__":
    unittest.main()
