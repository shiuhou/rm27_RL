"""Static geometry tests only; synthetic changes are not feasible-flight claims."""
import copy
import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

import numpy as np

from rm27_asm2.asset import ROOT
from rm27_asm2.contact_task import load_contact_spec
from rm27_asm2.flight_suite import rotation_matrix
from rm27_asm2.full_task_approach import patch_points
from rm27_asm2 import full_task_approach_v2 as approach


class BalancedApproachTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.spec = load_contact_spec()
        bank = json.loads((ROOT/".agents/runs/n1-r9-normal-entry/full-task-pilot-v1/reset-bank.json").read_text())
        cls.states = np.asarray([row["snapshot"]["state13"] for row in bank["rows"]])
        cls.parameters = approach.calibrate_parameters(cls.states, cls.spec)

    def state(self, gap=.2, speed=.8, tangent=.8, rate=3.):
        normal = self.spec.target_normal
        w = np.sqrt((1+normal[2])/2)
        q = np.r_[w, np.cross([0., 0., 1.], normal)/(2*w)]
        return np.r_[self.spec.target_center+gap*normal, q,
                     -speed*normal+tangent*self.spec.target_rotation[:, 0], [0., 0., rate]]

    def metrics(self, x):
        return approach.approach_metrics(np.atleast_2d(x), self.spec, self.parameters)

    def test_calibration_uses_registered_states_percentile_and_native_floors(self):
        p = self.parameters
        self.assertEqual(p["calibration"]["rows"], 63)
        self.assertEqual(p["native_gates"]["alignment_max_deg"], 8.)
        self.assertEqual(p["quality_weights"], {key:.2 for key in approach.CONDITIONS})
        # Independent position residual construction from the actual CAD points.
        r = rotation_matrix(self.states[:, 3:7])
        world = self.states[:, None, :3]+np.einsum("nij,pj->npi", r, patch_points(self.spec))
        local = (world-self.spec.target_center) @ self.spec.target_rotation
        residual = np.concatenate((np.maximum(np.abs(local[..., :2])-self.spec.region_halfsize_m, 0),
                                   np.abs(local[..., 2:3])), axis=2)
        expected = np.maximum(p["position_narrow_scale_m"], np.percentile(residual.max(axis=1), 95, axis=0))
        np.testing.assert_array_equal(p["position_broad_scale_m"], expected)
        self.assertEqual(p["position_narrow_scale_m"], [*self.spec.region_halfsize_m, 2*max(self.spec.region_halfsize_m)])
        for key in ("alignment_scales_deg", "normal_excess_scales_m_s",
                    "tangent_excess_scales_m_s", "rate_excess_scales_rad_s"):
            self.assertGreaterEqual(p[key][1], p[key][0])
        with self.assertRaises(ValueError): approach.calibrate_parameters(self.states[:-1], self.spec)

    def test_isolated_position_alignment_and_excesses_have_correct_direction(self):
        # Deliberately zero lever arms isolate quantities. Not a real airframe.
        with patch.object(approach, "patch_points", return_value=np.zeros((15, 3))):
            x = self.state()
            start = self.metrics(x)
            changes = {}
            y = x.copy(); y[:3] -= .05*self.spec.target_normal; changes["position"] = y
            y = x.copy(); y[7:10] += .2*self.spec.target_normal; changes["normal_speed"] = y
            y = x.copy(); y[7:10] -= .2*self.spec.target_rotation[:, 0]; changes["tangent_speed"] = y
            y = x.copy(); y[10:13] *= 2/3; changes["body_rate"] = y
            for name, changed in changes.items():
                with self.subTest(condition=name):
                    result = self.metrics(changed)
                    self.assertGreater(result["approach_potential"][0], start["approach_potential"][0])
                    for other in approach.CONDITIONS:
                        if other != name:
                            np.testing.assert_allclose(result["approach_quality_"+other], start["approach_quality_"+other], atol=1e-14)
            y = x.copy(); y[3:7] = [1., 0., 0., 0.]
            tilted = self.metrics(y)
            self.assertGreater(start["approach_quality_alignment"][0], tilted["approach_quality_alignment"][0])
            self.assertGreater(start["approach_potential"][0], tilted["approach_potential"][0])

    def test_velocity_signal_is_not_multiplied_by_near_gate_or_single_position_denominator(self):
        gains = []
        with patch.object(approach, "patch_points", return_value=np.zeros((15, 3))):
            for gap in (.02, .7):
                fast = self.state(gap=gap)
                slower = fast.copy(); slower[7:10] += .2*self.spec.target_normal
                gains.append(self.metrics(slower)["approach_potential"][0]-self.metrics(fast)["approach_potential"][0])
        self.assertGreater(gains[0], 0.)
        self.assertAlmostEqual(gains[0], gains[1], places=14)

    def test_native_velocity_deadband_has_no_unique_low_speed_target(self):
        with patch.object(approach, "patch_points", return_value=np.zeros((15, 3))):
            slow = self.metrics(self.state(speed=.03, tangent=.1, rate=.2))
            faster = self.metrics(self.state(speed=.18, tangent=.2, rate=1.4))
            np.testing.assert_allclose(slow["approach_potential"], faster["approach_potential"], atol=1e-14)
            self.assertLess(self.metrics(self.state(speed=0., tangent=.1, rate=.2))["approach_potential"][0], slow["approach_potential"][0])
            self.assertLess(self.metrics(self.state(speed=-.4, tangent=.1, rate=.2))["approach_potential"][0], slow["approach_potential"][0])

    def test_actual_cad_frame_quaternion_sign_and_point_velocity(self):
        x = self.state(rate=1.2)
        x[10:13] = [.4, -.3, 1.2]
        result = self.metrics(x)
        point = patch_points(self.spec)[result["approach_point_index"][0]]
        r = rotation_matrix(x[3:7])
        velocity = x[7:10]+r @ np.cross(x[10:13], point)
        normal = velocity @ self.spec.target_normal
        self.assertAlmostEqual(result["approach_speed_m_s"][0], -normal, places=12)
        self.assertAlmostEqual(result["approach_tangent_speed_m_s"][0], np.linalg.norm(velocity-normal*self.spec.target_normal), places=12)
        reverse = x.copy(); reverse[3:7] *= -1
        for key, value in result.items(): np.testing.assert_allclose(self.metrics(reverse)[key], value, atol=1e-12)

    def test_all_conditions_are_bounded_and_selected_from_one_joint_point(self):
        detail = approach.approach_components(self.states, self.spec, self.parameters)
        result = self.metrics(self.states)
        joint = sum(.2*detail["qualities"][key] for key in approach.CONDITIONS)
        expected = np.argmax(joint, axis=1)
        np.testing.assert_array_equal(expected, result["approach_point_index"])
        np.testing.assert_allclose(result["approach_potential"], joint[np.arange(63), expected], atol=1e-15)
        for key in approach.CONDITIONS:
            q = detail["qualities"][key]
            self.assertTrue(np.isfinite(q).all())
            self.assertTrue(np.all((q >= 0) & (q <= 1)))
            np.testing.assert_allclose(result["approach_quality_"+key], q[np.arange(63), expected], atol=1e-15)
        # Independent maxima would mix different colliders for at least one real row.
        independent = sum(.2*q.max(axis=1) for q in detail["qualities"].values())
        self.assertTrue(np.any(independent-result["approach_potential"] > 1e-8))

    def test_invalid_state_gate_scale_or_definition_is_rejected(self):
        for bad in (np.zeros((1, 13)), np.full((1,13), np.nan), np.zeros((0,13))):
            with self.assertRaises(ValueError): self.metrics(bad)
        variants = []
        p = copy.deepcopy(self.parameters); p["native_gates"]["normal_speed_max_m_s"] = .4; variants.append(p)
        p = copy.deepcopy(self.parameters); p["alignment_scales_deg"][0] = 9.; variants.append(p)
        p = copy.deepcopy(self.parameters); p["position_broad_scale_m"][0] = .001; variants.append(p)
        p = copy.deepcopy(self.parameters); p["quality_weights"]["alignment"] = .3; variants.append(p)
        p = copy.deepcopy(self.parameters); p["normal_excess_scales_m_s"][1] = float("nan"); variants.append(p)
        for p in variants:
            with self.assertRaises(ValueError): approach.approach_metrics(self.states, self.spec, p)

    def test_parameters_load_lazily_from_frozen_document(self):
        with TemporaryDirectory() as folder:
            path = Path(folder)/"scales.json"
            with patch.object(approach, "SCALES_CONFIG", path):
                with self.assertRaises(FileNotFoundError): approach.get_parameters()
                path.write_text(json.dumps(dict(schema="rm27.approach_scales_v2/1", parameters=self.parameters)))
                self.assertEqual(approach.get_parameters(), self.parameters)
                np.testing.assert_array_equal(approach.approach_metrics(self.states, self.spec)["approach_potential"],
                                              self.metrics(self.states)["approach_potential"])


if __name__ == "__main__":
    unittest.main()
