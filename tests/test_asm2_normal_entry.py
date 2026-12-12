"""CPU-only design and synthetic recovery evidence; no flight capability claims."""
import copy
import json
from pathlib import Path
import tempfile
import unittest

import numpy as np

from rm27_asm2.normal_entry import CONFIG, approach_axes, build_manifest, recovery_metrics, verify_pins


class NormalEntryTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.manifest = build_manifest()

    def test_selection_is_reproducible_and_budgeted(self):
        self.assertEqual(self.manifest, build_manifest())
        self.assertEqual(self.manifest["counts"], dict(nominal_anchors=8, correlated_variants=8,
                                                     independent_source_families=1, eligible=0, evaluated=0))
        ids = [r["candidate_id"] for r in self.manifest["candidates"]]
        self.assertEqual(len(ids), len(set(ids)))
        self.assertTrue(all(r["checks"]["physical_branch_ready"] == "BLOCKED" for r in self.manifest["candidates"]))
        verify_pins(self.manifest)

    def test_actual_registered_frame_and_matched_offsets(self):
        frame = np.asarray(self.manifest["frame"]["target_rotation_columns_slope_across_outward"])
        across, normal = frame[:, 1], frame[:, 2]
        for row in self.manifest["candidates"]:
            state = np.array(row["state13_proposal"])
            np.testing.assert_allclose(frame.T @ state[:3], row["position_target_slope_across_normal_m"], atol=1e-14)
            self.assertGreater(float(state[:3] @ normal), 0)
            self.assertLess(float(state[7:10] @ normal), 0)
            self.assertAlmostEqual(state[2], row["design_variables"]["gravity_height_m"])
            nominal = next(r for r in self.manifest["candidates"] if r["candidate_id"] == row["anchor_id"] + "/nominal")
            delta = state - nominal["state13_proposal"]
            np.testing.assert_allclose(delta[:3], row["perturbation_sign"] * .0005 * across, atol=1e-15)
            np.testing.assert_allclose(delta[7:10], row["perturbation_sign"] * .005 * across, atol=1e-15)
            np.testing.assert_array_equal(delta[3:7], 0)
            np.testing.assert_array_equal(delta[10:13], 0)
            self.assertEqual(row["actual_motor_thrust_N_proposal"], nominal["actual_motor_thrust_N_proposal"])
            self.assertEqual(row["held_motor_targets_N_proposal"], nominal["held_motor_targets_N_proposal"])

    def test_unsupported_frame_is_rejected(self):
        with self.assertRaises(ValueError):
            approach_axes(np.eye(3))  # Vertical normal has no horizontal approach direction.
        with self.assertRaises(ValueError):
            approach_axes(np.diag([-1, 1, 1]))

    def test_changed_source_content_rejected(self):
        with tempfile.TemporaryDirectory() as temp:
            p = Path(temp) / "source.json"
            p.write_text("changed")
            with self.assertRaisesRegex(ValueError, "source changed"):
                verify_pins({"source_pins": {"source.json": "0" * 64}}, temp)

    def test_feature_order_and_budget_drift_rejected(self):
        for mutation in ("order", "budget"):
            cfg = json.loads(CONFIG.read_text())
            if mutation == "order":
                cfg["variables"].reverse()
            else:
                cfg["proposed_pilot"]["native_validations_cap"] += 1
            with tempfile.TemporaryDirectory() as temp:
                path = Path(temp) / "config.json"
                path.write_text(json.dumps(cfg))
                with self.assertRaises(ValueError):
                    build_manifest(path)


class PermissiveRecoveryTests(unittest.TestCase):
    def setUp(self):
        self.thresholds = json.loads(CONFIG.read_text())["recovery"]
        self.dt = .0001
        n = 10001
        self.trace = dict(time_s=np.arange(n) * self.dt,
                          tilt_deg=np.zeros(n), body_rate_norm_rad_s=np.zeros(n), speed_norm_m_s=np.zeros(n),
                          signed_contact=np.zeros(n, dtype=bool), loaded_contact=np.zeros(n, dtype=bool),
                          designated_loaded_contact=np.zeros(n, dtype=bool), inside_airspace=np.ones(n, dtype=bool))
        self.trace["signed_contact"][1000:1501] = True
        self.trace["loaded_contact"][1000:1501] = True
        self.trace["designated_loaded_contact"][1000:1101] = True

    def assess(self, verdict="QUALIFIED"):
        return recovery_metrics(self.trace, self.thresholds, native_first_contact=verdict, expected_dt_s=self.dt)

    def test_sliding_body_loading_and_transient_rotation_can_recover(self):
        # Later loaded intervals are body-only; do not turn them into a veto.
        self.trace["tilt_deg"][1000:2500] = 120.
        self.trace["body_rate_norm_rad_s"][1000:2500] = 8.
        result = self.assess()
        self.assertEqual(result["recovery"], "PASS")
        self.assertEqual(result["qualified_contact_and_recovery"], "PASS")
        self.assertEqual(result["structural_survival"], "UNKNOWN")

    def test_recontact_restarts_window_then_allows_recovery(self):
        self.trace["signed_contact"][4000:4501] = True
        self.assertEqual(self.assess()["recovery"], "PASS")
        self.trace["signed_contact"][9500] = True
        result = self.assess()
        self.assertEqual(result["recovery"], "FAIL")
        self.assertGreater(result["longest_clear_stable_s"], .49)
        self.assertLess(result["trailing_clear_stable_s"], .051)

    def test_resting_on_plate_and_unloaded_intersections_do_not_pass(self):
        self.trace["signed_contact"][1000:] = True
        self.assertEqual(self.assess()["recovery"], "FAIL")
        self.trace["loaded_contact"][:] = False
        self.trace["designated_loaded_contact"][:] = False
        self.assertEqual(self.assess("REJECTED")["reason"], "NO_LOADED_CONTACT")

    def test_positive_gap_load_interrupts_free_flight(self):
        self.trace["loaded_contact"][8000] = True
        self.assertEqual(self.assess()["recovery"], "FAIL")

    def test_window_duration_and_final_relapse(self):
        self.trace["tilt_deg"][5000] = 26.
        self.assertEqual(self.assess()["recovery"], "FAIL")  # Only .4999 s stable.
        self.trace["tilt_deg"][5000] = 25.
        self.trace["tilt_deg"][4999] = 26.
        self.assertEqual(self.assess()["recovery"], "PASS")  # Exactly .5 s.
        self.trace["speed_norm_m_s"][-1] = 1.01
        self.assertEqual(self.assess()["recovery"], "FAIL")

    def test_recovery_does_not_relabel_forbidden_first_touch(self):
        result = self.assess("REJECTED")
        self.assertEqual(result["recovery"], "PASS")
        self.assertEqual(result["native_first_contact"], "REJECTED")
        self.assertEqual(result["qualified_contact_and_recovery"], "FAIL")
        self.assertEqual(self.assess("NOT_EVALUATED")["qualified_contact_and_recovery"], "NOT_EVALUATED")

    def test_airspace_exit_is_not_erased_by_recovery(self):
        self.trace["inside_airspace"][10] = False
        self.assertEqual(self.assess()["reason"], "AIRSPACE_EXIT")

    def test_missing_time_nan_or_contradictory_evidence_rejected(self):
        pristine = copy.deepcopy(self.trace)
        for kind in ("gap", "reverse", "nan", "missing", "contradictory"):
            self.trace = copy.deepcopy(pristine)
            if kind == "gap":
                self.trace["time_s"][7000:] += self.dt
            elif kind == "reverse":
                self.trace["time_s"][7000] -= 2 * self.dt
            elif kind == "nan":
                self.trace["tilt_deg"][7000] = np.nan
            elif kind == "missing":
                del self.trace["inside_airspace"]
            else:
                self.trace["loaded_contact"][:] = False
            with self.assertRaises((KeyError, ValueError)):
                self.assess()


if __name__ == "__main__":
    unittest.main()
