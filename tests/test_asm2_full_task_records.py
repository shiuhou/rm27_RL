"""Saved-row full-task tests: no physics construction, stepping or policy."""
import copy
import json
import subprocess
import sys
import unittest

import numpy as np

from rm27_asm2.asset import ROOT
from rm27_asm2.contact_task import ContactScorer, load_contact_spec
from rm27_asm2.entry_feasibility import state_metrics
from rm27_asm2.full_task_records import assess_saved_episode, load_saved_episode
from rm27_asm2.normal_entry import CONFIG, recovery_metrics


BASE = ROOT / ".agents/runs/n1-r9-normal-entry/derived-entry"


class FullTaskRecordsTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.spec = load_contact_spec()
        cls.recovery = json.loads(CONFIG.read_text())["recovery"]
        path = BASE / "low-normal-speed-v1/candidate"
        with np.load(path / "trajectory.npz", allow_pickle=False) as archive:
            cls.arrays = {key: archive[key] for key in archive.files}
        cls.contacts = json.loads((path / "contacts.json").read_text())
        cls.outcome = json.loads((path / "outcome.json").read_text())

    def assess(self, arrays=None, contacts=None, outcome=None, **kwargs):
        return assess_saved_episode(self.arrays if arrays is None else arrays,
                                    self.contacts if contacts is None else contacts,
                                    self.outcome if outcome is None else outcome,
                                    spec=self.spec, recovery=self.recovery, **kwargs)

    def test_original_negative_keeps_qualified_contact_and_recovery(self):
        result = load_saved_episode(BASE / "recovery-pd-witness/episode",
                                   spec=self.spec, recovery=self.recovery)
        self.assertEqual(result["native_first_contact"], "QUALIFIED")
        self.assertEqual(result["recovery"]["recovery"], "PASS")
        self.assertEqual(result["qualified_contact_and_recovery"], "PASS")
        self.assertEqual(result["safe_full_task"], "FAIL")
        self.assertEqual(result["no_body_load"], "FAIL")
        self.assertEqual(result["body_loaded_points"], 443)
        self.assertGreater(result["body_signed_points"], 0)

    def test_low_speed_and_six_saved_neighbors_preserve_results(self):
        paths = [BASE / "low-normal-speed-v1/candidate"]
        cases = json.loads((BASE / "entry-neighbors-v1/manifest.json").read_text())["cases"]
        self.assertEqual(len(cases), 6)
        paths.extend(BASE / "entry-neighbors-v1" / case["id"] / "native" for case in cases)
        for path in paths:
            with self.subTest(path=path):
                result = load_saved_episode(path, spec=self.spec, recovery=self.recovery)
                self.assertEqual(result["safe_full_task"], "PASS")
                self.assertEqual(result["native_first_contact"], "QUALIFIED")
                self.assertTrue(result["native_contact_exact"] and result["recovery_exact"])
                self.assertEqual(result["body_loaded_points"], 0)
                self.assertEqual(result["body_signed_points"], 0)
                self.assertEqual(result["sample_count"], 30001)
                self.assertEqual(result["command_count"], 600)
                self.assertEqual(result["new_physics_steps"], 0)

    def test_missing_and_corrupt_saved_fields_rejected(self):
        for key in ("states", "integration_states", "motor_thrust_N", "motor_targets_N",
                    "metric_loaded_contact", "metric_speed_norm_m_s", "command_apply_time_s"):
            arrays = dict(self.arrays)
            arrays.pop(key)
            with self.subTest(missing=key), self.assertRaises(ValueError):
                self.assess(arrays=arrays)
        arrays = dict(self.arrays)
        arrays["states"] = self.arrays["states"].copy()
        arrays["states"][4, 0] = np.nan
        with self.assertRaises(ValueError):
            self.assess(arrays=arrays)

    def test_clock_command_order_and_geometry_mismatch_rejected(self):
        arrays = dict(self.arrays)
        arrays["time_s"] = self.arrays["time_s"].copy()
        arrays["time_s"][100] += .0001
        with self.assertRaisesRegex(ValueError, "contiguous"):
            self.assess(arrays=arrays)
        arrays = dict(self.arrays)
        arrays["command_apply_time_s"] = self.arrays["command_apply_time_s"][::-1]
        with self.assertRaisesRegex(ValueError, "command timing"):
            self.assess(arrays=arrays)
        events = copy.deepcopy(self.contacts)
        events[0]["records"][0]["group"] = "body"
        with self.assertRaisesRegex(ValueError, "identity mismatch"):
            self.assess(contacts=events)
        events = copy.deepcopy(self.contacts)
        events[0]["records"][0]["interval_end_s"] += .005
        with self.assertRaisesRegex(ValueError, "clock"):
            self.assess(contacts=events)

    def test_missing_event_false_flags_and_forged_outcomes_rejected(self):
        with self.assertRaises(ValueError):
            self.assess(contacts=self.contacts[1:])
        arrays = dict(self.arrays)
        arrays["metric_signed_contact"] = self.arrays["metric_signed_contact"].copy()
        arrays["metric_signed_contact"][-1] = True
        with self.assertRaisesRegex(ValueError, "flag disagrees"):
            self.assess(arrays=arrays)
        outcome = copy.deepcopy(self.outcome)
        outcome["contact"]["reason"] = "NO_SIGNED_TOUCH"
        with self.assertRaisesRegex(ValueError, "first-contact receipt"):
            self.assess(outcome=outcome)
        outcome = copy.deepcopy(self.outcome)
        outcome["recovery"]["trailing_clear_stable_s"] = 100.
        with self.assertRaisesRegex(ValueError, "Recovery receipt"):
            self.assess(outcome=outcome)

    def test_incomplete_saved_horizon_cannot_pass(self):
        outcome = copy.deepcopy(self.outcome)
        outcome["completed"] = False
        result = self.assess(outcome=outcome)
        self.assertEqual(result["safe_full_task"], "FAIL")
        self.assertFalse(result["completed"])
        with self.assertRaisesRegex(ValueError, "horizon"):
            self.assess(expected_horizon_s=4.)

    def test_synthetic_unloaded_body_sign_is_separate_from_load_veto(self):
        # Synthetic additional body-only zero-force event, after the native
        # first-contact latch. It is not an observed physical perturbation.
        arrays = {key: value.copy() for key, value in self.arrays.items()}
        events = copy.deepcopy(self.contacts)
        tick = 15000
        self.assertNotIn(tick, {event["tick"] for event in events})
        row = copy.deepcopy(events[0]["records"][0])
        row.update(tick=tick, interval_start_s=(tick - 1) * self.spec.dt,
                   interval_end_s=tick * self.spec.dt, group="body", geom="collision_0_550",
                   distance_m=-1e-6, normal_force_N=0.,
                   force_on_drone_world_N=[0., 0., 0.], impulse_on_drone_world_Ns=[0., 0., 0.])
        events.append(dict(tick=tick, elapsed_s=tick * self.spec.dt, records=[row]))
        events.sort(key=lambda event: event["tick"])
        arrays["metric_signed_contact"][tick] = True
        trace = {key.removeprefix("metric_"): value for key, value in arrays.items() if key.startswith("metric_")}
        outcome = copy.deepcopy(self.outcome)
        outcome["recovery"] = recovery_metrics(trace, self.recovery, native_first_contact="QUALIFIED", expected_dt_s=self.spec.dt)
        result = self.assess(arrays=arrays, contacts=events, outcome=outcome)
        self.assertEqual(result["body_signed_points"], 1)
        self.assertEqual(result["body_loaded_points"], 0)
        self.assertEqual(result["no_body_load"], "PASS")
        self.assertEqual(result["safe_full_task"], "PASS")

    def test_synthetic_recontact_and_late_relapse_reset_recovery_window(self):
        # Explicit synthetic fixture of metric samples; no plant is involved.
        n, dt = 10001, .0001
        trace = dict(time_s=np.arange(n) * dt, tilt_deg=np.zeros(n),
                     body_rate_norm_rad_s=np.zeros(n), speed_norm_m_s=np.zeros(n),
                     signed_contact=np.zeros(n, dtype=bool), loaded_contact=np.zeros(n, dtype=bool),
                     designated_loaded_contact=np.zeros(n, dtype=bool), inside_airspace=np.ones(n, dtype=bool))
        trace["signed_contact"][1000] = trace["loaded_contact"][1000] = True
        trace["designated_loaded_contact"][1000] = True
        trace["signed_contact"][9500] = True
        result = recovery_metrics(trace, self.recovery, native_first_contact="QUALIFIED", expected_dt_s=dt)
        self.assertEqual(result["recovery"], "FAIL")
        self.assertGreater(result["longest_clear_stable_s"], .5)
        self.assertLess(result["trailing_clear_stable_s"], .051)
        trace["signed_contact"][9500] = False
        trace["speed_norm_m_s"][-1] = 1.01
        result = recovery_metrics(trace, self.recovery, native_first_contact="QUALIFIED", expected_dt_s=dt)
        self.assertEqual(result["recovery"], "FAIL")
        self.assertEqual(result["trailing_clear_stable_s"], 0.)

    def test_synthetic_no_contact_cannot_pass_by_stable_flight(self):
        # Fully labeled synthetic fixture. Stable no-contact flight is not a task success.
        arrays = {key: value.copy() for key, value in self.arrays.items()}
        arrays["states"][:, 3:7] = [1., 0., 0., 0.]
        arrays["states"][:, 7:13] = 0.
        for key, value in state_metrics(arrays["states"], self.spec).items():
            arrays["metric_" + key] = value
        for key in ("signed_contact", "loaded_contact", "designated_loaded_contact"):
            arrays["metric_" + key][:] = False
        scorer = ContactScorer(self.spec)
        contact = scorer.finish()
        trace = {key.removeprefix("metric_"): value for key, value in arrays.items() if key.startswith("metric_")}
        rec = recovery_metrics(trace, self.recovery, native_first_contact="REJECTED", expected_dt_s=self.spec.dt)
        outcome = dict(contact=contact, recovery=rec, consumed_steps=30000,
                       completed=True, hard_failure=None)
        result = self.assess(arrays=arrays, contacts=[], outcome=outcome)
        self.assertEqual(result["native_first_contact_reason"], "NO_SIGNED_TOUCH")
        self.assertEqual(result["recovery"]["recovery"], "FAIL")
        self.assertEqual(result["safe_full_task"], "FAIL")

    def test_import_and_saved_assessment_forbid_simulator_dependencies(self):
        script = r'''
import builtins, json
original = builtins.__import__
forbidden = ("mujoco", "isaacgym", "omni", "rm27_asm2.flight_native", "rm27_asm2.contact_native", "rm27_asm2.terminal_isaac")
def guard(name, *args, **kwargs):
    if any(name == prefix or name.startswith(prefix + ".") for prefix in forbidden):
        raise AssertionError("Forbidden simulator dependency: " + name)
    return original(name, *args, **kwargs)
builtins.__import__ = guard
from rm27_asm2.full_task_records import load_saved_episode
from rm27_asm2.contact_task import load_contact_spec
from rm27_asm2.normal_entry import CONFIG
from rm27_asm2.asset import ROOT
result = load_saved_episode(ROOT / ".agents/runs/n1-r9-normal-entry/derived-entry/low-normal-speed-v1/candidate", spec=load_contact_spec(), recovery=json.loads(CONFIG.read_text())["recovery"])
assert result["safe_full_task"] == "PASS"
'''
        completed = subprocess.run([sys.executable, "-c", script], cwd=ROOT, capture_output=True, text=True)
        self.assertEqual(completed.returncode, 0, completed.stdout + completed.stderr)


if __name__ == "__main__":
    unittest.main()
