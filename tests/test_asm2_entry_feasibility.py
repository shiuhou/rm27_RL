"""New adapter tests consume saved G3.1.2 samples, never advance a simulator."""
import copy
from pathlib import Path
from types import SimpleNamespace
import tempfile
import unittest

import numpy as np

from rm27_asm2.asset import ROOT, read_json
from rm27_asm2.contact_task import ContactScorer, load_contact_spec
from rm27_asm2.entry_feasibility import (
    RUN, BudgetExhausted, Reservations, continuous_episode, optimize_candidate,
    shooting_cost, spline_commands, validate_candidate, save_episode, run_pilot, freeze_execution,
)
from rm27_asm2.flight import load_profile


class RecordedTail:
    """Saved-data iterator with the plant's read/step API; no dynamics model.

    Intentionally has no reset method. Passing a control is an error: the
    recorded tail held the original motor targets, and must not be relabeled
    as a response to new CTBR controls.
    """
    def __init__(self, arm):
        path = ROOT/".agents/runs/asm2-g312"
        self.saved = read_json(path/f"{arm}-tail.json")
        with np.load(path/f"{arm}-tail.npz", allow_pickle=False) as a:
            self.archive = {k: a[k].copy() for k in a.files}
        self.profile, self.spec = load_profile(), load_contact_spec()
        self.dt, self.tick = float(self.archive["physics_dt_s"]), 0
        self.data = SimpleNamespace(time=0., ctrl=self.archive["held_target_N"].copy())
        self.pre_state = self.state()

    def state(self):
        return self.archive["states"][self.tick].copy()

    @property
    def motor_thrust_N(self):
        return self.archive["rotor_thrust_N"][self.tick].copy()

    def integration(self):
        return self.archive["integration_states"][self.tick].copy()

    def set_ctbr(self, _):
        raise AssertionError("Saved trajectories cannot respond to new commands")

    def step_physics(self):
        self.pre_state = self.state()
        row = self.saved["steps"][self.tick]
        self.tick += 1
        self.data.time = self.tick*self.dt
        return row["contacts"]


class FeasibilityTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.manifest = read_json(RUN/"candidate_manifest.json")
        cls.recovery = cls.manifest["specification"]["recovery"]
        cls.envelope = read_json(ROOT/"configs/rm27_asm2_handover.json")["flight_envelope"]
        cls.profile, cls.spec = load_profile(), load_contact_spec()

    def tail(self, arm="nominal", latched=False):
        p = RecordedTail(arm)
        scorer = ContactScorer(p.spec)
        if latched:
            scorer.result = copy.deepcopy(p.saved["latched_verdict"])
            scorer.first_touch = scorer.result["first_touch"]
        result = continuous_episode(p, None, steps=100, recovery=self.recovery, envelope=self.envelope,
                                    scorer=scorer, capture_integration=p.integration)
        return p, result

    def test_saved_nominal_and_stale_continue_past_first_contact(self):
        for arm in ("nominal", "stale"):
            p, result = self.tail(arm)
            self.assertTrue(result["completed"])
            self.assertEqual(result["consumed_steps"], 100)
            self.assertEqual(result["contact"]["reason"], p.saved["latched_verdict"]["reason"])
            self.assertTrue(any(r["group"] == "body" and r["normal_force_N"] > 0
                                for interval in result["contacts"] for r in interval["records"]))
            np.testing.assert_array_equal(result["states"], p.archive["states"])
            np.testing.assert_array_equal(result["motor_thrust_N"], p.archive["rotor_thrust_N"])
            np.testing.assert_array_equal(result["integration_states"], p.archive["integration_states"])
            np.testing.assert_array_equal(result["motor_targets_N"], np.tile(p.archive["held_target_N"], (101, 1)))
            self.assertFalse(result["qualified_contact_and_recovery"])
            self.assertEqual(result["recovery"]["recovery"], "FAIL")  # 10 ms is insufficient, not a new flight failure.

    def test_latched_original_verdict_remains_byte_equivalent(self):
        p, result = self.tail(latched=True)
        self.assertEqual(result["contact"], p.saved["latched_verdict"])
        self.assertEqual(result["consumed_steps"], 100)

    def test_clock_discontinuity_is_rejected(self):
        p = RecordedTail("nominal")
        original = p.step_physics
        def broken():
            rows = original()
            p.data.time += .0001
            return rows
        p.step_physics = broken
        with self.assertRaisesRegex(ValueError, "discontinuity"):
            continuous_episode(p, None, steps=100, recovery=self.recovery, envelope=self.envelope)

    def test_wrong_control_phase_rejected_before_any_record_consumed(self):
        p = RecordedTail("nominal")
        p.tick = 1
        with self.assertRaisesRegex(ValueError, "control boundary"):
            continuous_episode(p, None, steps=100, recovery=self.recovery, envelope=self.envelope)
        self.assertEqual(p.tick, 1)

    def test_spline_action_order_scaling_and_bounds(self):
        p = np.tile([.2, -.4, .6, -.8], (6, 1))
        commands = spline_commands(p, controls=600, hover_thrust_N=self.profile.hover_thrust_N)
        np.testing.assert_allclose(commands, np.tile([.6*self.profile.hover_thrust_N, .4, -.8, 1.2], (600, 1)), atol=1e-14)
        p[::2] = 1.; p[1::2] = -1.
        u = spline_commands(p, controls=600, hover_thrust_N=self.profile.hover_thrust_N)
        self.assertTrue(np.all(abs(u[:, 1:]) <= 2+1e-14))
        self.assertTrue(np.all((u[:, 0] >= .5*self.profile.hover_thrust_N-1e-14)
                               & (u[:, 0] <= 1.5*self.profile.hover_thrust_N+1e-14)))

    def test_bad_commands_rejected_without_stepping(self):
        for value in (np.full(24, 1.01), np.full(24, np.nan), np.zeros(23)):
            with self.assertRaises(ValueError):
                spline_commands(value, controls=600, hover_thrust_N=self.profile.hover_thrust_N)
        p = RecordedTail("nominal")
        commands = np.array([[self.profile.hover_thrust_N, 0, 3, 0]]*2)
        with self.assertRaisesRegex(ValueError, "CTBR"):
            continuous_episode(p, commands, steps=100, recovery=self.recovery, envelope=self.envelope)
        self.assertEqual(p.tick, 0)

    def test_objective_tiers_prevent_no_contact_or_abort_from_winning(self):
        _, original = self.tail()
        costs = []
        for tier in (0, 1, 2, 3):
            r = copy.deepcopy(original)
            r["qualified_contact_and_recovery"] = tier == 0
            r["contact"]["qualified"] = tier < 2
            r["hard_failure"] = "FLIGHT_VOLUME_EXIT" if tier == 3 else None
            cost = shooting_cost(r, self.spec, self.profile, self.recovery)
            self.assertEqual(cost["tier"], tier)
            costs.append(cost["cost"])
        self.assertTrue(all(a < b for a, b in zip(costs, costs[1:])))

    def test_region_signal_penalizes_dangerous_velocity_at_same_position(self):
        _, baseline = self.tail()
        wrong = copy.deepcopy(baseline)
        wrong["states"][:, 7:10] += 10*self.spec.target_rotation[:, 1]
        a = shooting_cost(baseline, self.spec, self.profile, self.recovery)
        b = shooting_cost(wrong, self.spec, self.profile, self.recovery)
        self.assertGreater(b["components"]["contact"], a["components"]["contact"])

    def test_actuator_lag_is_not_ignored_by_objective(self):
        _, baseline = self.tail()
        wrong = copy.deepcopy(baseline)
        wrong["motor_thrust_N"][-1] = 0
        a = shooting_cost(baseline, self.spec, self.profile, self.recovery)
        b = shooting_cost(wrong, self.spec, self.profile, self.recovery)
        self.assertGreater(b["components"]["actuator_lag"], a["components"]["actuator_lag"])

    def test_budget_survives_failure_and_restart(self):
        with tempfile.TemporaryDirectory() as temp:
            m = copy.deepcopy(self.manifest)
            m["specification"]["proposed_pilot"]["maximum_objective_calls_per_nominal"] = 2
            budget = Reservations(temp, m)
            budget.reserve("optimization", "normal-entry-00/nominal")
            # The operation may fail after the reservation; no completion is required to charge it.
            budget = Reservations(temp, m)
            budget.reserve("optimization", "normal-entry-00/nominal")
            with self.assertRaises(BudgetExhausted):
                budget.reserve("optimization", "normal-entry-00/nominal")
            with self.assertRaises(ValueError):
                budget.reserve("optimization", "normal-entry-00/across-minus")
            budget.reserve("validation", "normal-entry-00/across-minus")
            with self.assertRaises(BudgetExhausted):
                budget.reserve("validation", "normal-entry-00/across-minus")
            self.assertEqual(len(list(Path(temp).glob("charge-*.json"))), 3)

    def test_restore_failure_is_charged_recorded_and_not_retried(self):
        with tempfile.TemporaryDirectory() as temp:
            budget = Reservations(temp, self.manifest)
            class InvalidBranch:
                def restore(self, _):
                    raise ValueError("source model mismatch")
            entries = []
            with self.assertRaisesRegex(ValueError, "source model"):
                optimize_candidate(InvalidBranch(), {"remaining_horizon_s": 3., "candidate_id": "normal-entry-00/nominal"},
                                   "normal-entry-00/nominal", self.manifest, budget,
                                   on_evaluation=lambda entry, episode: entries.append((entry, episode)))
            self.assertEqual(len(entries), 1)
            self.assertEqual(entries[0][0]["status"], "TECHNICAL_FAILURE")
            self.assertIsNone(entries[0][1])
            self.assertEqual(len(list(Path(temp).glob("charge-*.json"))), 1)

    def test_validation_rejects_cross_candidate_boundary(self):
        with tempfile.TemporaryDirectory() as temp:
            with self.assertRaisesRegex(ValueError, "another physical boundary"):
                validate_candidate(None, {"candidate_id": "normal-entry-01/nominal"}, "normal-entry-00/nominal",
                                   np.zeros(24), self.manifest, Reservations(temp, self.manifest))

    def test_saved_episode_retains_arrays_and_contacts_without_rerun(self):
        _, episode = self.tail()
        with tempfile.TemporaryDirectory() as temp:
            folder = Path(temp)/"saved"
            summary = save_episode(folder, episode)
            self.assertEqual(summary["consumed_steps"], 100)
            self.assertNotIn("states", summary)
            with np.load(folder/"trajectory.npz", allow_pickle=False) as data:
                np.testing.assert_array_equal(data["states"], episode["states"])
                np.testing.assert_array_equal(data["integration_states"], episode["integration_states"])
                np.testing.assert_array_equal(data["metric_loaded_contact"], episode["metrics"]["loaded_contact"])
            self.assertEqual(read_json(folder/"contacts.json"), episode["contacts"])
            with self.assertRaises(FileExistsError):
                save_episode(folder, episode)

    def test_offline_execution_freeze_and_source_drift_stop_before_native(self):
        with tempfile.TemporaryDirectory() as temp:
            freeze = Path(temp)/"execution.json"
            result = freeze_execution(freeze)
            self.assertFalse(result["pilot_execution_authorized"])
            self.assertEqual(result["budget"]["native_validations_cap"], 16)
            with self.assertRaises(FileExistsError):
                freeze_execution(freeze)
            result["source_pins"]["src/rm27_asm2/entry_feasibility.py"] = "0"*64
            import json
            freeze.write_text(json.dumps(result))
            with self.assertRaisesRegex(ValueError, "source changed"):
                run_pilot(Path(temp)/"must-not-create", freeze)
            self.assertFalse((Path(temp)/"must-not-create").exists())

    def test_global_budget_cap_is_enforced_across_candidates(self):
        m = copy.deepcopy(self.manifest)
        m["specification"]["proposed_pilot"]["native_validations_cap"] = 2
        with tempfile.TemporaryDirectory() as temp:
            budget = Reservations(temp, m)
            budget.reserve("validation", "normal-entry-00/nominal")
            budget.reserve("validation", "normal-entry-01/nominal")
            with self.assertRaises(BudgetExhausted):
                budget.reserve("validation", "normal-entry-02/nominal")


if __name__ == "__main__":
    unittest.main()
