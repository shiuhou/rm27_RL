"""CPU bookkeeping tests only; fixtures never construct a plant or infer actions."""
import copy
import json
from pathlib import Path
import unittest
from unittest.mock import patch

from rm27_asm2 import late_mean_evaluation as late


ROOT = Path(__file__).resolve().parents[1]
BANK = ROOT / ".agents/runs/n1-r9-normal-entry/full-task-pilot-v1/reset-bank.json"


class LateMeanEvaluationTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.bank = json.loads(BANK.read_text())

    def test_selects_exact_seven_archived_late_boundaries_without_mutation(self):
        before = copy.deepcopy(self.bank)
        rows = late.select_rows(self.bank)
        self.assertEqual([row["source_id"] for row in rows], self.bank["source_ids"])
        self.assertEqual(len(rows), 7)
        for row in rows:
            self.assertEqual(row["source_time_s"], .595)
            self.assertEqual(row["source_tick"], 5950)
            self.assertEqual(row["snapshot"]["tick"], 5950)
            self.assertEqual(len(row["snapshot"]["integration"]), 46)
            self.assertAlmostEqual(row["snapshot"]["remaining_horizon_s"], 2.405)
            self.assertAlmostEqual(row["predecessor_apply_time_s"], .59)
            self.assertEqual(row["recurrent_initialization"], "ZERO_AT_TRUE_RL_EPISODE_START")
        self.assertEqual(self.bank, before)

    def test_missing_duplicate_or_wrong_late_source_is_rejected(self):
        for mutation in ("missing", "duplicate", "source"):
            bank = copy.deepcopy(self.bank)
            index = next(i for i, row in enumerate(bank["rows"]) if row["source_time_s"] == .595)
            if mutation == "missing":
                bank["rows"].pop(index)
            elif mutation == "duplicate":
                bank["rows"].append(copy.deepcopy(bank["rows"][index]))
            else:
                bank["rows"][index]["source_id"] = "unpublished-source"
            with self.subTest(mutation=mutation), self.assertRaises(ValueError):
                late.select_rows(bank)

    def test_late_restore_clock_horizon_motor_channels_and_memory_drift_rejected(self):
        mutations = {
            "source_tick": lambda row: row.update(source_tick=5900),
            "snapshot_tick": lambda row: row["snapshot"].update(tick=5900),
            "horizon": lambda row: row["snapshot"].update(remaining_horizon_s=3.),
            "predecessor_time": lambda row: row.update(predecessor_apply_time_s=.595),
            "integration_length": lambda row: row["snapshot"]["integration"].pop(),
            "actual_motor": lambda row: row["snapshot"]["actual_motors"].__setitem__(0, 0.),
            "held_motor": lambda row: row["snapshot"]["held_targets"].__setitem__(0, 0.),
            "cold_memory": lambda row: row.update(recurrent_initialization="WITNESS_HIDDEN_STATE"),
            "authority_semantics": lambda row: row.update(rl_episode_semantics="WITNESS_CONTINUATION"),
        }
        for name, mutate in mutations.items():
            bank = copy.deepcopy(self.bank)
            row = next(row for row in bank["rows"] if row["source_time_s"] == .595)
            mutate(row)
            with self.subTest(mutation=name), self.assertRaises(ValueError):
                late.select_rows(bank)

    def test_touch_50_vs_51_ticks_separates_accepted_commands_from_motor_influence(self):
        # Explicit synthetic bookkeeping: two5ms commands, no physical state.
        start = 5950
        requests = [dict(accepted=True, apply_time_s=.595),
                    dict(accepted=True, apply_time_s=.600),
                    dict(accepted=False, apply_time_s=.605)]
        transitions = [dict(end_tick=6000, substeps=50), dict(end_tick=6050, substeps=50),
                       dict(end_tick=6050, substeps=0)]
        before_beat = late.touch_command_counts(start, start + 50, requests, transitions)
        after_beat = late.touch_command_counts(start, start + 51, requests, transitions)
        self.assertEqual(before_beat["accepted_before_touch"], 1)
        self.assertEqual(before_beat["completed_full_controls_before_touch"], 0)
        self.assertEqual(before_beat["commands_with_prior_motor_update"], 1)
        self.assertEqual(after_beat["accepted_before_touch"], 2)
        self.assertEqual(after_beat["completed_full_controls_before_touch"], 1)
        self.assertEqual(after_beat["commands_with_prior_motor_update"], 1)
        self.assertAlmostEqual(after_beat["reset_to_touch_interval_s"][0], .005)
        self.assertAlmostEqual(after_beat["reset_to_touch_interval_s"][1], .0051)
        immediate = late.touch_command_counts(start, start + 1, requests, transitions)
        self.assertEqual(immediate["accepted_before_touch"], 1)
        self.assertEqual(immediate["commands_with_prior_motor_update"], 0)
        absent = late.touch_command_counts(start, None, requests, transitions)
        self.assertIsNone(absent["accepted_before_touch"])
        with self.assertRaises(ValueError):
            late.touch_command_counts(start, start, requests, transitions)

    @staticmethod
    def outcome(*, qualified=True, recovery="PASS", complete=False, hard=None):
        return dict(contact=dict(qualified=qualified, reason="QUALIFIED" if qualified else "UNLOADED_FIRST_TOUCH",
            first_touch=dict(tick=5951, records=[dict(geom="contact_front_000", other_geom="board")], groups=["contact_front"])),
            recovery=dict(recovery=recovery, reason="RECOVERED_FREE_FLIGHT" if recovery == "PASS" else "NO_TRAILING_STABLE_FREE_FLIGHT_WINDOW"),
            complete_horizon=complete, hard_failure=hard, body_loaded_points=0,
            profile_clean_full_task="PASS" if qualified and recovery == "PASS" and complete and hard is None else "FAIL")

    def test_positive_gap_body_loading_veto_retains_all_tied_pairs(self):
        pair1 = dict(group="body", geom="body_A", other_geom="board", distance_m=1e-6, normal_force_N=.02)
        pair2 = dict(group="body", geom="body_B", other_geom="board", distance_m=-1e-6, normal_force_N=.03)
        contacts = [dict(tick=5951, records=[dict(group="body", normal_force_N=0., distance_m=-1e-6)]),
                    dict(tick=5952, records=[pair1, pair2])]
        outcome = self.outcome(qualified=False, hard="FLIGHT_VOLUME_EXIT")
        result = late.earliest_veto(5950, 6000, contacts, outcome, decision_tick=5952)
        self.assertEqual(result["tick"], 5952)
        self.assertAlmostEqual(result["elapsed_s"], .0002)
        self.assertEqual({event["reason"] for event in result["events"]},
                         {"BODY_LOADING", "UNLOADED_FIRST_TOUCH"})
        loaded = next(event for event in result["events"] if event["reason"] == "BODY_LOADING")
        self.assertEqual(loaded["pairs"], [pair1, pair2])
        self.assertEqual(result["within_tick_order"], "UNKNOWN")

    def test_rejection_uses_actual_decision_tick_and_hard_stop_uses_boundary(self):
        outcome = self.outcome(qualified=False, hard="PRECONTACT_SPEED_LIMIT")
        result = late.earliest_veto(5950, 6000, [], outcome, decision_tick=5960)
        self.assertEqual(result["tick"], 5960)
        self.assertEqual(result["events"][0]["reason"], "UNLOADED_FIRST_TOUCH")
        # A scorer can decide unloaded rejection after its first signed tick.
        self.assertNotEqual(result["tick"], outcome["contact"]["first_touch"]["tick"])
        outcome = self.outcome(hard="ALLOCATION_SATURATION")
        result = late.earliest_veto(5950, 5999, [], outcome, decision_tick=5951)
        self.assertEqual(result["tick"], 5999)
        self.assertEqual(result["events"][0]["reason"], "ALLOCATION_SATURATION")

    def test_signed_zero_load_and_transient_unrecovered_state_are_not_instant_vetoes(self):
        outcome = self.outcome(recovery="FAIL")
        contacts = [dict(tick=5955, records=[dict(group="body", distance_m=-1e-6, normal_force_N=0.)])]
        self.assertIsNone(late.earliest_veto(5950, 6000, contacts, outcome, decision_tick=5951))
        # Recovery failure becomes a task veto only at the actual3s deadline.
        outcome["complete_horizon"] = True
        result = late.earliest_veto(5950, 30000, contacts, outcome, decision_tick=5951)
        self.assertEqual(result["tick"], 30000)
        self.assertAlmostEqual(result["elapsed_s"], 2.405)
        self.assertEqual(result["events"][0]["reason"], "NO_TRAILING_STABLE_FREE_FLIGHT_WINDOW")
        no_touch = self.outcome(qualified=False, recovery="FAIL", complete=True)
        no_touch["contact"]["first_touch"] = None
        result = late.earliest_veto(5950, 30000, [], no_touch, decision_tick=30000)
        self.assertIn("NO_SIGNED_TOUCH_AT_DEADLINE", {event["reason"] for event in result["events"]})

    def test_paired_component_counts_do_not_promote_qualification_to_full_task(self):
        sources = self.bank["source_ids"]
        outcomes = {source: dict(zero=self.outcome(qualified=False), final=self.outcome(qualified=False)) for source in sources}
        for source, arms in ((sources[0], ("zero", "final")), (sources[1], ("zero",)), (sources[2], ("final",))):
            for arm in arms:
                outcomes[source][arm] = self.outcome(complete=True)
        outcomes[sources[3]]["final"] = self.outcome(qualified=True, recovery="FAIL", complete=True)
        outcomes[sources[4]]["final"] = self.outcome(qualified=True, complete=True)
        outcomes[sources[4]]["final"].update(profile_clean_full_task="FAIL", body_loaded_points=3)
        with patch.object(late, "create_episode", side_effect=AssertionError("No simulator/Actor execution allowed")):
            result = late.paired_summary(outcomes, sources)
        self.assertEqual(result["common"], [sources[0]])
        self.assertEqual(result["lost"], [sources[1]])
        self.assertEqual(result["added"], [sources[2]])
        self.assertEqual(result["neither"], sources[3:])
        self.assertEqual(result["counts"]["zero"]["clean_full_task"], 2)
        self.assertEqual(result["counts"]["final"]["clean_full_task"], 2)
        self.assertEqual(result["counts"]["final"]["qualified"], 4)
        self.assertEqual(result["counts"]["final"]["body_loaded"], 1)
        self.assertEqual(result["independent_source_families"], 1)
        self.assertEqual(result["independent_heldout"], 0)
        self.assertEqual(result["normal_entry_capability"], "NOT_TESTED_BY_LATE_START_COMPARISON")
        self.assertFalse(result["automatic_training"])
        broken = copy.deepcopy(outcomes)
        broken[sources[0]].pop("zero")
        with self.assertRaises(ValueError):
            late.paired_summary(broken, sources)
        broken = copy.deepcopy(outcomes)
        broken.pop(sources[0])
        with self.assertRaises(ValueError):
            late.paired_summary(broken, sources)

    def test_raw_persistence_precedes_assessment_and_survives_collection_exception(self):
        # Synthetic call ordering only: no files, plant or policy are created.
        class EpisodeStub:
            def __init__(self, failure):
                self.failure, self.calls = failure, []

            def collect(self):
                self.calls.append("collect")
                if self.failure == "collection":
                    raise RuntimeError("injected collection error")

            def persist_raw(self, folder):
                self.calls.append(("persist_raw", folder))

            def assess(self):
                self.calls.append("assess")
                raise RuntimeError("injected assessment error")

        folder = Path("synthetic-not-written")
        assessment_failure = EpisodeStub("assessment")
        with self.assertRaisesRegex(RuntimeError, "assessment error"):
            late.collect_save_assess(assessment_failure, folder)
        self.assertEqual(assessment_failure.calls, ["collect", ("persist_raw", folder), "assess"])
        collection_failure = EpisodeStub("collection")
        with self.assertRaisesRegex(RuntimeError, "collection error"):
            late.collect_save_assess(collection_failure, folder)
        self.assertEqual(collection_failure.calls, ["collect", ("persist_raw", folder)])


if __name__ == "__main__":
    unittest.main()
