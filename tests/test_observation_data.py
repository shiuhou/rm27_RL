"""Behavior checks for saved-data observation, without research dependencies."""
import hashlib
import importlib.abc
import json
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import patch

from tools.observation.data import build_snapshot


def write_json(path, data):
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(data, indent=2) + "\n")


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


class Fixture:
    def __init__(self, root):
        self.project = Path(root)
        self.study = self.project / "studies" / "paired"
        self.sources = ["nominal", "speed_plus"]
        self.frames = [0, 64]
        bank = dict(sampling=dict(stage_frames=64,
                    stage_time_weights=[{"0.595": 1.0}, {"0.0": 1.0}]), rows=[
            dict(source_id=source, source_time_s=time,
                 reset_id=f"{source}/tick-{int(time * 10000):05d}")
            for time in (0.0, 0.595) for source in self.sources])
        original_bank = self.project / "inputs" / "bank.json"
        write_json(original_bank, bank)
        self.saved = dict(format="rm27.full_task_recovery_freeze/1", specification=dict(
            study_id="fixture-study", reset_bank="inputs/bank.json",
            evaluation_sources=self.sources, checkpoints=self.frames,
            evaluation_source_times_s=[0.0, 0.595],
            evaluation_action_semantics="RAW_GAUSSIAN_MEAN_THEN_ORIGINAL_TANH_CTBR",
            checkpoint_selection="FINAL_ONLY_NO_BEST_SELECTION",
            reset_semantics=dict(source_families=1, heldout_families=0)),
            source_pins={"inputs/bank.json": sha(original_bank), "frozen.py": "e" * 64},
            runs={arm:dict(output=f"studies/paired/{arm}", cap=128, eval_cap=8,
                 recovery_profile="baseline" if arm == "baseline" else "reflex_continuous_v1")
                 for arm in ("baseline", "candidate")})
        write_json(self.study / "study.json", self.saved)
        self.study_sha = sha(self.study / "study.json")
        for arm, record in self.saved["runs"].items():
            write_json(self.study / arm / "freeze.json", dict(study_sha256=self.study_sha,
                       run_configuration=record, source_pins=self.saved["source_pins"]))
            write_json(self.study / arm / "reset-bank.json", bank)

    def ledger(self, arm="baseline", *, consumed=64, closed=False):
        folder = self.study / arm
        data = dict(consumed=consumed, trained=consumed, abandoned=0,
                    native_evaluations=4 if not closed else 8, cap=128, eval_cap=8,
                    evaluation_reservations=[], closed=closed)
        write_json(folder / "ledger.json", data)
        write_json(folder / "training-started.json", dict(freeze_sha256=sha(folder / "freeze.json")))
        if closed:
            write_json(folder / "completed.json", dict(status="FINISHED", consumed=consumed,
                       trained=consumed, abandoned=0, new_native_evaluations=8))
        return data

    def outcome(self, arm, frame, suite, source, *, qualified=True):
        time = 0.0 if suite == "normal" else 0.595
        return dict(checkpoint_frames=frame, checkpoint_sha256="a" * 64,
            suite=suite, source_id=source, source_time_s=time,
            reset_id=f"{source}/tick-{int(time * 10000):05d}",
            evidence_kind="NATIVE_FROZEN_CHECKPOINT_DEVELOPMENT",
            on_policy_sampled_actions=False, training_batch_eligible=False,
            contact=dict(qualified=qualified, reason="QUALIFIED" if qualified else "NO_SIGNED_TOUCH",
                contract_sha256="b" * 64, first_touch=dict(interval_end_s=.6001, tick=6001,
                groups=["contact_front"]) if qualified else None),
            recovery=dict(recovery="FAIL", reason="AIRSPACE_EXIT", trailing_clear_stable_s=0),
            safe_full_task="FAIL", complete_horizon=False, body_loaded_points=0, body_signed_points=4,
            hard_failure="FLIGHT_VOLUME_EXIT", physics_steps=100, actor_requests=2,
            first_failure=dict(elapsed_s=.01, events=[dict(reason="FLIGHT_VOLUME_EXIT")]),
            recontact=dict(signed_recontact=False, loaded_recontact=False))

    def report(self, arm="baseline", frame=0):
        cases = {f"{suite}/{source}":self.outcome(arm, frame, suite, source,
                 qualified=suite == "late") for suite in ("normal", "late") for source in self.sources}
        report = dict(frames=frame, checkpoint=f"studies/paired/{arm}/checkpoints/checkpoint-{frame:06d}.pt",
            checkpoint_sha256="a" * 64, episodes=4, cases=cases,
            independent_source_families=1, heldout=False)
        write_json(self.study / arm / f"eval-{frame:06d}.json", report)
        return report

    def snapshot(self):
        return build_snapshot(self.study, self.project)


class NoResearchImports(importlib.abc.MetaPathFinder):
    def find_spec(self, fullname, path=None, target=None):
        if fullname.split(".")[0] in {"rm27_asm2", "torch", "mujoco", "numpy", "omni", "isaacsim"}:
            raise AssertionError("Reader imported execution dependency: " + fullname)


class ObservationDataTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.fixture = Fixture(self.temp.name)

    def test_completed_study_counts_suites_and_arm_identity_without_source_validation(self):
        f = self.fixture
        for arm in ("baseline", "candidate"):
            f.ledger(arm, consumed=128, closed=True)
            for frame in f.frames:
                f.report(arm, frame)
        # The current tree is allowed to differ from a historical frozen source.
        (f.project / "frozen.py").write_text("new research implementation\n")
        result = f.snapshot()
        self.assertEqual(result["arms"]["baseline"]["status"], "COMPLETED")
        self.assertEqual(result["arms"]["baseline"]["budget"]["evaluations_completed"], 8)
        self.assertEqual(len(result["cases"]), 16)
        self.assertEqual(len({case["id"] for case in result["cases"]}), 16)
        summaries = result["evaluation_summaries"]
        self.assertTrue(all(row["qualified"] == (2 if row["suite"] == "late" else 0) for row in summaries))
        self.assertTrue(all(row["expected"] == row["evaluated"] == 2 for row in summaries))
        self.assertTrue(all(row["recovery"] == 0 for row in summaries))
        self.assertTrue(all(case["heldout"] is False for case in result["cases"]))
        self.assertEqual(result["diagnostics"], [])
        json.dumps(result, allow_nan=False)

    def test_training_exact_reset_stage_and_pending_tail_are_separate(self):
        f = self.fixture
        f.ledger(consumed=128, closed=True)
        rows = [dict(episode_id=f"train-{index}", consumed=consumed,
                     source_time_s=reset, reset_id=f"nominal/{reset}",
                     safe_full_task="FAIL", hard_failure="FLIGHT_VOLUME_EXIT",
                     body_loaded_points=loaded, total_reward=3.0,
                     contact_reason="QUALIFIED", recovery="FAIL")
                for index, (consumed, reset, loaded) in enumerate([(60, .595, 0), (100, .2, 3)])]
        (f.study / "baseline" / "episodes.jsonl").write_text("".join(json.dumps(row) + "\n" for row in rows))
        write_json(f.study / "baseline" / "final-open-training-episode" / "status.json",
                   dict(reason="BUDGET_CUT_NOT_TASK_TERMINATION", pending=True))
        result = f.snapshot()["arms"]["baseline"]["training"]
        self.assertEqual(result["completed_episodes"], 2)
        self.assertEqual([(row["stage"], row["source_time_s"], row["episodes"]) for row in result["groups"]],
                         [(1, .595, 1), (2, .2, 1)])
        self.assertTrue(result["pending_tail"]["pending"])
        self.assertEqual(result["pending_tail"]["decisions_after_last_completed"], 28)
        self.assertEqual(sum(row["episodes"] for row in result["groups"]), 2)

    def test_not_started_and_partially_written_ledger_are_unknown_not_zero(self):
        f = self.fixture
        result = f.snapshot()
        self.assertEqual(result["arms"]["baseline"]["status"], "NOT_STARTED")
        self.assertIsNone(result["arms"]["baseline"]["budget"]["consumed"])
        (f.study / "baseline" / "ledger.json").write_text('{"consumed": 10,')
        result = f.snapshot()
        self.assertEqual(result["arms"]["baseline"]["status"], "UNKNOWN")
        self.assertIsNone(result["arms"]["baseline"]["budget"]["consumed"])
        self.assertIn("INCOMPLETE_OR_INVALID_JSON", [d["code"] for d in result["diagnostics"]])

    def test_incomplete_jsonl_tail_waits_but_complete_malformed_line_invalidates(self):
        f = self.fixture
        path = f.study / "baseline" / "learning.jsonl"
        path.write_text('{"frames":64,"reward_mean":1}\n{"frames":128')
        result = f.snapshot()
        self.assertEqual(len(result["arms"]["baseline"]["learning"]), 1)
        self.assertIn("PARTIAL_JSONL_TAIL", [d["code"] for d in result["diagnostics"]])
        path.write_text('{"frames":64,"reward_mean":1}\n{"frames":128\n')
        result = f.snapshot()
        self.assertIsNone(result["arms"]["baseline"]["learning"])
        self.assertTrue(any(d["level"] == "error" and d["code"] == "MALFORMED_JSONL_LINE"
                            for d in result["diagnostics"]))

    def test_charged_evaluations_are_distinct_from_complete_outcomes_during_evaluation(self):
        f = self.fixture
        f.ledger()
        outcome = f.outcome("baseline", 0, "late", "nominal")
        write_json(f.study / "baseline" / "evaluation/000000/late/nominal/outcome.json", outcome)
        result = f.snapshot()
        arm = result["arms"]["baseline"]
        self.assertEqual(arm["status"], "ACTIVE_SAVED_PROGRESS")
        self.assertEqual(arm["budget"]["evaluations_charged"], 4)
        self.assertEqual(arm["budget"]["evaluations_completed"], 1)
        row = next(row for row in result["evaluation_summaries"]
                   if row["arm"] == "baseline" and row["checkpoint"] == 0 and row["suite"] == "late")
        self.assertEqual((row["evaluated"], row["expected"], row["status"]), (1, 2, "PARTIAL"))
        self.assertFalse(row["report_complete"])

    def test_mismatched_report_case_and_freeze_are_not_counted(self):
        f = self.fixture
        report = f.report()
        report["cases"]["normal/nominal"]["checkpoint_sha256"] = "c" * 64
        write_json(f.study / "baseline" / "eval-000000.json", report)
        result = f.snapshot()
        self.assertEqual(len(result["cases"]), 3)
        self.assertIn("EVALUATION_CASE_IDENTITY", [d["code"] for d in result["diagnostics"]])
        freeze_path = f.study / "baseline" / "freeze.json"
        freeze = json.loads(freeze_path.read_text())
        freeze["study_sha256"] = "d" * 64
        write_json(freeze_path, freeze)
        result = f.snapshot()
        self.assertEqual(result["arms"]["baseline"]["status"], "IDENTITY_ERROR")
        self.assertIsNone(result["arms"]["baseline"]["budget"])
        self.assertEqual(result["cases"], [])

    def test_unknown_success_metric_does_not_become_failure_count(self):
        f = self.fixture
        report = f.report()
        del report["cases"]["late/nominal"]["contact"]["qualified"]
        write_json(f.study / "baseline" / "eval-000000.json", report)
        result = f.snapshot()
        summary = next(row for row in result["evaluation_summaries"]
                       if row["arm"] == "baseline" and row["checkpoint"] == 0 and row["suite"] == "late")
        self.assertEqual(summary["evaluated"], 2)
        self.assertIsNone(summary["qualified"])
        self.assertIsNone(summary["qualified_then_recovered"])

    def test_duplicate_or_nonfinite_rows_are_explicit_errors(self):
        path = self.fixture.study / "baseline" / "learning.jsonl"
        for line in ('{"frames":64,"frames":128}\n', '{"frames":64,"reward_mean":NaN}\n'):
            with self.subTest(line=line):
                path.write_text(line)
                result = self.fixture.snapshot()
                self.assertIsNone(result["arms"]["baseline"]["learning"])
                self.assertIn("MALFORMED_JSONL_LINE", [d["code"] for d in result["diagnostics"]])

    def test_replay_maps_only_receipt_bound_existing_cases(self):
        f = self.fixture
        f.report()
        path = f.study / "postprocess" / "representative-replay.html"
        path.parent.mkdir(parents=True)
        path.write_text("<!doctype html><p>saved replay</p>")
        receipt = dict(input_sha256={"studies/paired/study.json": f.study_sha},
            output_sha256={path.name:sha(path)}, clips=[dict(id="baseline / 0 / late nominal",
            displayed_samples=3, recorded_samples=100)])
        write_json(path.parent / "receipt.json", receipt)
        result = f.snapshot()
        self.assertEqual(result["replay"]["status"], "AVAILABLE")
        case = next(case for case in result["cases"] if case["suite"] == "late" and case["source_id"] == "nominal")
        self.assertEqual(case["replay"], dict(path=str(path), index=0))
        path.write_text("changed")
        result = f.snapshot()
        self.assertEqual(result["replay"]["status"], "IDENTITY_ERROR")
        self.assertTrue(all(case["replay"] is None for case in result["cases"]))

    def test_reads_are_bounded_and_do_not_mutate_source_or_import_execution(self):
        f = self.fixture
        f.report()
        before = {str(path):sha(path) for path in f.project.rglob("*") if path.is_file()}
        guard = NoResearchImports()
        sys.meta_path.insert(0, guard)
        try:
            with patch("builtins.open", side_effect=AssertionError("Unexpected raw builtins.open")):
                f.snapshot()
        finally:
            sys.meta_path.remove(guard)
        after = {str(path):sha(path) for path in f.project.rglob("*") if path.is_file()}
        self.assertEqual(before, after)
        with patch("tools.observation.data.MAX_JSON_BYTES", 10):
            result = f.snapshot()
        self.assertIsNone(result["study"])
        self.assertIn("READ_LIMIT", [d["code"] for d in result["diagnostics"]])


if __name__ == "__main__":
    unittest.main()
