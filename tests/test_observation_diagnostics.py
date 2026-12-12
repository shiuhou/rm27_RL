"""Observation diagnostics use temporary metadata and never load a plant."""
import hashlib
import json
import os
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import patch

from tools.observation.diagnostics import check_repository, index_repository, run_suite


class DiagnosticsTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.root = Path(self.temp.name)

    def write(self, relative, text):
        path = self.root / relative
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(text)
        return path

    def study(self, pins):
        return self.write("runs/one/study.json", json.dumps(dict(source_pins=pins,
            specification=dict(study_id="fixture", runtime={"torch": "pinned-not-imported"}), runs={"baseline": {}})))

    def test_pin_integrity_missing_is_blocked_and_change_is_failure(self):
        source = self.write("src/frozen.py", "value = 1\n")
        expected = hashlib.sha256(source.read_bytes()).hexdigest()
        study = self.study({"src/frozen.py": expected, "absent.json": "0" * 64})
        report = check_repository(self.root, [study.parent])
        self.assertEqual(report["status"], "BLOCKED")
        pins = next(c for c in report["checks"] if c["name"] == "study_pins")
        self.assertEqual(pins["verified"], 1)
        self.assertEqual(pins["missing"], ["absent.json"])
        self.assertIn("src/frozen.py", report["protected_paths"])
        source.write_text("value = 2\n")
        self.assertEqual(check_repository(self.root, [study.parent])["status"], "FAIL")

    def test_pins_reject_symlink_and_escape_without_reading_target(self):
        outside = Path(self.temp.name).parent / (self.root.name + "-external")
        outside.write_text("private")
        self.addCleanup(lambda: outside.unlink(missing_ok=True))
        (self.root / "link").symlink_to(outside)
        study = self.study({"link": "0" * 64, "../escape": "0" * 64})
        report = check_repository(self.root, [study])
        pins = next(c for c in report["checks"] if c["name"] == "study_pins")
        self.assertEqual(set(pins["invalid"]), {"link", "../escape"})

    def test_syntax_is_parsed_without_importing_and_docs_ignore_archive_links(self):
        self.write("src/no_import.py", "raise AssertionError('must not execute')\n")
        self.write("README.md", "[history](.agents/runs/absent.json) [web](https://invalid.example) [doc](missing.md)\n")
        report = check_repository(self.root, [])
        syntax = next(c for c in report["checks"] if c["name"] == "python_syntax")
        docs = next(c for c in report["checks"] if c["name"] == "local_document_links")
        self.assertEqual(syntax["status"], "PASS")
        self.assertEqual(docs["missing"], [{"document": "README.md", "target": "missing.md"}])
        self.write("src/invalid.py", "def broken(\n")
        self.assertEqual(check_repository(self.root, [])["status"], "FAIL")

    def test_inventory_uses_metadata_does_not_infer_actor_from_filename(self):
        checkpoint = self.write("runs/one/actor-checkpoint.pt", "not a model")
        raw = self.write("runs/one/case/trajectory.npz", "not an archive")
        self.write("runs/one/case/outcome.json", json.dumps(dict(evidence_kind="NATIVE_FULL_TASK_PPO_TRAINING",
            on_policy_sampled_actions=True, source_id="nominal")))
        self.study({})
        self.write("runs/one/.venv/ignored.pt", "do not count")
        (self.root / "runs/one/link.pt").symlink_to(checkpoint)
        with patch("tools.observation.diagnostics._hash", wraps=lambda p: hashlib.sha256(p.read_bytes()).hexdigest()) as digest:
            result = index_repository(self.root, [self.root / "runs", self.root / "runs/one"])
        paths = {r["path"]: r for r in result["artifacts"]}
        self.assertEqual(paths["runs/one/actor-checkpoint.pt"]["controller_kind"], "UNKNOWN")
        self.assertEqual(paths["runs/one/case/trajectory.npz"]["controller_kind"], "ACTOR")
        self.assertEqual(paths["runs/one/case/trajectory.npz"]["identity"]["source_id"], "nominal")
        self.assertEqual(result["totals"]["files"], 4)
        self.assertEqual(result["studies"][0]["study_id"], "fixture")
        self.assertTrue(all(call.args[0].name == "study.json" for call in digest.call_args_list))
        self.assertEqual(raw.read_text(), "not an archive")

    def test_inventory_rejects_symlink_root_and_counts_logical_bytes(self):
        path = self.write("runs/evidence.json", "{}")
        (self.root / "alias").symlink_to(path.parent, target_is_directory=True)
        report = index_repository(self.root, [self.root / "alias"])
        self.assertEqual(report["status"], "BLOCKED")
        self.assertEqual(report["totals"]["files"], 0)
        report = index_repository(self.root, [self.root / "runs"])
        self.assertEqual(report["totals"]["logical_bytes"], 2)

    def test_large_or_old_metadata_keeps_inventory_entry_without_claiming_identity(self):
        self.write("runs/eval-000001.json", '{"checkpoint_sha256":"unread"}')
        self.write("runs/old/outcome.json", "[]")
        self.write("runs/old/trajectory.npz", "saved bytes")
        with patch("tools.observation.diagnostics.METADATA_LIMIT", 20):
            report = index_repository(self.root, [self.root / "runs"])
        rows = {r["path"]: r for r in report["artifacts"]}
        self.assertEqual(report["status"], "PASS")
        self.assertEqual(report["totals"]["files"], 3)
        self.assertEqual(rows["runs/eval-000001.json"]["metadata_status"], "NOT_READ_SIZE_LIMIT")
        self.assertEqual(rows["runs/old/outcome.json"]["metadata_status"], "UNREADABLE_METADATA")
        self.assertEqual(rows["runs/old/trajectory.npz"]["controller_kind"], "UNKNOWN")
        self.assertEqual(len(report["warnings"]), 2)

    def test_checkpoint_identity_comes_from_saved_reference_not_binary_loading(self):
        checkpoint = "runs/study/baseline/checkpoints/checkpoint-000064.pt"
        self.write(checkpoint, "opaque checkpoint bytes")
        self.write("runs/study/study.json", json.dumps(dict(specification=dict(study_id="paired"),
            runs={"baseline": {"output": "runs/study/baseline"}}, source_pins={})))
        self.write("runs/study/baseline/eval-000064.json", json.dumps(dict(checkpoint=checkpoint,
            checkpoint_sha256="b" * 64, frames=64)))
        report = index_repository(self.root, [self.root / "runs"])
        row = next(row for row in report["artifacts"] if row["kind"] == "checkpoint")
        self.assertEqual(row["study_id"], "paired")
        self.assertEqual(row["arm"], "baseline")
        self.assertEqual(row["controller_kind"], "ACTOR")
        self.assertEqual(row["identity"]["checkpoint_sha256"], "b" * 64)
        self.assertEqual(row["checkpoint_hash_status"], "RECORDED_NOT_RECOMPUTED")

    def test_selector_never_discovers_research_or_launches_for_missing_archive(self):
        self.write("tests/test_observation_fixture.py", "")
        self.write("tests/test_dangerous_simulation.py", "raise AssertionError('not selected')")
        report = run_suite(self.root, "tools", sys.executable, list_only=True)
        self.assertEqual(report["tests"], ["test_observation_fixture"])
        self.assertEqual(report["status"], "NOT_RUN")
        with patch("tools.observation.diagnostics.subprocess.run") as process:
            report = run_suite(self.root, "archive", sys.executable)
        self.assertEqual(report["status"], "BLOCKED")
        process.assert_not_called()
        with self.assertRaises(ValueError):
            run_suite(self.root, "all", sys.executable)

    def test_tools_selection_runs_only_explicit_modules_without_bytecode(self):
        self.write("tests/test_observation_fixture.py", "import unittest\nclass Smoke(unittest.TestCase):\n def test_ok(self): self.assertEqual(2+2,4)\n")
        self.write("tests/test_dangerous_simulation.py", "raise AssertionError('not selected')\n")
        report = run_suite(self.root, "tools", sys.executable)
        self.assertEqual(report["status"], "PASS", report["output"])
        self.assertIn('"tests": 1', report["output"])
        self.assertFalse((self.root / "tests/__pycache__").exists())

    def test_cuda_is_blocked_without_explicit_environment_opt_in(self):
        self.write("tests/test_asm2_recurrent_full_task.py", "")
        with patch.dict(os.environ, {}, clear=True), patch("tools.observation.diagnostics.subprocess.run") as process:
            report = run_suite(self.root, "cuda", sys.executable)
        self.assertEqual(report["status"], "BLOCKED")
        process.assert_not_called()


if __name__ == "__main__":
    unittest.main()
