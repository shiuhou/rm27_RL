"""Offline carryover source, inference and budget checks; no physics steps or optimizer updates."""

import importlib.util
import json
from pathlib import Path
import tempfile
import unittest


SCRIPT = Path(__file__).absolute().parents[1] / ".agents/runs/contact-carryover/audit_sources.py"
SPEC = importlib.util.spec_from_file_location("contact_carryover_audit", SCRIPT)
audit = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(audit)


class ContactCarryoverSourceTests(unittest.TestCase):
    def test_frozen_matrix_has_64_trials_and_reload_does_not_inflate_cases(self):
        trials = audit.planned_trials([f"train_{i}" for i in range(8)])
        self.assertEqual(len(trials), 64)
        self.assertEqual(len({row["trial_id"] for row in trials}), 64)
        originals = {row["trial_id"] for row in trials if row["repeat_of"] is None}
        self.assertEqual(len(originals), 54)
        for row in trials:
            if row["repeat_of"]:
                self.assertIn(row["repeat_of"], originals)
                self.assertFalse(row["counts_as_new_independent_case"])
        self.assertEqual(sum(row["group"] == "current_train" for row in trials), 24)

    def test_duplicate_or_reduced_train_set_is_rejected(self):
        for recipes in (["duplicate"] * 8, ["only_one"]):
            with self.assertRaises(ValueError):
                audit.planned_trials(recipes)

    def test_missing_and_changed_pins_are_distinct(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            self.assertEqual(audit.file_record(root, "absent")["status"], "MISSING")
            (root / "asset").write_bytes(b"source")
            first = audit.file_record(root, "asset")
            self.assertEqual(audit.file_record(root, "asset", first["sha256"])["status"], "MATCH")
            (root / "asset").write_bytes(b"changed")
            self.assertEqual(audit.file_record(root, "asset", first["sha256"])["status"], "MISMATCH")

    def test_outside_and_symlink_paths_are_rejected_before_source_read(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            (root / "file.pt").symlink_to(root / "not_present")
            (root / "linked_dir").symlink_to(root / "not_present", target_is_directory=True)
            for path in ("../outside.pt", "/outside.pt", "file.pt", "linked_dir/weights.pt"):
                self.assertEqual(audit.file_record(root, path)["status"], "REJECTED_PATH")
            self.assertEqual(audit.checkpoint_inventory(root), [])

    def test_incomplete_package_closes_gate_and_runs_nothing(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            (root / "configs").mkdir()
            (root / "configs/rm27_asm2_terminal_pilot.json").write_text('{"pins": {}}')
            contract = {key: {"path": "absent", "sha256": "0" * 64}
                        for key in ("field_geometry", "registration")}
            (root / "configs/rm27_asm2_contact.json").write_text(json.dumps(contract))
            recipes = {"recipes": [{"recipe_id": f"train_{i}", "split": "train"} for i in range(8)]}
            (root / "configs/rm27_contact_s2_recipes.json").write_text(json.dumps(recipes))
            result = audit.audit(root)
            self.assertEqual(result["status"], "BLOCKED_MISSING_SOURCE_PACKAGE")
            self.assertTrue(result["missing_dependencies"])
            self.assertEqual(result["counters"]["native_attempted"], 0)
            self.assertEqual(result["counters"]["policy_updates"], 0)
            self.assertTrue(all(row["status"] == "NOT_RUN" for row in result["trials"]))


class LegacyAdapterTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        import numpy as np
        adapter_path = SCRIPT.with_name("adapters.py")
        spec = importlib.util.spec_from_file_location("carryover_adapters", adapter_path)
        cls.adapter = importlib.util.module_from_spec(spec)
        import sys
        sys.modules[spec.name] = cls.adapter
        spec.loader.exec_module(cls.adapter)
        cls.np = np
        cls.records = cls.adapter.verified_json(
            ".agents/runs/asm2-terminal/navigation-entry-evidence/states.json")["records"]

    def test_frame_roundtrip_preserves_physical_state_and_body_rates(self):
        np = self.np
        for record in self.records:
            state = np.asarray(record["state"])
            mapped = self.adapter.state_to_current(state)
            back = self.adapter.state_to_legacy(mapped)
            np.testing.assert_allclose(back, state, atol=1e-15, rtol=0)
            np.testing.assert_array_equal(mapped[10:13], state[10:13])
            np.testing.assert_allclose(self.adapter.rotation_matrix(mapped[3:7]),
                                       self.adapter.Q @ self.adapter.rotation_matrix(state[3:7]),
                                       atol=16*np.finfo(float).eps, rtol=0)

    def test_world_mapping_preserves_gravity_and_contact_approach_geometry(self):
        np = self.np
        np.testing.assert_array_equal(self.adapter.Q @ [0., 0., -9.81], [0., 0., -9.81])
        theta = np.deg2rad(27.5)
        old_normal = np.array([-np.sin(theta), 0., np.cos(theta)])
        new_normal = np.array([np.sin(theta), 0., np.cos(theta)])
        np.testing.assert_allclose(self.adapter.Q @ old_normal, new_normal, atol=1e-15)
        for record in self.records:
            state = np.asarray(record["state"])
            mapped = self.adapter.state_to_current(state)
            self.assertAlmostEqual(state[:3] @ old_normal, mapped[:3] @ new_normal)
            self.assertAlmostEqual(state[7:10] @ old_normal, mapped[7:10] @ new_normal)
            self.assertAlmostEqual(np.linalg.norm(state[:3]), np.linalg.norm(mapped[:3]))
            old_tangent = state[7:10]-(state[7:10] @ old_normal)*old_normal
            new_tangent = mapped[7:10]-(mapped[7:10] @ new_normal)*new_normal
            np.testing.assert_allclose(new_tangent, self.adapter.Q @ old_tangent, atol=1e-15)

    def test_registered_plane_and_current_nominal_normal_are_distinct(self):
        from rm27_asm2.contact_environment import PlatformSpec
        np = self.np
        nav = self.adapter.verified_json(
            ".agents/runs/asm2-terminal/navigation-entry-evidence/states.json")
        registered = self.adapter.Q @ np.asarray(nav["target"]["normal"])
        nominal = PlatformSpec.m2_inclined_27p5().normal_world
        difference_deg = float(np.rad2deg(np.arccos(np.clip(registered @ nominal, -1., 1.))))
        self.assertFalse(np.allclose(registered, nominal, atol=1e-12, rtol=0))
        self.assertAlmostEqual(difference_deg, .0021840856552331565, places=9)

    def test_portable_actor_matches_exact_original_torch_actor_without_optimizer(self):
        import ast
        import math
        import torch
        from torch import nn
        np = self.np
        torch.set_num_threads(1)
        source = self.adapter.verified_path("simpleflight_lab/ppo.py")
        tree = ast.parse(source.read_text())
        nodes = [node for node in tree.body if (
            isinstance(node, ast.FunctionDef) and node.name in {"network", "log_prob"}) or (
            isinstance(node, ast.ClassDef) and node.name == "Actor")]
        namespace = dict(torch=torch, nn=nn, math=math, ACTION_DIM=4)
        exec(compile(ast.Module(body=nodes, type_ignores=[]), str(source), "exec"), namespace)
        selections = self.adapter.verified_json(
            ".agents/runs/asm2-terminal/resumable-comparison/final-selection.json")["selections"]
        states = np.asarray([row["state"] for row in self.records])
        for name, selection_name in (("phase4", "phase4"), ("fixed_a", "A")):
            portable = self.adapter.load_legacy_policy(name)
            saved = torch.load(self.adapter.verified_path(selections[selection_name]["checkpoint"]),
                               map_location="cpu", weights_only=True)
            actor = namespace["Actor"](45)
            actor.load_state_dict(saved["actor"], strict=True)
            actor.eval()
            features = np.stack([portable.observation(state) for state in states])
            with torch.no_grad():
                expected = actor(torch.from_numpy(features)).numpy()
            actual = self.adapter.original_native_actor().mean(features, portable.layers)
            np.testing.assert_allclose(actual, expected, atol=2e-5, rtol=2e-5)
            self.assertEqual(len(portable.checkpoint_sha), 64)

    def test_fixed_a_all_archived_control_commands_match(self):
        np = self.np
        policy = self.adapter.load_legacy_policy("fixed_a")
        checked = 0
        largest_error = 0.
        for record in self.records:
            path = self.adapter.verified_path(
                f".agents/runs/asm2-terminal/r5/cases/{record['id']}/physics.npz")
            with np.load(path, allow_pickle=False) as archive:
                states = archive["states"]
                times = archive["sample_times_s"]
                control_times = archive["control_times_s"]
                recorded = archive["ctbr_N_rad_s"]
                dt = float(archive["dt"])
            indices = np.rint(control_times/dt).astype(int)
            np.testing.assert_allclose(times[indices], control_times, atol=1e-12, rtol=0)
            actual = np.stack([policy.command(state) for state in states[indices]])
            np.testing.assert_allclose(actual, recorded, atol=1e-6, rtol=1e-6)
            checked += len(recorded)
            largest_error = max(largest_error, float(np.max(np.abs(actual-recorded))))
        print(f"Fixed A archived commands: {checked}; max absolute error {largest_error:.9g}", flush=True)
        self.assertGreater(checked, 200)

    def test_historical_previous_command_matches_saved_actuator_targets(self):
        from rm27_asm2.flight import load_profile, allocate_ctbr
        np = self.np
        path = SCRIPT.with_name("run_comparison.py")
        spec = importlib.util.spec_from_file_location("carryover_previous_command_test", path)
        runner = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(runner)
        profile = load_profile()
        # +/-2 is the old Actor output map, not the pinned inner-loop allocator limit.
        self.assertEqual(profile.native_rate_limit_rad_s, 20.)
        for case, frame in (("dev_center", 725), ("dev_fast", 816), ("dev_near_slow", 702),
                            ("stationary_0", 330), ("stationary_2", 346)):
            command = runner.previous_source_command(f"{case}:{frame}", 4*profile.max_rotor_thrust_N)
            source = self.adapter.verified_path(f".agents/runs/asm2-handover/phase3-v1/{case}.npz")
            with np.load(source, allow_pickle=False) as archive:
                expected = archive["ctbr_N_rad_s"][frame-1, 0]
                np.testing.assert_array_equal(command, expected)
                targets, _ = allocate_ctbr(profile, command[None],
                                           archive["states"][frame-1, 0, 10:13][None])
                np.testing.assert_allclose(targets[0], archive["motor_target_N"][frame, 0],
                                           atol=1e-12, rtol=0)


class CarryoverBudgetTests(unittest.TestCase):
    @staticmethod
    def load_runner(output):
        runner_path = SCRIPT.with_name("run_comparison.py")
        spec = importlib.util.spec_from_file_location("carryover_runner_budget_test", runner_path)
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
        module.OUT = output
        (output / "run_manifest.json").write_text(json.dumps(
            dict(max_native_attempts=2, simulation_wall_limit_s=10)))
        return module

    def test_started_attempts_are_charged_and_duplicates_cannot_retry(self):
        from unittest import mock
        with tempfile.TemporaryDirectory() as directory:
            output = Path(directory)
            runner = self.load_runner(output)
            with mock.patch.object(runner.time, "time", return_value=100.):
                self.assertEqual(runner.reserve({"trial_id": "first"}), 110.)
                with self.assertRaisesRegex(RuntimeError, "Duplicate"):
                    runner.reserve({"trial_id": "first"})
                runner.reserve({"trial_id": "second"})
                with self.assertRaisesRegex(RuntimeError, "budget exhausted"):
                    runner.reserve({"trial_id": "third"})
            rows = [json.loads(line) for line in (output / "ledger.jsonl").read_text().splitlines()]
            self.assertEqual([row["trial_id"] for row in rows], ["first", "second"])

    def test_wall_deadline_is_anchored_to_first_attempt_and_not_extended(self):
        from unittest import mock
        with tempfile.TemporaryDirectory() as directory:
            output = Path(directory)
            runner = self.load_runner(output)
            with mock.patch.object(runner.time, "time", return_value=100.):
                self.assertEqual(runner.reserve({"trial_id": "first"}), 110.)
            with mock.patch.object(runner.time, "time", return_value=110.):
                with self.assertRaisesRegex(RuntimeError, "wall-clock exhausted"):
                    runner.reserve({"trial_id": "second"})
            self.assertEqual(len((output / "ledger.jsonl").read_text().splitlines()), 1)


if __name__ == "__main__":
    unittest.main()
