"""R-M3 source, supervisor and fixed-handover replay contracts."""
from __future__ import annotations

import json
from pathlib import Path
import tempfile
import unittest

import numpy as np

from rm27_asm2.asset import ROOT
from rm27_asm2.rm3_handover import (
    RUN, SourceInventory, RecoverySupervisor, contact_clearance_m,
)


class HandoverSourceTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.inventory = SourceInventory()

    def test_registered_source_and_separate_denominators(self):
        self.assertEqual(self.inventory.config["schema"], "rm27_asm2_handover_v1")
        self.assertFalse(self.inventory.config["training_allowed"])
        valid, missing = self.inventory.cases()
        self.assertEqual([case.case_id for case in valid], ["dev_center", "dev_fast", "dev_near_slow"])
        self.assertEqual([row["case_id"] for row in missing], ["stationary_0", "stationary_2"])
        self.assertTrue(all(case.actual_motors_N is not case.held_targets_N for case in valid))
        self.assertTrue(all(case.predecessor_ctbr is not None for case in valid))
        self.assertTrue(all(case.command_apply_time_s <= case.observation_time_s for case in valid))
        self.assertEqual(self.inventory.source_audit["status"], "BLOCKED_MISSING_SOURCE_PACKAGE")

    def test_frame_zero_is_not_allowed_to_use_ctbr_negative_index(self):
        _, missing = self.inventory.cases()
        self.assertTrue(all("frame=0" in row["reason"] for row in missing))

    def test_plane_clearance_is_finite_and_signed(self):
        valid, _ = self.inventory.cases()
        with np.load(ROOT / ".agents/runs/recovery-local-20261130/cad-support.npz") as archive:
            support = archive["vertices_body_m"]
        case = valid[0]
        clearance = contact_clearance_m(case.state13, support, case.plane_center_m, case.plane_normal_world)
        self.assertTrue(np.isfinite(clearance))
        self.assertGreater(clearance, 0.)

    def test_invalid_source_missing_field_is_rejected(self):
        valid, _ = self.inventory.cases()
        case = valid[0]
        with np.load(case.source_npz) as source:
            arrays = {name: source[name] for name in source.files if name != "motor_target_N"}
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "broken.npz"
            np.savez(path, **arrays)
            with self.assertRaises(ValueError):
                self.inventory._load_case(path)


class SupervisorTests(unittest.TestCase):
    def test_start_high_requires_off_on_and_manual_exit_rearms(self):
        supervisor = RecoverySupervisor()
        self.assertEqual(supervisor.update(True), "MANUAL")
        self.assertEqual(supervisor.update(False), "MANUAL")
        self.assertEqual(supervisor.update(True), "RECOVERY_ACTIVE")
        epoch = supervisor.epoch
        supervisor.validate_command(epoch=epoch, command_apply_time_s=1., observation_time_s=1.)
        with self.assertRaises(ValueError):
            supervisor.validate_command(epoch=epoch - 1, command_apply_time_s=1., observation_time_s=1.)
        with self.assertRaises(ValueError):
            supervisor.validate_command(epoch=epoch, command_apply_time_s=2., observation_time_s=1.)
        self.assertEqual(supervisor.update(True, manual_exit=True), "MANUAL_EXIT_REQUESTED")
        self.assertEqual(supervisor.update(True), "MANUAL_EXIT_REQUESTED")
        self.assertEqual(supervisor.update(False), "MANUAL")
        self.assertEqual(supervisor.update(True), "RECOVERY_ACTIVE")

    def test_fault_stop_is_latched(self):
        supervisor = RecoverySupervisor()
        self.assertEqual(supervisor.update(False), "MANUAL")
        self.assertEqual(supervisor.update(True, fault="NONFINITE_STATE"), "FAULT_STOP")
        self.assertEqual(supervisor.update(False), "FAULT_STOP")
        self.assertEqual(supervisor.update(True), "FAULT_STOP")


if __name__ == "__main__":
    unittest.main()
