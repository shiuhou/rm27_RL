"""Configuration/provenance/authorization boundaries, zero environment execution."""
import copy
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

from rm27_asm2 import full_task_recovery_experiment as experiment
from rm27_asm2 import full_task_pilot as pilot
from rm27_asm2.full_task_resets import SCHEMA, SOURCE_IDS


class RecoveryExperimentTests(unittest.TestCase):
    def fixture(self, root):
        """Synthetic file identities only; no physical reset or success evidence."""
        root = Path(root)
        bank = dict(schema=SCHEMA, source_pins={}, fixture_kind="SYNTHETIC_TEST_NOT_A_RESET_BANK")
        pilot.once(root/"bank.json", bank)
        pilot.once(root/"input.json", dict(fixture="SYNTHETIC_TEST"))
        pins = {"input.json":pilot.digest(root/"input.json")}
        study = dict(specification={"reset_bank":"bank.json"}, source_pins=pins,
            runs={arm:{"output":arm} for arm in ("baseline","candidate")})
        pilot.once(root/"study.json", study)
        for arm in study["runs"]:
            pilot.once(root/arm/"reset-bank.json",bank)
            pilot.once(root/arm/"freeze.json",dict(study_sha256=pilot.digest(root/"study.json"),
                run_configuration=study["runs"][arm], source_pins=pins))
        return study

    def test_only_recovery_shape_changes_between_registered_arms(self):
        spec = experiment.load_configuration()
        runs = {arm:pilot.configuration_record(experiment.run_configuration(spec,arm))
                for arm in spec["arms"]}
        differences = [k for k in runs["baseline"] if runs["baseline"][k] != runs["candidate"][k]]
        self.assertEqual(differences, ["output","recovery_profile"])
        self.assertEqual(runs["candidate"]["evaluation_times"],[0.,.595])
        self.assertFalse(runs["candidate"]["reuse_initial_nominal"])
        self.assertEqual(2*runs["candidate"]["eval_cap"],112)
        self.assertEqual(spec["seed"],42724)

    def test_approach_study_only_changes_approach_reward_and_rejects_other_coefficients(self):
        from rm27_asm2.asset import ROOT
        spec=experiment.load_configuration(ROOT/'configs/rm27_asm2_full_task_approach.json')
        a=experiment.run_configuration(spec,'baseline');b=experiment.run_configuration(spec,'candidate')
        self.assertEqual(a.recovery_profile,b.recovery_profile)
        self.assertEqual(a.approach_profile,'disabled');self.assertEqual(b.approach_profile,'joint_potential_v1')
        left,right=pilot.configuration_record(a),pilot.configuration_record(b)
        differences=sorted(k for k in left.keys()|right.keys() if left.get(k)!=right.get(k))
        self.assertEqual(differences,['approach_profile','output'])
        with tempfile.TemporaryDirectory() as directory:
            path=Path(directory)/'config.json'
            for change in ('amplitude','gamma','alignment_scale_deg'):
                bad=copy.deepcopy(spec);bad['approach_candidate'][change]*=2
                pilot.atomic_json(path,bad)
                with self.assertRaisesRegex(ValueError,'Unregistered'):experiment.load_configuration(path)

    def test_config_rejects_coefficient_or_curriculum_budget_sweep(self):
        original=experiment.load_configuration()
        with tempfile.TemporaryDirectory() as directory:
            path=Path(directory)/"config.json"
            for replacement in (dict(transitions_per_arm=196608),dict(seed=7),
                                dict(evaluation_source_times_s=[.595])):
                pilot.atomic_json(path, original | replacement)
                with self.assertRaisesRegex(ValueError,"Unregistered"):
                    experiment.load_configuration(path)
            bad=copy.deepcopy(original)
            bad["recovery_candidate"]["parameters"]["tilt_per_rad"]=30.
            pilot.atomic_json(path,bad)
            with self.assertRaisesRegex(ValueError,"Unregistered"):
                experiment.load_configuration(path)

    def test_balanced_approach_registration_keeps_only_reward_profile_difference(self):
        from rm27_asm2.asset import ROOT
        from rm27_asm2.full_task_approach_v2 import get_parameters
        spec = experiment.load_configuration(ROOT/"configs/rm27_asm2_full_task_approach_v2.json")
        self.assertEqual(spec["approach_candidate"], get_parameters())
        runs = {arm:pilot.configuration_record(experiment.run_configuration(spec, arm))
                for arm in spec["arms"]}
        left, right = runs["baseline"], runs["candidate"]
        differences = sorted(k for k in left.keys() | right.keys() if left.get(k) != right.get(k))
        self.assertEqual(differences, ["approach_profile", "output"])
        self.assertEqual(right["approach_profile"], "balanced_potential_v2")
        self.assertEqual(right["recovery_profile"], "baseline")
        old = experiment.load_configuration(ROOT/"configs/rm27_asm2_full_task_approach.json")
        for key in ("initialization", "reset_bank", "seed", "transitions_per_arm", "checkpoints",
                    "native_evaluations_per_arm", "evaluation_source_times_s", "evaluation_sources",
                    "evaluation_action_semantics", "ppo", "reset_semantics", "acceptance"):
            self.assertEqual(spec[key], old[key], key)
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory)/"config.json"
            for replacement in (dict(amplitude=spec["approach_candidate"]["amplitude"]*2),
                                dict(gamma=.9)):
                bad = copy.deepcopy(spec)
                bad["approach_candidate"].update(replacement)
                pilot.atomic_json(path, bad)
                with self.assertRaisesRegex(ValueError, "Unregistered"):
                    experiment.load_configuration(path)
            bad = copy.deepcopy(spec)
            bad["arms"]["candidate"]["approach_profile"] = "not_a_registered_profile"
            pilot.atomic_json(path, bad)
            with self.assertRaisesRegex(ValueError, "Unregistered"):
                experiment.load_configuration(path)

    def test_old_approach_configuration_does_not_read_v2_calibration(self):
        from rm27_asm2.asset import ROOT
        with patch("rm27_asm2.full_task_approach_v2.get_parameters",
                   side_effect=AssertionError("Old profile read new calibration")):
            old = experiment.load_configuration(ROOT/"configs/rm27_asm2_full_task_approach.json")
            recovery = experiment.load_configuration()
        self.assertEqual(old["arms"]["candidate"]["approach_profile"], "joint_potential_v1")
        self.assertEqual(recovery["arms"]["candidate"]["recovery_profile"], "reflex_continuous_v1")

    def test_balanced_prepare_pins_calibration_and_requires_its_test_identity(self):
        from rm27_asm2.asset import ROOT
        config = ROOT/"configs/rm27_asm2_full_task_approach_v2.json"
        scales = "configs/rm27_asm2_approach_scales_v2.json"
        module = "src/rm27_asm2/full_task_approach_v2.py"
        with tempfile.TemporaryDirectory(prefix="test-approach-v2-", dir=ROOT/".agents/runs") as directory:
            output = Path(directory)
            with patch("rm27_asm2.entry_feasibility.NativeBranch") as native:
                study = experiment.prepare(config, output=output)
                self.assertEqual(study["only_learning_difference"], ["approach_profile"])
                self.assertEqual(study["approach_parameters"], study["specification"]["approach_candidate"])
                for path in (scales, module):
                    self.assertEqual(study["source_pins"][path], pilot.digest(ROOT/path))
                self.assertEqual(experiment.verify_study(output), study)
                original_digest = experiment.digest
                def changed_digest(path):
                    return "changed-calibration" if Path(path) == ROOT/scales else original_digest(path)
                with patch.object(experiment, "digest", side_effect=changed_digest):
                    with self.assertRaisesRegex(ValueError, "source changed.*approach_scales_v2"):
                        experiment.verify_study(output)
                required = list(experiment.IMPLEMENTATION) + experiment.approach_registration("balanced_potential_v2")[1]
                receipt = dict(status="PASS", implementation_sha256={path:pilot.digest(ROOT/path)
                    for path in required if path != scales})
                pilot.once(output/"tests.json", receipt)
                with patch.object(experiment, "verify_runtime") as runtime:
                    with self.assertRaisesRegex(ValueError, "does not cover.*approach_scales_v2"):
                        experiment.preflight(output, output/"tests.json")
                    runtime.assert_not_called()
                native.assert_not_called()
                self.assertFalse((output/"authorization.json").exists())
                self.assertFalse((output/"baseline/ledger.json").exists())

    def test_new_source_content_or_reset_change_is_rejected(self):
        with tempfile.TemporaryDirectory() as directory:
            root=Path(directory); self.fixture(root)
            with patch.object(experiment,"ROOT",root):
                experiment.verify_study(root)
                pilot.atomic_json(root/"input.json",dict(fixture="CHANGED"))
                with self.assertRaisesRegex(ValueError,"source changed"):
                    experiment.verify_study(root)
        with tempfile.TemporaryDirectory() as directory:
            root=Path(directory); self.fixture(root)
            with patch.object(experiment,"ROOT",root):
                pilot.atomic_json(root/"candidate/reset-bank.json",dict(schema=SCHEMA,source_pins={},changed=True))
                with self.assertRaisesRegex(ValueError,"reset distribution"):
                    experiment.verify_study(root)

    def test_missing_new_authorization_cannot_reach_native_constructor(self):
        with tempfile.TemporaryDirectory() as directory:
            root=Path(directory); self.fixture(root)
            with patch.object(experiment,"ROOT",root), patch("rm27_asm2.entry_feasibility.NativeBranch") as native:
                with self.assertRaises(FileNotFoundError):
                    experiment.run(root,"candidate")
                native.assert_not_called()
                self.assertFalse((root/"candidate/ledger.json").exists())

    def test_old_or_wrong_budget_and_unbound_approval_are_refused(self):
        with tempfile.TemporaryDirectory() as directory:
            root=Path(directory); study=self.fixture(root)
            authorization=dict(status="APPROVED",study_sha256=pilot.digest(root/"study.json"),
                approved_training_transitions_total=196608,approved_training_transitions_per_arm=98304,
                approved_native_evaluations_total=112,approved_native_evaluations_per_arm=56,
                replay_rollouts=0,approval_reference="SYNTHETIC_TEST_NOT_ACTUAL_APPROVAL")
            for change in (dict(approved_native_evaluations_total=14),dict(study_sha256="historical"),
                           dict(approval_reference=""),dict(approved_training_transitions_total=393216)):
                pilot.atomic_json(root/"authorization.json",authorization|change)
                with self.assertRaisesRegex(ValueError,"authorization"):
                    experiment.require_authorization(root,study)
            pilot.atomic_json(root/"authorization.json",authorization)
            pilot.once(root/"validation.json",dict(status="PASS",fixture=True))
            pilot.once(root/"preflight.json",dict(status="PASS",study_sha256=authorization["study_sha256"],
                validation_receipt="validation.json",validation_sha256=pilot.digest(root/"validation.json")))
            with patch.object(experiment,"ROOT",root):
                self.assertEqual(experiment.require_authorization(root,study),authorization)
                pilot.atomic_json(root/"validation.json",dict(status="FAIL",fixture=True))
                with self.assertRaisesRegex(ValueError,"test receipt changed"):
                    experiment.require_authorization(root,study)

    def test_normal_and_late_counts_do_not_pool_into_independent_success(self):
        cases={}
        for suite in ("normal","late"):
            for i,source in enumerate(SOURCE_IDS):
                qualified=suite=="late"
                cases[suite+"/"+source]=dict(contact=dict(qualified=qualified),
                    recovery=dict(recovery="PASS" if qualified and i<3 else "FAIL"),
                    safe_full_task="PASS" if qualified and i<3 else "FAIL",
                    recontact=dict(signed_recontact=i==3,loaded_recontact=i==4),
                    body_loaded_points=0 if i<3 else 4,hard_failure=None if i<3 else "EXIT")
        normal=experiment.suite_counts(cases,"normal")
        late=experiment.suite_counts(cases,"late")
        self.assertEqual((normal["evaluated"],normal["clean_full_task"]),(7,0))
        self.assertEqual((late["evaluated"],late["clean_full_task"]),(7,3))
        self.assertEqual(late["qualified_then_recovered"],3)


if __name__ == "__main__": unittest.main()
