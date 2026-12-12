"""Regression for moving ValueNorm coordinates, no simulation."""
import copy
import tempfile
from pathlib import Path
import unittest
from types import SimpleNamespace
from unittest.mock import patch

import torch
from torch.nn import functional as F

from rm27_asm2.recurrent_full_task import RecurrentPPO, Settings
from rm27_asm2.recurrent_value_clip import CollectionValueClipPPO
from rm27_asm2.value_clip_experiment import verify_checkpoint_identity, validate_resume
from rm27_asm2.asset import digest
from tests.test_asm2_recurrent_full_task import fixture, cursor, same


class ValueClipTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        torch.set_num_threads(1)

    def pair(self):
        torch.manual_seed(42724)
        baseline = RecurrentPPO(Settings(epochs=1, minibatches=1))
        candidate = CollectionValueClipPPO(baseline.settings)
        candidate.restore(baseline.snapshot(cursor()))
        return baseline, candidate

    def capture_first_losses(self, learner, batch):
        actual = F.huber_loss
        calls = []
        def capture(prediction, target, **kwargs):
            calls.append((prediction.detach().clone(), target.detach().clone()))
            return actual(prediction, target, **kwargs)
        with patch("torch.nn.functional.huber_loss", side_effect=capture):
            learner.update(batch)
        return calls

    def test_scale_shift_does_not_clip_an_unchanged_head(self):
        baseline, candidate = self.pair()
        batch = fixture(baseline, padding=True)
        batch.returns_raw += 10.  # Large mean change makes the old error observable.
        rng = torch.get_rng_state()
        old = self.capture_first_losses(baseline, batch)
        torch.set_rng_state(rng)
        new = self.capture_first_losses(candidate, batch)
        self.assertGreater(float((old[0][0]-old[1][0]).abs().max()), .1)
        torch.testing.assert_close(new[0][0], new[1][0], atol=1e-6, rtol=0)
        self.assertEqual(candidate.clip_diagnostics["initial_outside_clip"], 0)
        self.assertLess(candidate.clip_diagnostics["initial_max_head_offset"], 1e-6)
        # Both versions use the same new target units and the same Actor update.
        torch.testing.assert_close(old[0][1], new[0][1], atol=0, rtol=0)
        same(self, baseline.actor.state_dict(), candidate.actor.state_dict())
        same(self, baseline.normalizer.state_dict(), candidate.normalizer.state_dict())
        mask = batch.valid[batch.burn_in:]
        expected_mean = batch.returns_raw[batch.burn_in:][mask].mean()
        self.assertAlmostEqual(float(candidate.normalizer.running_mean_var()[0]), float(expected_mean), places=5)
        self.assertAlmostEqual(float(candidate.normalizer.debiasing_term), .005, places=7)

    def test_fixed_statistics_preserve_original_update(self):
        baseline, candidate = self.pair()
        batch = fixture(baseline, padding=True)
        rng = torch.get_rng_state()
        with patch.object(baseline.normalizer, "update"):
            old = baseline.update(batch)
        torch.set_rng_state(rng)
        with patch.object(candidate.normalizer, "update"):
            new = candidate.update(batch)
        same(self, old, new)
        same(self, baseline.snapshot(cursor()), candidate.snapshot(cursor()))

    def test_candidate_checkpoint_resumes_same_update(self):
        _, candidate = self.pair()
        candidate.update(fixture(candidate))
        state = candidate.snapshot(cursor())
        batch = fixture(candidate)
        expected = candidate.update(batch)
        continued = CollectionValueClipPPO(candidate.settings)
        continued.restore(state)
        actual = continued.update(batch)
        same(self, expected, actual)
        same(self, candidate.snapshot(cursor()), continued.snapshot(cursor()))
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            freeze = root/"freeze.json"
            freeze.write_text('{"variant":"candidate"}')
            record = {"freeze_sha256": digest(freeze)}
            verify_checkpoint_identity(record, root)
            freeze.write_text('{"variant":"baseline"}')
            with self.assertRaises(ValueError):
                verify_checkpoint_identity(record, root)

    def test_stale_normalizer_is_rejected(self):
        _, candidate = self.pair()
        batch = fixture(candidate)
        candidate.normalizer.update(torch.tensor([[5.], [8.]]))
        with self.assertRaisesRegex(ValueError, "fresh collected Critic"):
            candidate.update(batch)

    def test_resume_cannot_bypass_pilot_or_budget(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            (root/"freeze.json").write_text('{}')
            (root/"initial-rollout-comparison.json").write_text('{"status":"PASS"}')
            (root/"pilot-decision.json").write_text('{"expand":false}')
            state = dict(freeze_sha256=digest(root/"freeze.json"), consumed=2048,
                         trained=2048, abandoned=0)
            progress = dict(frames=2048, training_wall_seconds=200.)
            ledger = SimpleNamespace(data=dict(consumed=2048))
            spec = dict(pilot_decisions=2048, max_training_seconds=10800)
            with self.assertRaisesRegex(ValueError, "expansion declined"):
                validate_resume(state, progress, ledger, root, spec)
            (root/"pilot-decision.json").write_text('{"expand":true}')
            validate_resume(state, progress, ledger, root, spec)
            with self.assertRaisesRegex(ValueError, "budget exhausted"):
                validate_resume(state, progress | {"training_wall_seconds":10800}, ledger, root, spec)
            with self.assertRaisesRegex(ValueError, "Uncommitted"):
                validate_resume(state | {"trained":1984}, progress, ledger, root, spec)


if __name__ == "__main__":
    unittest.main()
