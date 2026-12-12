"""Real CPU learner with synthetic tokens only; no native plant or physics.

These fixtures verify collector-to-learner accounting and persistence. They are
not trajectories, simulator evidence, qualified contacts, or policy capability.
"""
import copy
from pathlib import Path
from types import SimpleNamespace
import tempfile
import unittest
from unittest.mock import patch

import torch

from simpleflight_lab.ppo import log_prob
from rm27_asm2 import full_task_pilot as pilot
from rm27_asm2.full_task_resets import FixedStageSampler, SCHEMA, SOURCE_IDS, TIMES
from rm27_asm2.recurrent_full_task import HIDDEN, RecurrentCursor, RecurrentPPO, Settings


def same(test, left, right):
    if isinstance(left, torch.Tensor):
        test.assertTrue(torch.equal(left, right))
    elif isinstance(left, dict):
        test.assertEqual(set(left), set(right))
        for key in left:
            same(test, left[key], right[key])
    elif isinstance(left, (tuple, list)):
        test.assertEqual(len(left), len(right))
        for a, b in zip(left, right):
            same(test, a, b)
    else:
        test.assertEqual(left, right)


def synthetic_rollout(learner, *, prefix_count=3, count=6, reset_at=None):
    """Produce explicitly synthetic 49D tokens and exact current-policy LPs."""
    total = prefix_count + count
    rel = torch.linspace(-.2, .3, total * 3).reshape(total, 1, 3)
    velocity = torch.linspace(.1, -.1, total * 3).reshape(total, 1, 3)
    rotation = torch.eye(3).T.flatten().reshape(1, 1, 9).repeat(total, 1, 1)
    rates = velocity * .1
    predecessor = torch.linspace(-.4, .4, total * 4).reshape(total, 1, 4)
    x = torch.cat((rel.repeat(1, 1, 10), velocity, rotation, rates, predecessor), -1)
    starts = torch.zeros(total, 1, dtype=torch.bool)
    starts[0] = True
    if reset_at is not None:
        starts[prefix_count + reset_at] = True
    with torch.no_grad():
        means, _ = learner.actor(x, torch.zeros(1, HIDDEN), starts, torch.ones_like(starts))
        normalized, _ = learner.critic(x, torch.zeros(1, HIDDEN), starts, torch.ones_like(starts))
        values = learner.normalizer.denormalize(normalized).squeeze(-1)
        raw_actions = means + .2 * torch.linspace(-1., 1., total * 4).reshape(total, 1, 4)
        lps = log_prob(raw_actions, means, learner.actor.log_std)
    packets, transitions = [], []
    for i in range(count):
        j = prefix_count + i
        packets.append(dict(observation=x[j, 0].numpy().copy(),
            raw_action=raw_actions[j, 0].numpy().copy(), raw_log_prob=float(lps[j, 0])))
        transitions.append(dict(episode_start=bool(starts[j, 0]),
            terminated=i == count - 1 or (reset_at is not None and i == reset_at - 1),
            truncated=False, value_raw=float(values[j, 0]), next_value_raw=.25,
            accepted=True, substeps=50))
    return x[:prefix_count].clone(), packets, transitions, [float(i - 2) / 10 for i in range(count)]


def synthetic_bank():
    """Sampler-only rows, explicitly not physical reset snapshots."""
    weights = {str(t): 1 / len(TIMES) for t in TIMES}
    return dict(schema=SCHEMA, fixture_kind="SYNTHETIC_CPU_TEST_NOT_PHYSICAL_RESETS",
        rows=[dict(reset_id=f"synthetic/{source}/{t}", source_time_s=t)
              for source in SOURCE_IDS for t in TIMES],
        sampling=dict(stage_time_weights=[dict(weights) for _ in range(3)]))


class FullTaskPilotTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        torch.set_num_threads(1)

    def setUp(self):
        torch.manual_seed(42724)

    def learner(self):
        return RecurrentPPO(Settings(epochs=1, minibatches=1))

    def test_assemble_anchored_prefix_cross_reset_and_logprob_parity(self):
        learner = self.learner()
        prefix, packets, transitions, rewards = synthetic_rollout(learner, reset_at=3)
        batch = pilot.assemble_rollout(learner, prefix, packets, transitions, rewards)
        self.assertEqual(batch.burn_in, 3)
        self.assertEqual(tuple(batch.observations.shape), (9, 1, 49))
        self.assertTrue(torch.equal(batch.observations[:3], prefix))
        self.assertEqual(torch.where(batch.episode_start[:, 0])[0].tolist(), [0, 6])
        with torch.no_grad():
            means = learner._sequence(learner.actor, batch, torch.tensor([0]))
            replayed = log_prob(batch.raw_actions[3:], means, learner.actor.log_std)
        torch.testing.assert_close(replayed, batch.old_log_prob[3:], atol=1e-6, rtol=0)
        broken = copy.deepcopy(packets)
        broken[3]["raw_log_prob"] += .02
        with self.assertRaisesRegex(ValueError, "Stale Actor"):
            pilot.assemble_rollout(learner, prefix, broken, transitions, rewards)
        with self.assertRaisesRegex(ValueError, "Incomplete"):
            pilot.assemble_rollout(learner, prefix, packets[:-1], transitions, rewards)

    def test_assemble_gae_stops_at_reset_and_bootstraps_only_truncation(self):
        learner = RecurrentPPO(Settings(gamma=.9, gae_lambda=.8, epochs=1, minibatches=1))
        prefix, packets, transitions, _ = synthetic_rollout(learner, prefix_count=0, count=4, reset_at=2)
        values, next_values, rewards = [.5, .8, 1., 2.], [.8, 9., 2., 5.], [1., 2., 100., 4.]
        for row, v, nv in zip(transitions, values, next_values):
            row.update(value_raw=v, next_value_raw=nv)
        terminal = pilot.assemble_rollout(learner, prefix, packets, transitions, rewards)
        self.assertAlmostEqual(float(terminal.advantages[1, 0]), 1.2, places=5)
        self.assertAlmostEqual(float(terminal.advantages[0, 0]), .5 + .9 * .8 + .72 * 1.2, places=5)
        transitions[1].update(terminated=False, truncated=True)
        truncated = pilot.assemble_rollout(learner, prefix, packets, transitions, rewards)
        self.assertAlmostEqual(float(truncated.advantages[1, 0]), 2 + .9 * 9 - .8, places=5)
        self.assertAlmostEqual(float(truncated.advantages[0, 0]), .5 + .9 * .8 + .72 * 9.3, places=5)
        self.assertTrue(torch.equal(terminal.advantages[2:], truncated.advantages[2:]))
        torch.testing.assert_close(terminal.returns_raw, terminal.advantages + torch.tensor(values)[:, None])

    def test_budget_charges_rejected_zero_physics_decision_and_hard_caps(self):
        with tempfile.TemporaryDirectory() as d, patch.object(pilot, "CAP", 2), patch.object(pilot, "EVAL_CAP", 2):
            ledger = pilot.Ledger(Path(d) / "ledger.json", create=True)
            learner = self.learner()
            args = synthetic_rollout(learner, prefix_count=0, count=2)
            args[2][1].update(accepted=False, substeps=0)
            args[3][1] = -12.
            for _ in args[1]:
                ledger.charge_decision()  # Charges precede acceptance, including rejection.
            batch = pilot.assemble_rollout(learner, *args)
            self.assertEqual(batch.valid[batch.burn_in:].sum().item(), 2)
            self.assertEqual(float(batch.returns_raw[-1, 0]), -12.)
            ledger.trained(2)
            self.assertEqual(ledger.data["consumed"], 2)
            self.assertEqual(ledger.data["trained"], 2)
            with self.assertRaisesRegex(RuntimeError, "exhausted"):
                ledger.charge_decision()
            for label in ("synthetic/eval/one", "synthetic/eval/two"):
                ledger.charge_evaluation(label)
            with self.assertRaisesRegex(RuntimeError, "exhausted"):
                ledger.charge_evaluation("synthetic/eval/three")
            restored = pilot.Ledger(ledger.path)
            self.assertEqual(restored.data, ledger.data)
            self.assertEqual(restored.data["native_evaluations"], 2)

    def test_full_checkpoint_restores_nonzero_adam_normalizer_rng_and_sampler(self):
        with tempfile.TemporaryDirectory() as d, patch.object(pilot, "OUT", Path(d)):
            (Path(d) / "freeze.json").write_text('{"fixture_kind":"SYNTHETIC_CPU_TEST"}\n')
            learner = self.learner()
            batch = pilot.assemble_rollout(learner, *synthetic_rollout(learner))
            learner.update(batch)
            cursor = RecurrentCursor(torch.zeros(1, HIDDEN), torch.zeros(1, HIDDEN),
                torch.tensor([[1.39302, .1, -.2, .3]]), batch.observations[:4].clone(),
                "synthetic-cpu-test", "synthetic-epoch", 7, 4)
            learner.refresh_cursor(cursor)
            self.assertTrue(learner.actor_opt.state and learner.critic_opt.state)
            sampler = FixedStageSampler(synthetic_bank())
            sampler.sample(0); sampler.sample(4)
            ledger = pilot.Ledger(Path(d) / "ledger.json", create=True)
            for _ in range(6): ledger.charge_decision()
            ledger.trained(6)
            episode = SimpleNamespace(stream=SimpleNamespace(cursor=cursor))
            path = pilot.save_checkpoint(learner, sampler, episode, ledger, "synthetic-checkpoint")
            saved = torch.load(path, map_location="cpu", weights_only=True)
            same(self, saved, torch.load(Path(d) / "checkpoints/latest.pt", map_location="cpu", weights_only=True))
            self.assertEqual(saved["consumed"], 6)
            self.assertEqual(saved["trained"], 6)
            self.assertEqual(saved["freeze_sha256"], pilot.digest(Path(d) / "freeze.json"))
            expected_ids = [sampler.sample(i)["reset_id"] for i in range(6, 11)]
            expected_rng = torch.rand(5)
            continuation = pilot.assemble_rollout(learner, *synthetic_rollout(learner))
            expected_metrics = learner.update(continuation)
            learner.refresh_cursor(cursor)
            expected = learner.snapshot(cursor)
            other = self.learner()
            restored_cursor = other.restore(saved["learner"])
            same(self, saved["learner"], other.snapshot(restored_cursor))
            restored_sampler = FixedStageSampler(synthetic_bank())
            restored_sampler.load_state_dict(saved["sampler"])
            self.assertEqual([restored_sampler.sample(i)["reset_id"] for i in range(6, 11)], expected_ids)
            self.assertTrue(torch.equal(torch.rand(5), expected_rng))
            metrics = other.update(continuation)
            other.refresh_cursor(restored_cursor)
            self.assertTrue(torch.equal(metrics, expected_metrics))
            same(self, expected, other.snapshot(restored_cursor))

    def test_resume_reconciliation_is_idempotent_and_rejects_counter_rollback(self):
        with tempfile.TemporaryDirectory() as d:
            ledger = pilot.Ledger(Path(d) / "ledger.json", create=True)
            ledger.data.update(consumed=9, trained=7, abandoned=2)
            pilot.atomic_json(ledger.path, ledger.data)
            checkpoint = dict(consumed=6, trained=4, abandoned=2)
            pilot.reconcile_resume(ledger, checkpoint)
            self.assertEqual(ledger.data["abandoned"], 5)
            self.assertEqual(ledger.data["trained"], 4)
            first = copy.deepcopy(ledger.data)
            pilot.reconcile_resume(ledger, checkpoint)
            self.assertEqual(ledger.data, first)
            self.assertEqual(pilot.read(ledger.path), first)
            with self.assertRaises(ValueError):
                pilot.reconcile_resume(ledger, dict(consumed=10, trained=4, abandoned=2))

    def test_rollout_size_does_not_skip_fixed_cadence_after_abandoned_suffix(self):
        for consumed, size in ((0, 64), (32760, 8), (32768, 64), (65530, 6), (98300, 4)):
            with self.subTest(consumed=consumed):
                self.assertEqual(pilot.rollout_size(consumed), size)

    def test_signed_recontact_and_loaded_recontact_are_independent(self):
        events=[dict(tick=tick,records=[dict(distance_m=distance,normal_force_N=force)])
                for tick,distance,force in ((1,-.001,2.),(2,-.001,0.),(3,.001,0.),
                                            (4,-.001,0.),(5,-.001,1.),(6,-.001,1.))]
        result=pilot.recontact_summary(events)
        self.assertEqual(result["signed_run_start_ticks"],[1,4])
        self.assertEqual(result["loaded_run_start_ticks"],[1,5])
        self.assertTrue(result["signed_recontact"] and result["loaded_recontact"])
        self.assertFalse(pilot.recontact_summary([])["loaded_recontact"])

    def test_cached_report_rejects_other_checkpoint_reset_or_aggregate(self):
        with tempfile.TemporaryDirectory() as directory, patch.object(pilot,"ROOT",Path(directory)):
            root=Path(directory); checkpoint=root/"checkpoint.pt"; checkpoint.write_bytes(b"synthetic checkpoint identity")
            cfg=pilot.RunConfiguration(output=root,evaluation_times=(0.,.595),reuse_initial_nominal=False)
            rows=[dict(source_id=source,source_time_s=t,reset_id=f"{source}/{t}")
                  for t in cfg.evaluation_times for source in SOURCE_IDS]
            cases={("normal/" if row["source_time_s"]==0. else "late/")+row["source_id"]:
                dict(checkpoint_sha256=pilot.digest(checkpoint),checkpoint_frames=32768,
                    reset_id=row["reset_id"],source_id=row["source_id"],source_time_s=row["source_time_s"],safe_full_task="FAIL")
                for row in rows}
            report=dict(checkpoint="checkpoint.pt",checkpoint_sha256=pilot.digest(checkpoint),frames=32768,
                episodes=14,cases=cases,full_task_successes=0,successful_sources=[],limited_development_gate=False)
            pilot.validate_evaluation_report(report,checkpoint,dict(rows=rows),32768,cfg)
            broken=copy.deepcopy(report); broken["checkpoint_sha256"]="other arm"
            with self.assertRaisesRegex(ValueError,"identity mismatch"):
                pilot.validate_evaluation_report(broken,checkpoint,dict(rows=rows),32768,cfg)
            broken=copy.deepcopy(report); broken["cases"]["late/nominal"]["reset_id"]="wrong reset"
            with self.assertRaisesRegex(ValueError,"identity mismatch"):
                pilot.validate_evaluation_report(broken,checkpoint,dict(rows=rows),32768,cfg)
            broken=copy.deepcopy(report); broken["full_task_successes"]=7
            with self.assertRaisesRegex(ValueError,"aggregate"):
                pilot.validate_evaluation_report(broken,checkpoint,dict(rows=rows),32768,cfg)

    def test_interrupted_latest_to_assessment_checkpoint_is_recovered_without_update(self):
        with tempfile.TemporaryDirectory() as directory:
            root=Path(directory); (root/"checkpoints").mkdir()
            (root/"freeze.json").write_text('{"fixture":"synthetic"}')
            state=dict(consumed=32768,trained=32768,abandoned=0,freeze_sha256=pilot.digest(root/"freeze.json"))
            torch.save(state,root/"checkpoints/latest.pt")
            target=pilot.recover_assessment_checkpoint(root,32768,state)
            self.assertEqual(pilot.digest(target),pilot.digest(root/"checkpoints/latest.pt"))
            with self.assertRaisesRegex(ValueError,"different checkpoint boundary"):
                pilot.recover_assessment_checkpoint(root,65536,state)


if __name__ == "__main__":
    unittest.main()
