"""Production call-chain exercised with an archive iterator, NEVER new dynamics.

Actor tensor outputs cannot cause these stored states. These batches are only
unit-test tensors and are neither research PPO transitions nor policy evidence.
"""
import copy
import json
import os
from types import SimpleNamespace
import unittest
from unittest.mock import patch

import numpy as np
import torch

from rm27_asm2.asset import ROOT
from rm27_asm2 import full_task_pilot as pilot
from rm27_asm2.full_task_reward import consume_transition
from rm27_asm2.recurrent_full_task import RecurrentPPO
from test_asm2_native_full_task import SavedView
from test_asm2_full_task_pilot import same


class LearningCandidateIntegrationTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        torch.set_num_threads(1)
        cls.bank = pilot.read(pilot.OUT/'reset-bank.json')

    def collect_fixture(self, profile, device='cpu', *, approach='disabled', source_time=.595):
        torch.manual_seed(42724)
        learner = RecurrentPPO(device=device)
        p = SavedView()
        row = next(r for r in self.bank['rows'] if r['source_id']=='nominal' and r['source_time_s']==source_time)

        def restore(snapshot):
            # Set an ARRAY CURSOR, not MuJoCo state. No integration function runs.
            p.tick = snapshot['tick']
            p.data.time = float(p.a['time_s'][p.tick])
            p.data.ctrl = p.a['motor_targets_N'][p.tick].copy()
            np.testing.assert_array_equal(p.state(), snapshot['state13'])
            np.testing.assert_array_equal(p.integration(), snapshot['integration'])

        branch = SimpleNamespace(plant=p, integration=p.integration, restore=restore)
        episode, reward = pilot.create_episode(branch, learner, row, sample=True,
            episode_id='ARCHIVE_ARRAY_UNIT_TEST', recovery_profile=profile, approach_profile=approach)
        episode.evidence_kind = 'ARCHIVE_ITERATION_NOT_POLICY_DYNAMICS'
        prefix = episode.stream.cursor.history.detach().clone()
        packets, transitions, rewards, records = [], [], [], []
        for _ in range(64):
            block = episode.collect(1)
            result = consume_transition(episode, len(episode.transitions)-1, reward)
            packets.append(copy.deepcopy(episode.requests[-1]))
            transitions.append(copy.deepcopy(block[0])); rewards.append(result['reward']); records.append(result)
        return learner, episode, reward, prefix, packets, transitions, rewards, records

    def test_current_reward_flows_through_collector_gae_return_and_real_tensor_update(self):
        self.exercise_chain('cpu')

    @unittest.skipUnless(os.environ.get('RM27_CUDA_TENSOR_TEST') == '1' and torch.cuda.is_available(),
                         'Explicit CUDA tensor-only opt-in required')
    def test_cuda_collector_reward_gae_and_tensor_update(self):
        self.exercise_chain('cuda')

    def exercise_chain(self, device):
        with patch('rm27_asm2.entry_feasibility.NativeBranch', side_effect=AssertionError('NO_SIMULATOR')):
            old = self.collect_fixture('baseline', device)
            new = self.collect_fixture('reflex_continuous_v1', device)
        a, b = old[0], new[0]
        np.testing.assert_array_equal(old[1].states, new[1].states)
        for before, after in zip(old[4], new[4]):
            for key in ('observation','raw_action','command','raw_log_prob'):
                np.testing.assert_array_equal(before[key], after[key])
        self.assertEqual(sum(r['components']['qualified_once'] for r in new[7]), 4.)
        self.assertEqual(new[7][0]['components']['stabilization_excess'], 0.)
        self.assertLess(new[7][1]['components']['stabilization_excess'], 0.)
        self.assertFalse(new[1].finished)
        self.assertFalse(new[5][-1]['terminated'] or new[5][-1]['truncated'])
        self.assertEqual(new[1].stream.cursor.control_index, 64)
        batch_a = pilot.assemble_rollout(a, *old[3:7])
        batch_b = pilot.assemble_rollout(b, *new[3:7])
        self.assertFalse(torch.equal(batch_a.returns_raw, batch_b.returns_raw))
        self.assertTrue(torch.equal(batch_a.old_values_raw, batch_b.old_values_raw))
        self.assertTrue(torch.equal(batch_a.old_log_prob, batch_b.old_log_prob))
        # Independent hand calculation at collector cut: bootstrap current next V,
        # no false terminal bonus and no reset at first contact.
        last = new[5][-1]
        self.assertAlmostEqual(float(batch_b.returns_raw[-1,0]),
            new[6][-1]+b.settings.gamma*last['next_value_raw'], places=5)
        before = pilot.weights_hash(b.actor)
        rng = torch.get_rng_state().clone()
        cuda_rng = torch.cuda.get_rng_state() if device=='cuda' else None
        metrics_a = a.update(batch_a)
        torch.set_rng_state(rng)
        if cuda_rng is not None: torch.cuda.set_rng_state(cuda_rng)
        metrics_b = b.update(batch_b)
        self.assertTrue(torch.isfinite(metrics_a).all() and torch.isfinite(metrics_b).all())
        self.assertNotEqual(pilot.weights_hash(b.actor), before)
        self.assertNotEqual(pilot.weights_hash(a.actor), pilot.weights_hash(b.actor))
        b.refresh_cursor(new[1].stream.cursor)
        saved = b.snapshot(new[1].stream.cursor)
        restored = RecurrentPPO(device=device); cursor = restored.restore(saved)
        same(self, saved, restored.snapshot(cursor))
        self.assertTrue(b.actor_opt.state and b.critic_opt.state)

    def test_approach_signal_enters_unchanged_actor_gae_and_optimizer_without_input_leakage(self):
        self.exercise_approach_chain('joint_potential_v1')

    def test_balanced_approach_signal_enters_same_learner_and_restores_next_update_exactly(self):
        self.exercise_approach_chain('balanced_potential_v2')

    def exercise_approach_chain(self, profile):
        # Normal-entry saved prefix, so this checks the previously signal-free interval.
        with patch('rm27_asm2.entry_feasibility.NativeBranch', side_effect=AssertionError('NO_SIMULATOR')):
            old=self.collect_fixture('baseline',source_time=0.)
            new=self.collect_fixture('baseline',approach=profile,source_time=0.)
        for before,after in zip(old[4],new[4]):
            for key in ('observation','raw_action','command','raw_log_prob','value_raw'):
                np.testing.assert_array_equal(before[key],after[key])
        self.assertTrue(any(abs(r['components']['approach_potential'])>1e-9 for r in new[7]))
        self.assertTrue(all(r['components']['qualified_once']==0. for r in new[7]))
        a,b=old[0],new[0]
        ba=pilot.assemble_rollout(a,*old[3:7]); bb=pilot.assemble_rollout(b,*new[3:7])
        self.assertTrue(torch.equal(ba.observations,bb.observations))
        self.assertTrue(torch.equal(ba.old_values_raw,bb.old_values_raw))
        self.assertFalse(torch.equal(ba.returns_raw,bb.returns_raw))
        self.assertFalse(torch.equal(ba.advantages,bb.advantages))
        self.assertAlmostEqual(float(bb.returns_raw[-1,0]),new[6][-1]+b.settings.gamma*new[5][-1]['next_value_raw'],places=5)
        normalizer_before=copy.deepcopy(b.normalizer.state_dict())
        rng=torch.get_rng_state().clone()
        ma=a.update(ba);torch.set_rng_state(rng);mb=b.update(bb)
        self.assertTrue(torch.isfinite(ma).all() and torch.isfinite(mb).all())
        self.assertNotEqual(pilot.weights_hash(a.actor),pilot.weights_hash(b.actor))
        self.assertTrue(any(not torch.equal(value,normalizer_before[key])
                            for key,value in b.normalizer.state_dict().items()))
        for optimizer in (b.actor_opt,b.critic_opt):
            self.assertTrue(optimizer.state)
            self.assertTrue(any(torch.count_nonzero(state['exp_avg']).item()>0
                                for state in optimizer.state.values()))
        b.refresh_cursor(new[1].stream.cursor)
        self.assertEqual(new[1].stream.cursor.control_index,64)
        self.assertGreater(torch.count_nonzero(new[1].stream.cursor.actor_hidden).item(),0)
        saved=b.snapshot(new[1].stream.cursor)
        restored=RecurrentPPO(); cursor=restored.restore(saved)
        same(self,saved,restored.snapshot(cursor))
        # Exact next tensor update after restoring optimizer, RNG and ValueNorm.
        expected=b.update(bb)
        restored.restore(saved);actual=restored.update(bb)
        torch.testing.assert_close(expected,actual,rtol=0,atol=0)
        self.assertEqual(pilot.weights_hash(b.actor),pilot.weights_hash(restored.actor))

    def test_closed_historical_nonzero_learner_checkpoint_still_restores_exactly(self):
        path = pilot.OUT/'checkpoints/checkpoint-098304.pt'
        saved = torch.load(path, map_location='cpu', weights_only=True)
        learner = RecurrentPPO()
        cursor = learner.restore(saved['learner'])
        same(self, saved['learner'], learner.snapshot(cursor))
        self.assertEqual(learner.tensor_updates, 1536)
        self.assertTrue(learner.actor_opt.state and learner.critic_opt.state)
        # Its historical active cursor is diagnostic only; production resume
        # starts a new valid physical reset rather than reviving absent physics.
        self.assertEqual(saved['learner']['physical_branch'], 'NOT_INCLUDED')


if __name__ == '__main__':
    unittest.main()
