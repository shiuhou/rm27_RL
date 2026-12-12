"""CPU/archived iteration tests, never response to Actor actions or physics."""
import copy
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile
from types import SimpleNamespace
import unittest

import numpy as np
import torch

from rm27_asm2.asset import ROOT
from rm27_asm2.contact_task import load_contact_spec
from rm27_asm2.flight import load_profile
from rm27_asm2.native_full_task import (
    NativeFullTaskEpisode, RecurrentCommandStream, native_observation45,
)
from rm27_asm2.recurrent_full_task import RecurrentPPO, RecurrentCursor, HIDDEN

BASE = ROOT / '.agents/runs/n1-r9-normal-entry/derived-entry/low-normal-speed-v1'


class SavedView:
    """An API iterator, NOT a simulator; requests do not cause saved motion.

    set_ctbr records a synthetic handshake solely to test stream state. Every
    test/outcome is labeled archive iteration and cannot become policy evidence.
    """
    def __init__(self):
        with np.load(BASE/'candidate/trajectory.npz', allow_pickle=False) as d:
            self.a = {k: d[k] for k in d.files}
        self.events = {e['tick']: e['records'] for e in json.loads((BASE/'candidate/contacts.json').read_text())}
        self.profile, self.spec = load_profile(), load_contact_spec()
        self.tick, self.dt = 0, .0001
        self.data = SimpleNamespace(time=0., ncon=0, ctrl=self.a['motor_targets_N'][0].copy())
        self.pre_state = self.state()
        self.requested = []

    def state(self): return self.a['states'][self.tick].copy()
    @property
    def motor_thrust_N(self): return self.a['motor_thrust_N'][self.tick].copy()
    def integration(self): return self.a['integration_states'][self.tick].copy()
    def set_ctbr(self, command): self.requested.append(command.copy()); return False
    def step_physics(self):
        self.pre_state = self.state(); self.tick += 1
        self.data.time = float(self.a['time_s'][self.tick])
        self.data.ctrl = self.a['motor_targets_N'][self.tick].copy()
        return copy.deepcopy(self.events.get(self.tick, []))


class NativeFullTaskTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        torch.set_num_threads(1)
        cls.manifest = json.loads((BASE/'manifest.json').read_text())
        cls.recovery = json.loads((ROOT/'configs/rm27_asm2_normal_entry.json').read_text())['recovery']
        cls.envelope = json.loads((ROOT/'configs/rm27_asm2_handover.json').read_text())['flight_envelope']

    def make(self, *, horizon=3., sample=False):
        torch.manual_seed(42724)
        learner = RecurrentPPO()
        p = SavedView()
        cfg = json.loads((ROOT/'configs/rm27_asm2_terminal_pilot.json').read_text())
        goal = p.spec.target_center+(-p.spec.patch_face_z_m-cfg['goal_inset_m'])*p.spec.target_normal
        stream = RecurrentCommandStream(learner, goal, hover_thrust_N=p.profile.hover_thrust_N,
            source_id='saved-iteration-fixture', epoch='fixture-zero',
            predecessor_ctbr=self.manifest['initial_snapshot']['predecessor_ctbr'],
            predecessor_apply_time_s=0., episode_start_time_s=0., sample_actions=sample)
        episode = NativeFullTaskEpisode(p, stream, p.integration, remaining_horizon_s=horizon,
            recovery=self.recovery, envelope=self.envelope, evidence_kind='ARCHIVE_ITERATION_NOT_POLICY_DYNAMICS')
        return learner, p, stream, episode

    def test_all_600_boundaries_first_contact_continuation_and_no_pd_switch(self):
        learner, p, stream, episode = self.make()
        before = {k: v.clone() for k,v in learner.actor.state_dict().items()}
        block = episode.collect(64)
        self.assertEqual(len(block), 64)
        self.assertFalse(block[-1]['terminated'] or block[-1]['truncated'])
        episode.collect()
        self.assertEqual((p.tick, len(p.requested), stream.cursor.control_index), (30000, 600, 600))
        self.assertTrue(episode.finished)
        self.assertTrue(episode.transitions[-1]['terminated'])
        self.assertFalse(episode.transitions[-1]['truncated'])
        self.assertEqual(episode.transitions[-1]['next_value_raw'], 0.)
        self.assertEqual(sum(t['episode_start'] for t in episode.transitions), 1)
        self.assertTrue(all(t['substeps'] == 50 for t in episode.transitions))
        out = episode.assess()
        self.assertEqual(out['evidence_kind'], 'ARCHIVE_ITERATION_NOT_POLICY_DYNAMICS')
        self.assertEqual(out['contact']['first_touch']['tick'], 6001)
        self.assertEqual(out['contact']['reason'], 'QUALIFIED')
        self.assertEqual(out['recovery']['recovery'], 'PASS')
        self.assertFalse(out['training_batch_eligible'])
        self.assertFalse(out['on_policy_sampled_actions'])
        for i in (1, 64, 120, 121, 122, 599):
            a, b = episode.requests[i-1:i+1]
            np.testing.assert_array_equal(a['actor_hidden_after'], b['actor_hidden_before'])
            np.testing.assert_array_equal(a['critic_hidden_after'], b['critic_hidden_before'])
            self.assertEqual(episode.transitions[i-1]['next_value_raw'], b['value_raw'])
            np.testing.assert_array_equal(b['observation'][:45], native_observation45(p.a['states'][i*50], stream.goal))
        for k,v in learner.actor.state_dict().items():
            self.assertTrue(torch.equal(v, before[k]))
        self.assertFalse(learner.actor_opt.state or learner.critic_opt.state)
        np.testing.assert_array_equal(episode.states, p.a['states'])
        with tempfile.TemporaryDirectory() as d:
            episode.persist_raw(d)
            with np.load(Path(d)/'trajectory.npz', allow_pickle=False) as a:
                np.testing.assert_array_equal(a['integration_states'], p.a['integration_states'])
            self.assertTrue((Path(d)/'actor-commands.npz').exists())
        with self.assertRaises(RuntimeError): episode.collect(1)

    def test_external_truncation_bootstraps_without_reset(self):
        _, _, stream, episode = self.make()
        batch = episode.collect(4, external_truncation=True)
        self.assertFalse(batch[-1]['terminated'])
        self.assertTrue(batch[-1]['truncated'])
        self.assertNotEqual(batch[-1]['next_value_raw'], 0.)
        self.assertEqual(stream.cursor.control_index, 4)
        self.assertTrue(episode.finished)

    def test_predecessor_raw_gaussian_and_critic_lookahead_do_not_consume_history(self):
        _, p, stream, _ = self.make(sample=True)
        packet = stream.request(p.state(), 0.)
        self.assertFalse(np.array_equal(packet['raw_action'], packet['mean_action']))
        with self.assertRaises(RuntimeError): stream.request(p.state(), 0.)
        with self.assertRaises(ValueError): stream.accept(packet['command']+1e-4, 0.)
        stream.accept(packet['command'], 0.)
        before = stream.cursor.critic_hidden.clone()
        for _ in range(3): stream.next_value(p.state(), .005)
        self.assertTrue(torch.equal(before, stream.cursor.critic_hidden))
        self.assertEqual(stream.cursor.history.shape, (1,1,49))
        expected = np.r_[packet['command'][1:]/2., 2.*(packet['command'][0]/p.profile.hover_thrust_N-1.)].astype(np.float32)
        np.testing.assert_allclose(stream.observation(p.state(), .005).numpy()[0,45:], expected, atol=1e-7)

    def test_allocation_failure_does_not_advance_physics_or_accept_command(self):
        _, p, stream, episode = self.make()
        def saturate(_):
            p.data.ctrl = np.array([1., 0., .5, .5])
            return True
        p.set_ctbr = saturate
        episode.collect()
        self.assertEqual(p.tick, 0)
        self.assertEqual(stream.cursor.control_index, 0)
        self.assertEqual(episode.hard_failure, 'ALLOCATION_SATURATION')
        self.assertFalse(episode.requests[0]['accepted'])
        self.assertEqual(len(episode.transitions), 1)
        self.assertEqual(episode.transitions[0]['substeps'], 0)
        self.assertTrue(episode.transitions[0]['terminated'])
        self.assertTrue(episode.transitions[0]['episode_start'])
        np.testing.assert_array_equal(episode.requests[0]['allocated_motor_targets_N'], p.data.ctrl)

    def test_failure_after_executed_physics_preserves_state_without_false_contact_flags(self):
        _, p, _, episode = self.make()
        step = p.step_physics
        def broken():
            step(); raise RuntimeError('synthetic report failure after interval')
        p.step_physics = broken
        with self.assertRaises(RuntimeError): episode.collect(1)
        self.assertEqual(len(episode.states), 2)
        self.assertEqual(episode.missing_contact_evidence_ticks, [1])
        self.assertEqual(episode.assess()['safe_full_task'], 'NOT_EVALUATED')
        with tempfile.TemporaryDirectory() as d:
            episode.persist_raw(d)
            self.assertEqual(json.loads((Path(d)/'raw-status.json').read_text())['missing_contact_evidence_ticks'], [1])

    def test_horizon_phase_clock_and_fresh_mid_episode_scorer_rejected(self):
        _, p, stream, episode = self.make()
        with self.assertRaises(ValueError): episode.collect(0)
        with self.assertRaises(ValueError): episode.collect(external_truncation=True)
        with self.assertRaises(ValueError): stream.request(p.state(), .005)
        episode.collect(1)
        with self.assertRaisesRegex(ValueError, 'mid-episode scorer'):
            NativeFullTaskEpisode(p, stream, p.integration, remaining_horizon_s=2.995,
                recovery=self.recovery, envelope=self.envelope)
        _, p, stream, _ = self.make()
        with self.assertRaises(ValueError):
            NativeFullTaskEpisode(p, stream, p.integration, remaining_horizon_s=3.005,
                recovery=self.recovery, envelope=self.envelope)
        p.data.ncon = 1
        with self.assertRaisesRegex(ValueError, 'contact-free'):
            NativeFullTaskEpisode(p, stream, p.integration, remaining_horizon_s=3.,
                recovery=self.recovery, envelope=self.envelope)
        p.data.ncon = 0
        p.tick = 1
        with self.assertRaises(ValueError):
            NativeFullTaskEpisode(p, stream, p.integration, remaining_horizon_s=3.,
                recovery=self.recovery, envelope=self.envelope)

    def test_native_clock_reset_still_saves_attempted_state(self):
        _, p, _, episode = self.make()
        step = p.step_physics
        def broken():
            step(); p.data.time = 0.; raise RuntimeError('synthetic native clock reset')
        p.step_physics = broken
        with self.assertRaises(RuntimeError): episode.collect(1)
        self.assertEqual(len(episode.states), 2)
        self.assertEqual(episode.times, [0., 0.])
        self.assertEqual(episode.assess()['recovery'], 'NOT_EVALUATED')

    def test_cpu_import_rejects_simulator_dependencies(self):
        code = '''
import importlib.abc,sys
class Deny(importlib.abc.MetaPathFinder):
 def find_spec(self,fullname,path=None,target=None):
  if fullname.split('.')[0] in ('mujoco','omni','isaacsim','isaaclab','pxr'):
   raise AssertionError(fullname)
sys.meta_path.insert(0,Deny())
from rm27_asm2.native_full_task import NativeFullTaskEpisode, RecurrentCommandStream
'''
        p = subprocess.run([sys.executable,'-c',code],capture_output=True,text=True)
        self.assertEqual(p.returncode,0,p.stdout+p.stderr)

    def test_explicit_cpu_stream_device_keeps_predecessor_and_hidden_on_learner(self):
        learner, p, stream, _ = self.make(sample=True)
        self.assertEqual(stream.device, learner.device)
        packet = stream.request(p.state(), 0.)
        stream.accept(packet["command"], 0.)
        for value in (stream.cursor.history, stream.cursor.actor_hidden,
                      stream.cursor.critic_hidden, stream.cursor.previous_accepted_ctbr):
            self.assertEqual(value.device, learner.device)
        self.assertEqual(packet["raw_action"].shape, (4,))
        self.assertEqual(packet["command"].dtype, np.float64)
        self.assertEqual(p.tick, 0)  # Request/ACK alone never integrates dynamics.


@unittest.skipUnless(os.environ.get("RM27_CUDA_TENSOR_TEST") == "1" and torch.cuda.is_available(),
                     "Explicit CUDA tensor-only test opt-in and CUDA device required")
class CudaCommandStreamTests(unittest.TestCase):
    def test_cuda_stream_next_sample_and_memory_resume_without_a_plant(self):
        torch.set_num_threads(1)
        torch.manual_seed(42724); torch.cuda.manual_seed_all(42724)
        learner = RecurrentPPO(device="cuda:0")
        # Synthetic observation only; no model, reset archive or simulator constructor.
        state = np.array([0., 0., 1., 1., 0., 0., 0., .2, 0., 0., 0., 0., 0.])
        kwargs = dict(hover_thrust_N=1.39302, source_id="synthetic-cuda-tokens",
                      epoch="synthetic-cuda-clock", predecessor_apply_time_s=0.,
                      episode_start_time_s=0., sample_actions=True)
        stream = RecurrentCommandStream(learner, np.array([.5, 0., 1.]),
            predecessor_ctbr=np.array([1.39302, 0., 0., 0.]), **kwargs)
        first = stream.request(state, 0.); stream.accept(first["command"], 0.)
        saved = learner.snapshot(stream.cursor)
        expected = stream.request(state, .005)
        other = RecurrentPPO(device="cuda:0")
        restored = other.restore(saved)
        continuation = RecurrentCommandStream(other, np.array([.5, 0., 1.]),
            predecessor_ctbr=first["command"], cursor=restored, **kwargs)
        actual = continuation.request(state, .005)
        for key in ("raw_action", "mean_action", "command", "observation",
                    "actor_hidden_before", "actor_hidden_after", "critic_hidden_after"):
            np.testing.assert_array_equal(expected[key], actual[key])
        self.assertEqual(expected["raw_log_prob"], actual["raw_log_prob"])
        self.assertEqual(expected["value_raw"], actual["value_raw"])
        continuation.accept(actual["command"], .005)
        for value in (continuation.cursor.history, continuation.cursor.actor_hidden,
                      continuation.cursor.critic_hidden, continuation.cursor.previous_accepted_ctbr):
            self.assertEqual(value.device, other.device)
        before = continuation.cursor.critic_hidden.clone()
        self.assertTrue(np.isfinite(continuation.next_value(state, .010)))
        self.assertTrue(torch.equal(before, continuation.cursor.critic_hidden))


if __name__ == '__main__': unittest.main()
