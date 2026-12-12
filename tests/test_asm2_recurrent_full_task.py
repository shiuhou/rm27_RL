"""CPU tensors only; no environment, teacher fitting, or research checkpoint."""
import copy
import os
import unittest

import torch
from torch import nn

from simpleflight_lab.ppo import log_prob
from rm27_asm2.recurrent_full_task import (
    HIDDEN, RecurrentActor, RecurrentCursor, RecurrentPPO, SequenceBatch,
    Settings, actor_input, decode_action, gae,
)


def same(test, a, b):
    if isinstance(a, torch.Tensor):
        test.assertTrue(torch.equal(a, b))
    elif isinstance(a, dict):
        test.assertEqual(set(a), set(b))
        for key in a:
            same(test, a[key], b[key])
    elif isinstance(a, (tuple, list)):
        test.assertEqual(len(a), len(b))
        for x, y in zip(a, b):
            same(test, x, y)
    else:
        test.assertEqual(a, b)


def cursor():
    return RecurrentCursor(torch.zeros(1, HIDDEN), torch.zeros(1, HIDDEN),
        torch.tensor([[1.39302, 0., 0., 0.]]), torch.empty(0, 1, 49),
        "synthetic-cpu-only", "epoch-test", 0, 0)


def fixture(learner, *, padding=False):
    """Synthetic input tokens/returns, never manufactured environment data."""
    t, b, burn = 8, 2, 2
    x = torch.linspace(-.3, .4, t*b*49, device=learner.device).reshape(t, b, 49)
    start = torch.zeros(t, b, dtype=torch.bool, device=learner.device)
    start[0] = True
    valid = torch.ones_like(start)
    if padding:
        valid[-2:, 1] = False
    with torch.no_grad():
        mean, _ = learner.actor(x, torch.zeros(b, HIDDEN, device=learner.device), start, valid)
        normalized, _ = learner.critic(x, torch.zeros(b, HIDDEN, device=learner.device), start, valid)
        raw_value = learner.normalizer.denormalize(normalized).squeeze(-1)
        action = mean + .2*torch.linspace(-1, 1, t*b*4, device=learner.device).reshape(t, b, 4)
        old_lp = log_prob(action, mean, learner.actor.log_std)
    return SequenceBatch(x, start, valid, action, old_lp, raw_value,
        torch.linspace(-2, 1, t*b, device=learner.device).reshape(t, b),
        torch.linspace(-.4, 1.2, t*b, device=learner.device).reshape(t, b), burn)


class RecurrentTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        torch.set_num_threads(1)

    def setUp(self):
        torch.manual_seed(42724)

    def learner(self):
        return RecurrentPPO(Settings(epochs=2, minibatches=2))

    def test_original45_predecessor_order_scaling_and_provenance(self):
        obs = torch.cat((torch.tensor([[.1, .2, .3]]).repeat(1, 10), torch.arange(15.)[None]), -1)
        accepted = torch.tensor([[1.25*1.39302, .4, -.8, 1.2]])
        kwargs = dict(hover_thrust_N=1.39302, observation_time_s=.005,
            command_apply_time_s=0., source_id="fixture", epoch="test", input_kind="SYNTHETIC_TEST")
        x = actor_input(obs, accepted, **kwargs)
        self.assertTrue(torch.equal(x[:, :45], obs))
        torch.testing.assert_close(x[:, 45:], torch.tensor([[.2, -.4, .6, .5]]))
        for bad in (dict(command_apply_time_s=.006), dict(source_id=""), dict(input_kind="DIAGNOSTIC_GT")):
            with self.assertRaises(ValueError):
                actor_input(obs, accepted, **(kwargs | bad))
        broken = obs.clone(); broken[0, 3] += 1
        with self.assertRaises(ValueError):
            actor_input(broken, accepted, **kwargs)
        with self.assertRaises(ValueError):
            actor_input(obs, torch.tensor([[1.39302, 2.1, 0., 0.]]), **kwargs)
        model = RecurrentActor()
        self.assertEqual(model.encoder[0].normalized_shape, (45,))

    def test_raw_gaussian_likelihood_and_action_decoder(self):
        a = torch.tensor([[.2, -.3, .4, .5]])
        mean = torch.zeros_like(a); scale = torch.tensor([.1, -.2, .3, -.4])
        expected = torch.distributions.Normal(mean, scale.exp()).log_prob(a).sum(-1)
        torch.testing.assert_close(log_prob(a, mean, scale), expected)
        decoded = decode_action(a, 1.39302)
        expected_command = torch.tensor([[1.39302*(1+.5*a[0, 3].tanh()),
                                        2*a[0, 0].tanh(), 2*a[0, 1].tanh(), 2*a[0, 2].tanh()]])
        self.assertTrue(torch.equal(decoded, expected_command))
        self.assertTrue(torch.equal(decode_action(torch.zeros(1, 4), 1.39302),
                                    torch.tensor([[1.39302, 0., 0., 0.]])))

    def test_full_and_chunked_sequence_equivalence_and_reset_isolation(self):
        a = RecurrentActor(); x = torch.randn(9, 2, 49)
        start = torch.zeros(9, 2, dtype=torch.bool); start[0] = True; start[6, 1] = True
        valid = torch.ones_like(start); h = torch.zeros(2, HIDDEN)
        with torch.no_grad():
            full, end = a(x, h, start, valid)
            left, middle = a(x[:4], h, start[:4], valid[:4])
            right, chunk_end = a(x[4:], middle, start[4:], valid[4:])
            fresh, _ = a(x[6:, 1:2], h[1:2], start[6:, 1:2], valid[6:, 1:2])
        self.assertTrue(torch.equal(full, torch.cat((left, right))))
        self.assertTrue(torch.equal(end, chunk_end))
        torch.testing.assert_close(full[6:, 1], fresh[:, 0])
        # A rollout cut carries state. There is no contact flag in this interface.
        self.assertGreater(float(middle.norm()), 0.)
        self.assertFalse(torch.equal(full[4], a(x[4:5], h, start[4:5], valid[4:5])[0][0]))

    def test_gae_terminal_truncation_and_nonterminal_rollout_cut(self):
        rewards = torch.tensor([[1., 1., 1.], [2., 2., 2.]])
        values = torch.tensor([[.5, .5, .5], [.8, .8, .8]])
        next_values = torch.tensor([[.8, .8, .8], [10., 10., 10.]])
        terminal = torch.tensor([[False]*3, [True, False, False]])
        truncated = torch.tensor([[False]*3, [False, True, False]])
        adv, ret = gae(rewards, values, next_values, terminal, truncated,
                       torch.ones(2, 3, dtype=torch.bool), gamma=.9, lmbda=.8)
        expected_last = torch.tensor([1.2, 10.2, 10.2])
        torch.testing.assert_close(adv[1], expected_last)
        torch.testing.assert_close(adv[0], .5+.9*.8+.9*.8*expected_last)
        torch.testing.assert_close(ret, adv+values)
        terminal[0, 0] = True
        adv, _ = gae(rewards, values, next_values, terminal, truncated,
                     torch.ones(2, 3, dtype=torch.bool), gamma=.9, lmbda=.8)
        self.assertAlmostEqual(float(adv[0, 0]), .5)
        with self.assertRaises(ValueError):
            gae(rewards[:0], values[:0], next_values[:0], terminal[:0], truncated[:0],
                torch.ones(0, 3, dtype=torch.bool))

    def test_transition_targets_are_wired_and_resets_require_real_boundaries(self):
        learner = self.learner(); data = fixture(learner)
        reward = torch.ones(8, 2)
        terminal = torch.zeros(8, 2, dtype=torch.bool); terminal[-1] = True
        truncated = torch.zeros_like(terminal)
        next_raw = torch.full((8, 2), .25)
        batch = learner.prepare_batch(data.observations, data.episode_start, data.valid,
            data.raw_actions, data.old_log_prob, data.old_values_raw, next_raw, reward,
            terminal, truncated, burn_in=2)
        torch.testing.assert_close(batch.returns_raw[-1], reward[-1])
        self.assertTrue(torch.isfinite(learner.update(batch)).all())
        reset = data.episode_start.clone(); reset[4] = True
        with self.assertRaisesRegex(ValueError, "reset masks"):
            learner.prepare_batch(data.observations, reset, data.valid, data.raw_actions,
                data.old_log_prob, data.old_values_raw, next_raw, reward, terminal, truncated, burn_in=2)

    def test_padding_does_not_change_updates_or_valuenorm(self):
        a = self.learner(); b = copy.deepcopy(a)
        data = fixture(a, padding=True); changed = copy.deepcopy(data)
        pad = ~changed.valid
        changed.observations[pad] = 20.
        changed.raw_actions[pad] = 99.
        changed.returns_raw[pad] = 1000.
        changed.advantages[pad] = -1000.
        changed.old_values_raw[pad] = -1000.
        changed.old_log_prob[pad] = -1000.
        rng = torch.get_rng_state()
        out_a = a.update(data); torch.set_rng_state(rng); out_b = b.update(changed)
        self.assertTrue(torch.isfinite(out_b).all())
        same(self, a.snapshot(cursor()), b.snapshot(cursor()))
        self.assertTrue(torch.equal(out_a, out_b))

    def test_update_changes_actor_memory_and_critic_without_shared_parameters(self):
        a = self.learner(); data = fixture(a)
        before_a = copy.deepcopy(a.actor.state_dict()); before_c = copy.deepcopy(a.critic.state_dict())
        ids = torch.arange(2)
        mean = a._sequence(a.actor, data, ids)
        recomputed = log_prob(data.raw_actions[2:], mean, a.actor.log_std)
        self.assertTrue(torch.equal(recomputed, data.old_log_prob[2:]))
        loss = -mean.sum(); a.actor_opt.zero_grad(); loss.backward()
        self.assertTrue(all(p.grad is None for p in a.critic.parameters()))
        self.assertGreater(float(a.actor.memory.weight_hh.grad.norm()), 0.)
        a.actor_opt.zero_grad(set_to_none=True)
        stats = a.update(data)
        self.assertTrue(torch.isfinite(stats).all())
        self.assertTrue(a.actor_opt.state and a.critic_opt.state)
        self.assertFalse(torch.equal(before_a['memory.weight_hh'], a.actor.state_dict()['memory.weight_hh']))
        self.assertFalse(torch.equal(before_c['memory.weight_hh'], a.critic.state_dict()['memory.weight_hh']))
        self.assertTrue(set(map(id, a.actor.parameters())).isdisjoint(map(id, a.critic.parameters())))

    def test_missing_history_padding_and_legacy_checkpoint_rejected(self):
        a = self.learner(); data = fixture(a)
        data.episode_start[0] = False
        with self.assertRaises(ValueError): a.update(data)
        data = fixture(a); data.valid[3, 0] = False
        with self.assertRaises(ValueError): a.update(data)
        with self.assertRaises(ValueError): a.restore(dict(actor={}))
        c = cursor(); c.control_index = 4
        with self.assertRaises(ValueError): c.validate()

    def test_anchored_prefix_can_cross_reset_in_a64_decision_rollout(self):
        t = 663
        starts = torch.zeros(t, 1, dtype=torch.bool); starts[0] = True; starts[600] = True
        data = SequenceBatch(torch.zeros(t, 1, 49), starts, torch.ones_like(starts),
            torch.zeros(t, 1, 4), *[torch.zeros(t, 1) for _ in range(4)], burn_in=599)
        data.validate()
        data.episode_start[600] = False
        with self.assertRaisesRegex(ValueError, 'individual episode'):
            data.validate()
        c = cursor(); c.actor_hidden[0, 0] = 1
        with self.assertRaises(ValueError): c.validate()

    def test_exact_nonzero_adam_restore_cursor_rng_and_next_update(self):
        a = self.learner(); data = fixture(a); a.update(data)
        c = cursor(); c.history = data.observations[:5, :1].clone(); c.control_index = 5
        a.refresh_cursor(c)
        saved = a.snapshot(c)
        # Snapshot is independent of all mutable live tensors.
        c.history.add_(1); a.actor.log_std.data.add_(1)
        restored = a.restore(saved)
        same(self, saved, a.snapshot(restored))
        expected_stats = a.update(data); a.refresh_cursor(restored)
        expected = a.snapshot(restored)
        b = self.learner(); other_cursor = b.restore(saved)
        actual_stats = b.update(data); b.refresh_cursor(other_cursor)
        same(self, expected, b.snapshot(other_cursor))
        self.assertTrue(torch.equal(expected_stats, actual_stats))
        broken = copy.deepcopy(saved); broken['actor'].pop('log_std')
        before = b.snapshot(other_cursor)
        with self.assertRaises(RuntimeError): b.restore(broken)
        same(self, before, b.snapshot(other_cursor))
        broken = copy.deepcopy(saved); broken['actor']['log_std'][0] = float('nan')
        with self.assertRaisesRegex(ValueError, "Nonfinite"):
            b.restore(broken)
        same(self, before, b.snapshot(other_cursor))

    def test_explicit_cpu_device_preserves_default_updates_and_checkpoint_schema(self):
        default = self.learner()
        torch.manual_seed(42724)
        explicit = RecurrentPPO(Settings(epochs=2, minibatches=2), device="cpu:0")
        self.assertEqual(explicit.device, torch.device("cpu"))
        same(self, default.actor.state_dict(), explicit.actor.state_dict())
        data = fixture(default)
        rng = torch.get_rng_state().clone()
        a = default.update(data)
        torch.set_rng_state(rng)
        b = explicit.update(data)
        self.assertTrue(torch.equal(a, b))
        same(self, default.snapshot(cursor()), explicit.snapshot(cursor()))
        self.assertNotIn("cuda_rng", explicit.snapshot(cursor()))
        self.assertEqual(explicit.snapshot(cursor())["version"], "rm27.normal_entry_recurrent/1")
        with self.assertRaisesRegex(ValueError, "Only explicit CPU or CUDA"):
            RecurrentPPO(device="meta")

    def test_device_transfer_identity_fails_closed_before_learner_mutation(self):
        learner = self.learner()
        before = learner.snapshot(cursor())
        # Metadata fixture only. These bytes are NOT claimed to be a CUDA RNG.
        declared_cuda = copy.deepcopy(before)
        declared_cuda.update(version="rm27.normal_entry_recurrent_cuda/1",
                             execution_device="cuda:0", cuda_rng=torch.zeros(8, dtype=torch.uint8))
        with self.assertRaisesRegex(ValueError, "Cross-device restore"):
            learner.restore(declared_cuda)
        same(self, before, learner.snapshot(cursor()))
        declared_cuda["execution_device"] = "cpu"
        with self.assertRaisesRegex(ValueError, "CUDA checkpoint device"):
            learner.restore(declared_cuda, allow_device_transfer=True)
        same(self, before, learner.snapshot(cursor()))

    def test_batch_and_cursor_cpu_transfer_keep_all_evidence_and_history(self):
        learner = self.learner(); batch = fixture(learner)
        moved = batch.to("cpu")
        same(self, vars(batch), vars(moved))
        c = cursor(); c.history = batch.observations[:4, :1].clone(); c.control_index = 4
        learner.refresh_cursor(c)
        same(self, vars(c), vars(c.to("cpu")))
        self.assertTrue(torch.isfinite(learner.update(moved)).all())


@unittest.skipUnless(os.environ.get("RM27_CUDA_TENSOR_TEST") == "1" and torch.cuda.is_available(),
                     "Explicit CUDA tensor-only test opt-in and CUDA device required")
class CudaRecurrentTests(unittest.TestCase):
    """Synthetic tensor updates only: zero environment data or physics."""
    def test_cuda_full_restore_repeats_rng_and_next_update_with_nonzero_adam(self):
        torch.set_num_threads(1)
        torch.manual_seed(42724)
        torch.cuda.manual_seed_all(42724)
        cfg = Settings(epochs=2, minibatches=2)
        learner = RecurrentPPO(cfg, device="cuda")
        batch = fixture(learner)
        learner.update(batch)
        c = cursor().to(learner.device)
        c.history = batch.observations[:5, :1].clone(); c.control_index = 5
        learner.refresh_cursor(c)
        saved = learner.snapshot(c)
        self.assertEqual(saved["version"], "rm27.normal_entry_recurrent_cuda/1")
        self.assertTrue(saved["actor_optimizer"]["state"] and saved["critic_optimizer"]["state"])
        expected_random = torch.randn(9, device=learner.device)
        expected_metrics = learner.update(batch)
        learner.refresh_cursor(c)
        expected = learner.snapshot(c)
        restored_learner = RecurrentPPO(cfg, device="cuda:0")
        restored = restored_learner.restore(saved)
        same(self, saved, restored_learner.snapshot(restored))
        self.assertTrue(torch.equal(expected_random, torch.randn(9, device=learner.device)))
        actual_metrics = restored_learner.update(batch)
        restored_learner.refresh_cursor(restored)
        self.assertTrue(torch.equal(expected_metrics, actual_metrics))
        same(self, expected, restored_learner.snapshot(restored))
        for value in (restored.actor_hidden, restored.critic_hidden, restored.history,
                      restored.previous_accepted_ctbr):
            self.assertEqual(value.device, learner.device)

    def test_cuda_checkpoint_explicit_cpu_evaluation_transfer(self):
        torch.set_num_threads(1)
        torch.manual_seed(42724)
        gpu = RecurrentPPO(Settings(epochs=1), device="cuda:0")
        data = fixture(gpu); gpu.update(data)
        c = cursor().to(gpu.device)
        c.history = data.observations[:5, :1].clone(); c.control_index = 5
        gpu.refresh_cursor(c)
        saved = gpu.snapshot(c)
        cpu = RecurrentPPO(Settings(epochs=1), device="cpu")
        with self.assertRaisesRegex(ValueError, "Cross-device restore"):
            cpu.restore(saved)
        converted = cpu.restore(saved, allow_device_transfer=True)
        self.assertEqual(converted.history.device.type, "cpu")
        for key, value in gpu.actor.state_dict().items():
            self.assertTrue(torch.equal(value.cpu(), cpu.actor.state_dict()[key]))
        # Rebuild memory using the evaluation device; no cross-device bit-exact claim.
        cpu.refresh_cursor(converted)
        torch.testing.assert_close(c.actor_hidden.cpu(), converted.actor_hidden, atol=2e-6, rtol=2e-6)
        torch.testing.assert_close(c.critic_hidden.cpu(), converted.critic_hidden, atol=2e-6, rtol=2e-6)
        self.assertTrue(torch.isfinite(cpu.update(data.to("cpu"))).all())


if __name__ == '__main__':
    unittest.main()
