import unittest
import importlib.util
from pathlib import Path

import numpy as np
import torch
from scipy.spatial.transform import Rotation

from rm27_asm2.flight import load_profile
from rm27_asm2.recurrent_full_task import HIDDEN, RecurrentActor, RecurrentPPO, Settings
from rm27_asm2.rm2_exp03 import _padded_sequence_batch, _train_actor
from rm27_asm2.rm2_training import evaluate_pre_reset_bootstrap
from rm27_asm2.recovery_v2 import (
    INTERFACE_VERSION,
    actor_input_v2,
    allocate_ctbr_v2,
    collective_from_tanh_v2,
    decode_action_v2,
    normalize_accepted_ctbr_v2,
    preflight_v2,
    tanh_from_collective_v2,
    validate_rate_limit,
)


class RecoveryV2Tests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.profile = load_profile()

    def test_raw_critic_and_discounted_return_learning(self):
        from rm27_asm2.rm2_training import raw_critic
        torch.manual_seed(71)
        learner = RecurrentPPO(Settings(epochs=1, minibatches=1, learning_rate=.0003,
                                        gae_lambda=1.), device="cpu")
        t, b = 4, 8
        obs = torch.zeros(t, b, 49)
        obs[:, b // 2:, -1] = 1.
        starts = torch.zeros(t, b, dtype=torch.bool)
        starts[0] = True
        valid = torch.ones_like(starts)
        terminal = torch.zeros_like(starts)
        terminal[-1] = True
        hidden = torch.zeros(b, HIDDEN)
        rewards = torch.ones(t, b)
        rewards[:, b // 2:] *= 2
        returns = rewards.clone()
        for i in reversed(range(t - 1)):
            returns[i] += learner.settings.gamma * returns[i + 1]
        learner.normalizer.update(returns.reshape(-1, 1))
        losses = []
        for _ in range(6):
            with torch.no_grad():
                normalized, _ = learner.critic(obs, hidden, starts, valid)
                values, _ = raw_critic(learner, obs, hidden, starts, valid)
                torch.testing.assert_close(learner.normalizer.normalize(values), normalized)
                bootstrap = evaluate_pre_reset_bootstrap(
                    learner.critic, obs[0], hidden, normalizer=learner.normalizer)
                torch.testing.assert_close(bootstrap, values[0, :, 0])
                raw = values.squeeze(-1)
                batch = learner.prepare_batch(obs, starts, valid, torch.zeros(t, b, 4),
                                              torch.zeros(t, b), raw, raw.roll(-1, 0),
                                              rewards, terminal, ~valid, burn_in=0)
                torch.testing.assert_close(batch.returns_raw, returns)
            losses.append(float(learner.update(batch, actor_update=False)[1]))
        self.assertTrue(all(v < u for u, v in zip(losses, losses[1:])), losses)

    def test_continuous_recovery_resets(self):
        from rm27_asm2.rm2_experiment import ContinuousRecoveryEnv
        env = object.__new__(ContinuousRecoveryEnv)
        env.profile = self.profile
        env.rng = np.random.default_rng(11)
        env.cad_vertices_body_m = np.array([[.05, .03, -.07], [-.05, -.03, -.07]])
        state, actual, held, goal = env._sample_states(4096)
        np.testing.assert_allclose(np.linalg.norm(state[:, 3:7], axis=1), 1.)
        clearance = env._cad_clearance(state)
        self.assertEqual(np.unique(clearance).size, len(clearance))
        self.assertGreaterEqual(clearance.min(), .14)
        self.assertLess(clearance.min(), .20)
        self.assertLessEqual(clearance.max(), 2.4)
        preload = actual.mean(axis=1, keepdims=True)
        np.testing.assert_allclose(preload.ravel(), held.mean(axis=1))
        self.assertLessEqual(float(np.abs(actual - preload).max()), .15000001)
        self.assertGreater(float(np.ptp(preload)), .49 * self.profile.hover_motor_thrust_N.mean())
        np.testing.assert_allclose(goal, state[:, :3])

    def test_exp06_preload_and_tau_change_plant_independently(self):
        from rm27_asm2.flight_native import NativeFlight
        from rm27_asm2.rm2_exp06 import _exp06_recipes, _set_motor_history

        world = NativeFlight(self.profile, 1)
        data = world.data[0]
        tau = world.model.actuator_dynprm[:, 0].copy()
        recipe = _exp06_recipes(1)[0]
        _set_motor_history(world.model, data, self.profile, recipe)
        np.testing.assert_allclose(world.model.actuator_dynprm[:, 0], tau * recipe["tau_factor"])
        preload = self.profile.hover_motor_thrust_N * recipe["preload_factor"]
        np.testing.assert_allclose(data.act, preload + recipe["spread_N"])
        np.testing.assert_allclose(data.ctrl, preload - recipe["spread_N"])
        self.assertLessEqual(np.max(np.abs(recipe["spread_N"])), 0.15)

    def test_decoder_inverse_round_trip(self):
        raw = torch.tensor([[-0.8, 0.1, 0.55, 0.0], [0.2, -0.4, 0.7, 0.9]], dtype=torch.float64)
        physical = decode_action_v2(raw, hover_thrust_N=self.profile.hover_thrust_N,
                                    max_rotor_thrust_N=self.profile.max_rotor_thrust_N,
                                    rate_limit_rad_s=10.0)
        previous = normalize_accepted_ctbr_v2(
            physical, hover_thrust_N=self.profile.hover_thrust_N,
            max_rotor_thrust_N=self.profile.max_rotor_thrust_N, rate_limit_rad_s=10.0,
        )
        self.assertTrue(torch.allclose(previous, raw.tanh(), atol=2e-12, rtol=0.0))
        collective = tanh_from_collective_v2(
            physical[:, 0], hover_thrust_N=self.profile.hover_thrust_N,
            max_rotor_thrust_N=self.profile.max_rotor_thrust_N,
        )
        self.assertTrue(torch.allclose(collective, raw[:, 3].tanh(), atol=2e-12, rtol=0.0))

    def test_hover_anchor_is_exact(self):
        result = collective_from_tanh_v2(
            torch.zeros(1, dtype=torch.float64), hover_thrust_N=self.profile.hover_thrust_N,
            max_rotor_thrust_N=self.profile.max_rotor_thrust_N,
        )
        self.assertEqual(float(result[0]), self.profile.hover_thrust_N)

    def test_future_command_is_rejected(self):
        observation = torch.zeros(45, dtype=torch.float64)
        observation[:30] = observation[:3].repeat(10)
        accepted = torch.tensor([self.profile.hover_thrust_N, 0.0, 0.0, 0.0], dtype=torch.float64)
        with self.assertRaises(ValueError):
            actor_input_v2(observation, accepted, hover_thrust_N=self.profile.hover_thrust_N,
                           max_rotor_thrust_N=self.profile.max_rotor_thrust_N,
                           rate_limit_rad_s=10.0, observation_time_s=0.1,
                           command_apply_time_s=0.100001, source_id="test", epoch="e1",
                           input_kind="SYNTHETIC_TEST")

    def test_actor_input_uses_last_accepted_command(self):
        observation = torch.zeros(45, dtype=torch.float64)
        observation[:30] = observation[:3].repeat(10)
        accepted = torch.tensor([self.profile.hover_thrust_N, 5.0, -2.5, 0.0], dtype=torch.float64)
        result = actor_input_v2(
            observation, accepted, hover_thrust_N=self.profile.hover_thrust_N,
            max_rotor_thrust_N=self.profile.max_rotor_thrust_N, rate_limit_rad_s=10.0,
            observation_time_s=0.1, command_apply_time_s=0.095, source_id="test",
            epoch="e1", input_kind="SYNTHETIC_TEST",
        )
        self.assertEqual(result.shape, (49,))
        self.assertTrue(torch.equal(result[-4:], torch.tensor([0.5, -0.25, 0.0, 0.0], dtype=torch.float64)))

    def test_physical_clipping_without_veto(self):
        result = allocate_ctbr_v2(
            self.profile,
            np.array([4.0 * self.profile.max_rotor_thrust_N, 10.0, -10.0, 10.0]),
            np.zeros(3), rate_limit_rad_s=10.0,
        )
        self.assertFalse(result.allocation_veto)
        self.assertTrue(np.all(result.target_thrust_N >= 0.0))
        self.assertTrue(np.all(result.target_thrust_N <= self.profile.max_rotor_thrust_N))
        self.assertGreater(result.saturation_ratio, 0.0)

    def test_preflight_and_rate_validation(self):
        result = preflight_v2(self.profile)
        self.assertEqual(result["interface_version"], INTERFACE_VERSION)
        self.assertEqual(result["rate_limits_rad_s"], [10.0, 15.0])
        with self.assertRaises(ValueError):
            validate_rate_limit(self.profile, 2.0)

    def test_runner_cad_clearance_matches_scipy_tilted_pose(self):
        runner_path = Path(__file__).parents[1] / ".agents/runs/recovery-local-20261130/rm2-matched-evaluation/runner.py"
        spec = importlib.util.spec_from_file_location("rm2_matched_runner", runner_path)
        runner = importlib.util.module_from_spec(spec)
        assert spec.loader is not None
        spec.loader.exec_module(runner)
        support = np.array([[0.12, 0.03, -0.08], [-0.04, 0.11, 0.02], [0.0, -0.06, -0.03]])
        rotation = Rotation.from_euler("xyz", [37.0, -11.0, 23.0], degrees=True)
        quaternion_xyzw = rotation.as_quat()
        qpos = np.r_[np.array([0.1, -0.2, 1.3]), quaternion_xyzw[[3, 0, 1, 2]]]
        floor_z = 0.4
        expected = qpos[2] + np.min(support @ rotation.as_matrix()[2, :]) - floor_z
        observed = runner.cad_hull_clearance_m(qpos, support, floor_z)
        self.assertAlmostEqual(observed, expected, places=12)

    def test_baseline_22d_trace_uses_upright_state_and_motor_history(self):
        runner_path = Path(__file__).parents[1] / ".agents/runs/recovery-local-20261130/rm2-matched-evaluation/runner.py"
        spec = importlib.util.spec_from_file_location("rm2_matched_runner_22d", runner_path)
        runner = importlib.util.module_from_spec(spec)
        assert spec.loader is not None
        spec.loader.exec_module(runner)
        root = Path(__file__).parents[1]
        cases = runner._baseline_live_cases(root)
        case = next(item for item in cases if item["case_id"] == "down_0.2_0.75")
        state = case["initial_state"]
        self.assertAlmostEqual(float(state[3]), 1.0, places=12)
        tilt = Rotation.from_quat(state[3:7][[1, 2, 3, 0]]).magnitude()
        self.assertAlmostEqual(float(np.degrees(tilt)), 0.0, places=12)
        with np.load(root / case["source_trace"]) as trace:
            initial = trace["states"][0]
            np.testing.assert_allclose(case["initial_actual"], initial[14:18])
            np.testing.assert_allclose(case["initial_held"], initial[18:22])

    def test_truncation_bootstraps_pre_reset_observation(self):
        class EchoCritic:
            def __call__(self, observations, hidden, episode_start, valid):
                return observations[..., :1], hidden

        terminal_observation = torch.zeros(2, 49)
        terminal_observation[:, 0] = torch.tensor([3.0, 7.0])
        reset_observation = torch.full((2, 49), 99.0)
        hidden = torch.zeros(2, HIDDEN)
        observed = evaluate_pre_reset_bootstrap(EchoCritic(), terminal_observation, hidden)
        reset_value = evaluate_pre_reset_bootstrap(EchoCritic(), reset_observation, hidden)
        torch.testing.assert_close(observed, torch.tensor([3.0, 7.0]))
        self.assertFalse(torch.equal(observed, reset_value))

    def test_exp03b_keeps_actor_and_full_sequence_padding(self):
        dataset = [
            (np.zeros((600, 49), dtype=np.float32), np.zeros((600, 4), dtype=np.float32), 0),
            (np.zeros((420, 49), dtype=np.float32), np.zeros((420, 4), dtype=np.float32), 1),
        ]
        observations, targets, starts, valid = _padded_sequence_batch(dataset, np.array([0, 1]), "cpu")
        self.assertEqual(observations.shape, (600, 2, 49))
        self.assertEqual(targets.shape, (600, 2, 4))
        self.assertEqual(int(valid[:, 0].sum()), 600)
        self.assertEqual(int(valid[:, 1].sum()), 420)
        self.assertTrue(bool(starts[0].all()))
        actor = RecurrentActor(initial_std=0.18)
        trained, losses, _ = _train_actor(dataset, self.profile, 0, 1e-4, 123,
                                          actor=actor, batch_size=32, device="cpu")
        self.assertIs(trained, actor)
        self.assertEqual(losses, [])

    def test_recurrent_ppo_accepts_cross_chunk_hidden_and_episode_masks(self):
        learner = RecurrentPPO(Settings(epochs=1, minibatches=1), initial_std=0.2, device="cpu")
        observations = torch.zeros(3, 2, 49)
        observations[:, :, :30] = observations[:, :, :3].repeat(1, 1, 10)
        episode_start = torch.tensor([[False, True], [True, False], [False, True]])
        valid = torch.ones(3, 2, dtype=torch.bool)
        actions = torch.zeros(3, 2, 4)
        old_log_prob = torch.zeros(3, 2)
        old_values = torch.zeros(3, 2)
        rewards = torch.zeros(3, 2)
        terminated = torch.tensor([[True, False], [False, True], [False, False]])
        truncated = torch.zeros_like(terminated)
        initial = torch.zeros(2, HIDDEN)
        batch = learner.prepare_batch(
            observations, episode_start, valid, actions, old_log_prob, old_values, old_values,
            rewards, terminated, truncated, burn_in=0,
            initial_actor_hidden=initial, initial_critic_hidden=initial.clone(),
        )
        batch.validate()
        metrics = learner.update(batch)
        self.assertTrue(torch.isfinite(metrics).all())

    def test_reward_after_vertical_arrest_and_per_slot_reset(self):
        from types import SimpleNamespace
        from unittest.mock import patch
        from rm27_asm2.rm2_experiment import PostArrestRecoveryEnv, SettlingRecoveryEnv
        env = object.__new__(PostArrestRecoveryEnv)
        env.profile = self.profile
        state = np.zeros((4, 13))
        state[:, 3] = 1.
        env.flight = SimpleNamespace(state=lambda: state)
        env.goal = np.zeros((4, 3))
        env.goal[:, 2] = .4
        env.episode_steps = np.array([100, 100, 301, 100])
        env.previous_ctbr = env.prior_command = np.zeros((4, 4))
        env.arrested = np.zeros(4, bool)
        env.episode_start = np.zeros(4, bool)
        clear = np.ones(4)
        done = np.zeros(4, bool)
        with patch.object(SettlingRecoveryEnv, "step"):
            state[:, 9] = [-1., 1., -1., -1.]
            env.step(None)
            state[:, 9] = .1
            env._reward(state, clear, done)
            np.testing.assert_array_equal(env.arrested, [True, False, True, True])
            env.episode_start[3] = True
            env.step(None)
            state[:, 9] = -.5
            diff = env._reward(state, clear, done) - SettlingRecoveryEnv._reward(env, state, clear, done)
            np.testing.assert_allclose(diff, [-.7, 0., 0., 0.], atol=1e-6)

    def test_settling_reward_uses_prior_command_and_pre_action_clearance(self):
        from types import SimpleNamespace
        from rm27_asm2.rm2_experiment import SettlingRecoveryEnv, ContinuousRecoveryEnv
        env = object.__new__(SettlingRecoveryEnv)
        env.profile = self.profile
        state = np.zeros((4, 13))
        state[:, 3] = 1.
        state[:, 2] = [.2, .46, .6, .6]
        env.flight = SimpleNamespace(state=lambda: state)
        env.anchor_support = np.array([[0., 0., -.03], [0., 0., .03]])
        env.support_radius = .03
        np.testing.assert_array_equal(env.anchor_eligible(.45), [False, False, True, True])
        env.goal = state[:, :3].copy()
        env.episode_steps = np.ones(4)
        env.previous_ctbr = np.zeros((4, 4))
        env.prior_command = env.previous_ctbr.copy()
        env.prior_command[2, 1:] = 5.
        state[1, 7] = 1.1
        args = state, state[:, 2] - .03, np.zeros(4, bool)
        extra = env._reward(*args) - ContinuousRecoveryEnv._reward(env, *args)
        self.assertEqual(extra[0], 0.)
        self.assertLess(extra[1], extra[3])
        self.assertLess(extra[2], extra[3])
        self.assertAlmostEqual(extra[3], 4., places=5)

    def test_low_clearance_anchor_has_zero_loss_contribution(self):
        from copy import deepcopy
        learner = RecurrentPPO(Settings(epochs=1, minibatches=1), device="cpu")
        anchor = deepcopy(learner.actor).requires_grad_(False)
        obs = torch.zeros(2, 1, 49)
        valid = torch.ones(2, 1, dtype=torch.bool)
        starts = torch.tensor([[True], [False]])
        zeros = torch.zeros(2, 1)
        batch = learner.prepare_batch(obs, starts, valid, torch.zeros(2, 1, 4), zeros,
                                      zeros, zeros, zeros, ~valid, ~valid, burn_in=0)
        with torch.no_grad():
            means, _ = anchor(obs, torch.zeros(1, HIDDEN), starts, valid)
        mask = torch.tensor([[False], [True]])
        def loss(reference):
            return learner.update(batch, actor_update=False, bc_actor=anchor,
                                  bc_anchor_weight=1., anchor_mask=mask,
                                  anchor_means=reference)[0].item()
        baseline = loss(means)
        means[0] += 2.
        self.assertEqual(loss(means), baseline)
        means[1] += 2.
        self.assertGreater(loss(means), baseline)

    def test_recurrent_ppo_accepts_frozen_bc_kl_anchor(self):
        learner = RecurrentPPO(Settings(epochs=1, minibatches=1), initial_std=0.18, device="cpu")
        bc_actor = RecurrentActor(initial_std=0.18)
        for parameter in bc_actor.parameters():
            parameter.requires_grad_(False)
        observations = torch.zeros(2, 1, 49)
        observations[:, :, :30] = observations[:, :, :3].repeat(1, 1, 10)
        episode_start = torch.tensor([[True], [False]])
        valid = torch.ones(2, 1, dtype=torch.bool)
        actions = torch.zeros(2, 1, 4)
        old_log_prob = torch.zeros(2, 1)
        old_values = torch.zeros(2, 1)
        rewards = torch.zeros(2, 1)
        terminated = torch.zeros(2, 1, dtype=torch.bool)
        truncated = torch.zeros_like(terminated)
        initial = torch.zeros(1, HIDDEN)
        batch = learner.prepare_batch(
            observations, episode_start, valid, actions, old_log_prob, old_values,
            old_values, rewards, terminated, truncated, burn_in=0,
            initial_actor_hidden=initial, initial_critic_hidden=initial.clone(),
        )
        metrics = learner.update(batch, bc_actor=bc_actor, bc_anchor_weight=0.1)
        self.assertTrue(torch.isfinite(metrics).all())
        self.assertTrue(all(not parameter.requires_grad for parameter in bc_actor.parameters()))


if __name__ == "__main__":
    unittest.main()

