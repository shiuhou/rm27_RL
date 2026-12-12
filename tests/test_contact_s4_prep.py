import unittest
import runpy
from unittest import mock

import numpy as np
import torch

from rm27_asm2.contact_environment import CTBRActionConfig, ContactEnvironment, PlatformSpec
from rm27_asm2.contact_proxy import proxy_summary
from rm27_asm2.contact_reward import counterexample_report
from rm27_asm2.contact_scorer_v2 import ContactScorerV2Config
from rm27_asm2.contact_recipes import WorldFrameRecipe
from rm27_asm2.s4_pipeline import (DEFAULT_REVERSE_CURRICULUM, ReverseCurriculumSampler,
                                    ProxyVectorEnvironment, summarize_outcomes, wilson_interval)
from simpleflight_lab.ppo import GAMMA


class S4PreparationTests(unittest.TestCase):
    def test_p0_scorer_is_frozen(self):
        config = ContactScorerV2Config()
        self.assertEqual(config.status, "FROZEN")
        self.assertEqual(config.load_confirm_steps, 3)
        self.assertAlmostEqual(config.first_load_delay_s, .001)
        self.assertAlmostEqual(config.t_end_s, 3.0)
        self.assertAlmostEqual(config.alignment_max_deg, 8.0)

    def test_action_bounds_and_diagnostic_observation(self):
        config = CTBRActionConfig.s4_wide()
        self.assertEqual(config.rate_limit_rad_s, 6.0)
        self.assertEqual((config.thrust_factor_min, config.thrust_factor_max), (.2, 2.5))
        env = ContactEnvironment.asm2(action_config=config, observation_variant="diagnostic")
        self.assertEqual(tuple(env.observation()["policy"].shape), (1, 27))
        self.assertEqual(env.backend.action_config, config)
        self.assertEqual(type(env._scorer).__name__, "ContactScorerV2")

    def test_zero_collective_action_maps_to_hover_for_both_action_profiles(self):
        for config in (CTBRActionConfig.baseline(), CTBRActionConfig.s4_wide()):
            env = ContactEnvironment.asm2(action_config=config)
            normalized, _ = env.backend.set_action(np.zeros(4))
            self.assertAlmostEqual(float(normalized[3]), 0.0)
            self.assertTrue(np.allclose(env.backend.data.ctrl,
                                        env.backend.profile.hover_motor_thrust_N))

            for u, factor in ((-.5, (1 + config.thrust_factor_min) / 2),
                              (.5, (1 + config.thrust_factor_max) / 2),
                              (-1., config.thrust_factor_min), (1., config.thrust_factor_max)):
                raw = np.sign(u) * 25. if abs(u) == 1 else np.arctanh(u)
                env.backend.set_action(np.array([0., 0., 0., raw]))
                self.assertAlmostEqual(env.backend.data.ctrl.sum(), env.backend.profile.hover_thrust_N * factor)

    def test_curriculum_gate_requires_new_full_success_window(self):
        gate = runpy.run_path(".agents/runs/s4-prep/run_s4_ppo.py")["_curriculum_gate"]
        self.assertEqual(gate(["SUCCESS"] * 31, 0)[0], 0)
        self.assertEqual(gate(["MISS"] * 25 + ["SUCCESS"] * 7, 0)[0], 0)
        self.assertEqual(gate(["MISS"] * 24 + ["SUCCESS"] * 8, 0)[0], 1)
        self.assertEqual(gate([], 1)[0], 1)
        self.assertEqual(gate(["SUCCESS"] * 32 + ["CRASH"] * 32, 1)[0], 1)

    def test_ppo_budget_tail_excludes_inactive_workers(self):
        from simpleflight_lab.ppo import PPO
        class TwoWorlds:
            episode_budget = 2
            step_error_m = 0.
            active = [True, True]
            ticks = 0

            def step(self, actions):
                self.ticks += 1
                self.active = [False, self.ticks < 3]
                return obs, torch.ones(2), torch.tensor([True, self.ticks >= 3]), torch.zeros(2, dtype=torch.bool), []

        obs = {name: torch.zeros(2, 22) for name in ("policy", "critic")}
        learner = PPO(obs, initial_std=.6)
        learner.collect(TwoWorlds(), obs)
        self.assertEqual(int(learner.valid_transitions.sum()), 4)
        self.assertTrue(torch.isfinite(learner.update()).all())

    def test_proxy_manifest_is_training_disabled(self):
        summary = proxy_summary()
        self.assertFalse(summary["training_allowed"])
        self.assertEqual(summary["entry_count"], 3521)
        self.assertEqual(summary["group_counts"]["contact_front"], 14)
        self.assertEqual(summary["group_counts"]["contact_rear"], 1)

    def test_reward_counterexamples(self):
        self.assertTrue(counterexample_report()["all_pass"])

    def test_reward_gamma_matches_ppo(self):
        from rm27_asm2.contact_reward import RewardConfig, reward_potential, reward_step
        from rm27_asm2.contact_environment import PlatformSpec
        config = RewardConfig()
        self.assertAlmostEqual(config.gamma, GAMMA)
        platform = PlatformSpec.m2_inclined_27p5()
        reference = np.array([0., 0., -.01986282])
        state = {"position": platform.surface_center_m + platform.normal_world * .2,
                 "velocity": np.zeros(3), "rotation": platform.rotation,
                 "body_rate": np.zeros(3)}
        expected = config.gamma * reward_potential(state, platform, config, reference) \
            - reward_potential(state, platform, config, reference) - config.step_cost
        self.assertAlmostEqual(reward_step(state, state, done=False, scorer_result=None,
                                            platform=platform, config=config,
                                            airframe_reference_body_m=reference), expected)

    def test_step_terminates_at_confirmed_crash_and_trace_is_reproducible(self):
        env = ContactEnvironment.asm2()
        state = np.r_[np.zeros(3), [1., 0., 0., 0.], np.zeros(6)]
        row = {
            "group": "body", "other_geom": "m2_platform", "distance_m": -.01,
            "position_world_m": [0., 0., 0.],
            "normal_other_to_drone_world": [0., 0., 1.],
            "relative_velocity_world_m_s": [0., 0., 0.],
            "impulse_on_drone_world_Ns": [0., 0., 0.],
        }
        samples = [(tick, state.copy(), [row]) for tick in range(1, env.backend.substeps + 1)]
        with mock.patch.object(env.backend, "set_action", return_value=(np.zeros(4), False)), \
             mock.patch.object(env.backend, "state", return_value=state.copy()), \
             mock.patch.object(env.backend, "step_control", return_value=samples):
            _, _, terminated, truncated, info = env.step(np.zeros((1, 4)))
        self.assertTrue(bool(terminated.item()))
        self.assertFalse(bool(truncated.item()))
        self.assertEqual(info["final_result"]["outcome"], "CRASH")
        replay = env._scorer.evaluate(env.last_episode_trace)
        self.assertEqual(replay, info["final_result"])
        self.assertEqual(len(env.last_episode_trace), env.backend.substeps)

    def test_curriculum_and_wilson_reporting(self):
        self.assertEqual([stage.name for stage in DEFAULT_REVERSE_CURRICULUM],
                         ["terminal_ignition", "near_board", "witness_neighborhood", "approach"])
        self.assertEqual(wilson_interval(0, 16)[0], 0.0)
        report = summarize_outcomes([{"outcome": "SUCCESS"}, {"outcome": "MISS"}])
        self.assertEqual(report["denominator"], 2)
        self.assertEqual(report["counts"]["SUCCESS"], 1)

    def test_curriculum_recomputes_upstream_offset_and_supports_stage_ratios(self):
        world = WorldFrameRecipe("curriculum", "test", "train", 0., .30, .20, .30)
        platform = PlatformSpec.m2_inclined_27p5()
        sampler = ReverseCurriculumSampler([world], platform, seed=7,
                                           stage_ratios={"near_board": 1.0})
        recipe = sampler.sample()
        self.assertTrue(.03 <= recipe.standoff_m <= .10)
        self.assertLess(float(np.linalg.norm(recipe.tangent_offset_m)), .08)
        self.assertEqual(sampler.sample("approach").recipe_id.endswith("__approach"), True)

    def test_process_worker_returns_reset_observation_after_horizon(self):
        world = WorldFrameRecipe("process-reset", "test", "train", 0., .05, .20, .30)
        sampler = ReverseCurriculumSampler([world], PlatformSpec.m2_inclined_27p5(),
                                           seed=19, stage_ratios={"near_board": 1.0})
        environment = ProxyVectorEnvironment(1, observation_variant="baseline",
                                             action_config=CTBRActionConfig.s4_wide(),
                                             sampler=sampler, output_dir=".agents/runs/s4-prep",
                                             parallel_backend="process")
        try:
            observation = environment.observation()
            final_info = None
            for _ in range(600):
                observation, _, terminated, truncated, final_info = environment.step(torch.zeros((1, 4)))
                if bool(terminated.item() or truncated.item()):
                    break
            self.assertIsNotNone(final_info)
            self.assertIsNotNone(final_info[0].get("final_result"))
            self.assertTrue(np.isfinite(observation["policy"].numpy()).all())
        finally:
            environment.close()


if __name__ == "__main__":
    unittest.main()
