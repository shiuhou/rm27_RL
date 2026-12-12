import unittest

import numpy as np
import torch

from rm27_asm2.contact_environment import PlatformSpec
from rm27_asm2.contact_reward import RewardConfig, contact_excess_cost, counterexample_report, reward_step, reward_potential
from simpleflight_lab.ppo import PPO


class RoundThreeTests(unittest.TestCase):
    def test_ordering_and_long_approach(self):
        report = counterexample_report()
        self.assertTrue(report["all_pass"], report)
        self.assertGreater(report["discounted_returns"]["boundary_success_500_steps"], 1.)

    def test_failed_terminals_keep_current_potential(self):
        platform, config = PlatformSpec.m2_inclined_27p5(), RewardConfig()
        ref = np.zeros(3)
        state = dict(rotation=platform.rotation, velocity=np.zeros(3), body_rate=np.zeros(3),
                     position=platform.surface_center_m + platform.normal_world * .4)
        for result, cost in (({"outcome": "MISS"}, 0), ({"outcome": "TIMEOUT"}, config.timeout_penalty),
                             ({"outcome": "MISS", "reason": "NO_DESIGNATED_TOUCH"}, config.timeout_penalty),
                             ({"outcome": "CRASH"}, config.crash_penalty)):
            actual = reward_step(state, state, done=True, scorer_result=result, platform=platform,
                                 config=config, airframe_reference_body_m=ref)
            expected = (config.gamma - 1) * reward_potential(state, platform, config, ref)
            self.assertAlmostEqual(actual, expected - cost - config.step_cost)

    def test_all_five_excess_terms(self):
        platform = PlatformSpec.m2_inclined_27p5()
        base = dict(normal_approach_speed_m_s=.2, tangential_speed_m_s=.1, alignment_deg=0.,
                    body_rate_rad_s=0., platform_position_m=[0., 0., 0.])
        self.assertEqual(contact_excess_cost(base, platform), 0.)
        for key, value in (("normal_approach_speed_m_s", .01), ("normal_approach_speed_m_s", .36),
                           ("tangential_speed_m_s", .26), ("alignment_deg", 8.1),
                           ("body_rate_rad_s", 1.6), ("platform_position_m", [0., .12, 0.])):
            self.assertGreater(contact_excess_cost({**base, key: value}, platform), 0.)

    def test_transition_budget_tail(self):
        obs = {k: torch.zeros(16, 22) for k in ("policy", "critic")}
        class Worlds:
            step_error_m = 0.
            calls = 0

            def step(self, actions):
                self.calls += 1
                return obs, torch.zeros(16), torch.zeros(16, dtype=torch.bool), torch.zeros(16, dtype=torch.bool), []

        env = Worlds()
        learner = PPO(obs, initial_std=.6, learning_rate=.00015)
        learner.collect(env, obs, steps=40)
        self.assertEqual(env.calls * 16, 640)
        self.assertEqual(learner.collected_rollout["value"].shape, (40, 16, 1))
        self.assertTrue(torch.isfinite(learner.update()).all())
