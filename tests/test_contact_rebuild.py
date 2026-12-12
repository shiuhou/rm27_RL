"""Zero-update regression checks for full-approach research preparation."""
import tempfile
import unittest
from pathlib import Path
import numpy as np
import torch
from rm27_asm2.contact_environment import CTBRActionConfig, PlatformSpec
from rm27_asm2.contact_recipes import WorldFrameRecipe
from rm27_asm2.contact_reward import RewardConfig, reward_step, reward_potential
from rm27_asm2.contact_search import ContactSearchModel
from rm27_asm2.flight import allocate_ctbr
from rm27_asm2.s4_pipeline import CheckpointStore, proxy_summary
from simpleflight_lab.ppo import PPO, compute_gae


class PreparationRegressionTests(unittest.TestCase):
    def test_terminal_observation_survives_automatic_reset(self):
        from dataclasses import replace
        from rm27_asm2.contact_environment import ContactEnvironment, ContactTaskSpec, EpisodeRecipe
        task = replace(ContactTaskSpec.m2_default(), horizon_s=.005)
        env = ContactEnvironment.asm2((EpisodeRecipe("one-step"),), task=task)
        initial = env.reset()["policy"].clone()
        reset, _, terminated, truncated, info = env.step(np.zeros((1, 4)))
        self.assertFalse(terminated.item())
        self.assertTrue(truncated.item())
        torch.testing.assert_close(reset["policy"], initial)
        self.assertFalse(torch.equal(info["terminal_observation"]["policy"], reset["policy"]))

    def test_surrogate_force_has_only_gravity_and_body_thrust(self):
        m=ContactSearchModel(WorldFrameRecipe("check","uphill","train",0.,.3,.2,.3))
        pos,vel,r,w,motors=m.initial(1)
        motors[:]=m.profile.hover_motor_thrust_N
        before=vel.copy()
        thrust=motors.sum()
        expected=m.gravity+r[0,:,2]*thrust/m.profile.mass_kg
        m.integrate(pos,vel,r,w,motors,motors.copy())
        np.testing.assert_allclose((vel-before)[0]/m.dt,expected,atol=1e-12)

    def test_rate_allocation_and_motor_filter(self):
        m=ContactSearchModel(WorldFrameRecipe("check","uphill","train",0.,.3,.2,.3))
        for axis in range(3):
            for sign in (-1.,1.):
                command=np.array([[m.profile.hover_thrust_N,0,0,0.]])
                command[0,axis+1]=sign*.1
                target,clipped=allocate_ctbr(m.profile,command,np.zeros((1,3)),rate_limit_override_rad_s=6)
                self.assertFalse(clipped[0])
                torque=(target@m.profile.mixer.T)[0,1:]
                accel=m.inverse_inertia@torque
                self.assertAlmostEqual(accel[axis],sign*.1*m.profile.rate_gain_per_s)
                pos,vel,r,w,motors=m.initial(1)
                start=motors.copy()
                m.integrate(pos,vel,r,w,motors,target)
                expected=start+(target-start)*(-np.expm1(-m.dt/m.profile.motor_time_constant_s))
                np.testing.assert_allclose(motors,expected,atol=1e-14)

    def test_candidate_shaping_telescopes_for_every_terminal_outcome(self):
        cfg=RewardConfig.finite_horizon_candidate()
        platform=PlatformSpec.m2_inclined_27p5()
        ref=np.array([0.,0.,-.01986282])
        states=[dict(position=np.array([.1,0,z]),rotation=np.eye(3),velocity=np.zeros(3),body_rate=np.zeros(3))
                for z in (.4,.3,.2,.6)]
        for outcome in ("MISS","CRASH","SUCCESS"):
            result={"outcome":outcome,"reason":"OTHER"}
            if outcome=="SUCCESS":
                result["metrics"]=dict(alignment_deg=8.,normal_approach_speed_m_s=.35,body_rate_rad_s=1.5)
            # Remove outcome bonus using the same zero-motion terminal reward.
            rewards=[reward_step(a,b,done=i==2,scorer_result=result if i==2 else None,
                                platform=platform,config=cfg,airframe_reference_body_m=ref)
                     for i,(a,b) in enumerate(zip(states,states[1:]))]
            endpoint=reward_step(states[-1],states[-1],done=True,scorer_result=result,
                                platform=platform,config=cfg,airframe_reference_body_m=ref)
            bonus=endpoint+reward_potential(states[-1],platform,cfg,ref)+cfg.step_cost
            self.assertAlmostEqual(sum(rewards)-bonus+3*cfg.step_cost,
                                   -reward_potential(states[0],platform,cfg,ref))
        self.assertEqual(cfg.gamma,1.)
        self.assertEqual(RewardConfig().gamma,.995)
        self.assertFalse(RewardConfig().terminal_potential_zero)

    def test_gae_terminal_and_rollout_bootstrap_are_distinct(self):
        reward=torch.tensor([[[1.]],[[2.]],[[3.]]])
        value=torch.tensor([[[.5]],[[.6]],[[.7]]])
        done=torch.tensor([[[False]],[[True]],[[False]]])
        advantage,returns=compute_gae(reward,done,value,torch.tensor([[4.]]),gamma=1.,lmbda=1.)
        # Terminal at index 1 blocks the next reset world's return.
        torch.testing.assert_close(returns,torch.tensor([[[3.]],[[2.]],[[7.]]]))
        torch.testing.assert_close(advantage,returns-value)

    def test_checkpoint_preserves_normalizer_and_value_without_update(self):
        torch.set_num_threads(1)
        obs={k:torch.zeros(2,22) for k in ("policy","critic")}
        learner=PPO(obs,.6)
        learner.normalizer.update(torch.tensor([[2.],[6.]]))
        before=learner.normalizer.denormalize(learner.critic(obs["critic"])).detach()
        with tempfile.TemporaryDirectory() as directory:
            path=Path(directory)/"zero_updates.pt"
            CheckpointStore().save(path,learner,observation_variant="baseline",
                                  action_config=CTBRActionConfig.s4_wide(),proxy_meta=proxy_summary(),
                                  dry_run=True,training_transitions=0)
            restored=PPO(obs,.6)
            metadata=CheckpointStore().load(path,restored)
            after=restored.normalizer.denormalize(restored.critic(obs["critic"])).detach()
            torch.testing.assert_close(before,after)
            self.assertEqual(metadata["training_transitions"],0)
            for key,val in learner.normalizer.state_dict().items():
                torch.testing.assert_close(val,restored.normalizer.state_dict()[key])
