"""CPU-only transaction preflight; synthetic tensors are not environment transitions."""
import copy
import json
from pathlib import Path
import tempfile
import unittest
import numpy as np
import torch
from simpleflight_lab.ppo import PPO, log_prob
from rm27_asm2.asset import ROOT
from rm27_asm2 import terminal_workflow as workflow
from rm27_asm2.retention_transaction import FIELDS, fingerprint, snapshot, restore, install, retention
from rm27_asm2.retention_experiment import reserve_native, filtered_module, configuration
from rm27_asm2.rotation_bridge_experiment import TransitionLedger

PARENT=ROOT/'.agents/runs/asm2-terminal/resumable-comparison/A/checkpoint-196608.pt'


def learner():
    torch.manual_seed(42722)
    p=PPO({k:torch.zeros(1,45) for k in ('policy','critic')},1.)
    saved=torch.load(PARENT,map_location='cpu',weights_only=True)
    restore(p,{k:saved[k] for k in FIELDS})
    assert p.actor_opt.state and p.critic_opt.state
    for opt in (p.actor_opt,p.critic_opt):
        for group in opt.param_groups: group['fused']=False
    x=torch.linspace(-1,1,64*45).reshape(64,1,45)
    with torch.no_grad():
        mean=p.actor(x);a=mean+torch.linspace(-1,1,256).reshape(64,1,4)*p.actor.log_std.exp()
        p.rollout={k:x.clone() for k in ('policy','critic')}
        p.rollout.update(action=a,value=p.critic(x),log_prob=log_prob(a,mean,p.actor.log_std),
            reward=torch.zeros(64,1,1),done=torch.zeros(64,1,1,dtype=torch.bool),
            advantage=torch.linspace(-2,2,64).reshape(64,1),**{'return':torch.linspace(-1,1,64).reshape(64,1,1)})
    return p


def report(passed):
    return dict(development=dict(cohorts={
        'braking':dict(episodes=36,qualified=35 if passed else 31,safety_failures=0),
        'terminal':dict(episodes=30,qualified=30,safety_failures=0),
        'rotation':dict(episodes=0,qualified=0,safety_failures=0)},rotation_order={}))
BRIDGE=dict(gate=dict(braking_qualified=32,terminal_qualified=27))


def request(folder,n):
    (folder/'evaluation-request.json').write_text(json.dumps(dict(checkpoint=f'checkpoint-{n}.pt',output=f'eval-{n}.json')))


class TransactionTests(unittest.TestCase):
    def test_actual_parent_restore_and_rng_buffer_isolation(self):
        p=learner(); accepted=snapshot(p)
        torch.manual_seed(52);p.update();p.normalizer.update(torch.tensor([[2.],[3.]]))
        self.assertNotEqual(fingerprint(snapshot(p)),fingerprint(accepted))
        before=fingerprint(dict(rng=torch.get_rng_state(),rollout=p.rollout,ticks=p.episode_ticks))
        restore(p,accepted)
        self.assertEqual(fingerprint(snapshot(p)),fingerprint(accepted))
        self.assertEqual(before,fingerprint(dict(rng=torch.get_rng_state(),rollout=p.rollout,ticks=p.episode_ticks)))
        with self.assertRaises(ValueError):restore(p,{'actor':accepted['actor']})

    def test_hook_rejection_acceptance_and_resume(self):
        with tempfile.TemporaryDirectory() as d:
            folder=Path(d)
            with install(folder,'B',False):
                p=learner();initial=fingerprint(snapshot(p));request(folder,0);workflow.ranking(report(True),BRIDGE)
                torch.manual_seed(73);p.update();request(folder,32768)
                before=torch.get_rng_state().clone();workflow.ranking(report(False),BRIDGE)
                self.assertTrue(torch.equal(before,torch.get_rng_state()));self.assertEqual(initial,fingerprint(snapshot(p)))
                p.update();p.normalizer.update(torch.tensor([[1.],[4.]]));accepted=fingerprint(snapshot(p))
                request(folder,65536);workflow.ranking(report(True),BRIDGE)
                self.assertEqual(accepted,fingerprint(snapshot(p)))
            with install(folder,'B',True):
                p=learner();p.update();request(folder,98304);workflow.ranking(report(False),BRIDGE)
                self.assertEqual(accepted,fingerprint(snapshot(p)))
            rows=[json.loads(x) for x in (folder/'transactions.jsonl').read_text().splitlines()]
            self.assertEqual([x['decision'] for x in rows],['INITIAL','ROLLBACK','ACCEPT','ROLLBACK'])
            self.assertEqual(rows[-1]['accepted_checkpoint'],'checkpoint-65536.pt')

    def test_control_update_parity_and_gate_independence(self):
        a=learner();torch.manual_seed(79);a.update()
        with tempfile.TemporaryDirectory() as d:
            folder=Path(d)
            with install(folder,'A',False):
                b=learner();request(folder,0);workflow.ranking(report(True),BRIDGE)
                torch.manual_seed(79);b.update();request(folder,32768);workflow.ranking(report(False),BRIDGE)
            self.assertEqual(fingerprint(snapshot(a)),fingerprint(snapshot(b)))
        x=report(True);x['bridge']={'qualified':0};self.assertTrue(retention(x))
        x['development']['cohorts']['terminal']['safety_failures']=1;self.assertFalse(retention(x))

    def test_monotonic_training_and_native_caps(self):
        with tempfile.TemporaryDirectory() as d:
            out=Path(d);ledger=TransitionLedger(out,'fixture',dict(per_arm_transitions=1024,total_transitions=2048))
            ledger.reserve('A',1024);ledger.settle('A',0.,None,True)
            p=learner();s=snapshot(p);p.update();restore(p,s)
            self.assertEqual(ledger.data['arms']['A']['transitions'],1024)
            with self.assertRaises(Exception):ledger.reserve('A',1024)
            ledger.close()
            for group in range(6):
                for _ in range(102):reserve_native(out,str(group))
            self.assertEqual(json.loads((out/'native-ledger.json').read_text())['charged'],612)
            with self.assertRaises(RuntimeError):reserve_native(out,'extra')
            self.assertEqual(json.loads((out/'native-ledger.json').read_text())['charged'],612)

    def test_fresh_collection_after_restore(self):
        from types import SimpleNamespace
        p=learner(); accepted=snapshot(p);p.update();restore(p,accepted)
        class TensorEnv:
            step_error_m=torch.zeros(1)
            calls=0
            def step(self,action):
                self.calls+=1
                obs={k:torch.full((1,45),self.calls/100.) for k in ('policy','critic')}
                return obs,torch.tensor([self.calls/100.]),torch.zeros(1,dtype=torch.bool),torch.zeros(1,dtype=torch.bool),{}
        env=TensorEnv()
        for key in ('policy','critic','action','value','log_prob','advantage','return'):p.rollout[key].fill_(float('nan'))
        p.collect(env,{k:torch.zeros(1,45) for k in ('policy','critic')})
        self.assertEqual(env.calls,64)
        for value in p.rollout.values():self.assertTrue(torch.isfinite(value).all())
        with torch.no_grad():
            expected=log_prob(p.rollout['action'],p.actor(p.rollout['policy']),p.actor.log_std)
        torch.testing.assert_close(expected,p.rollout['log_prob'])

if __name__=='__main__':unittest.main()
