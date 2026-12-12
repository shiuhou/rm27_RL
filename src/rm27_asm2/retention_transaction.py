"""Complete learner transactions; environment, RNG and consumed budget are excluded."""
from contextlib import contextmanager
import copy
import hashlib
import json
import random
from unittest.mock import patch
import numpy as np

FIELDS = {'actor': 'actor', 'critic': 'critic', 'value_normalizer': 'normalizer',
          'actor_optimizer': 'actor_opt', 'critic_optimizer': 'critic_opt'}


def fingerprint(value):
    import torch
    h = hashlib.sha256()
    def add(x):
        if isinstance(x, torch.Tensor):
            x = x.detach().cpu().contiguous()
            h.update(str((x.dtype, tuple(x.shape))).encode()); h.update(x.numpy().tobytes())
        elif isinstance(x, np.ndarray):
            h.update(str((x.dtype, x.shape)).encode()); h.update(x.tobytes())
        elif isinstance(x, dict):
            for k in sorted(x, key=str): add(k); add(x[k])
        elif isinstance(x, (list, tuple)):
            h.update(str(type(x)).encode())
            for y in x: add(y)
        else: h.update(repr(x).encode())
    add(value)
    return h.hexdigest()


def snapshot(ppo):
    return copy.deepcopy({k: getattr(ppo, v).state_dict() for k, v in FIELDS.items()})


def restore(ppo, state):
    if set(state) != set(FIELDS):
        raise ValueError('Complete learner required, including both Adam states and ValueNorm')
    for key, attr in FIELDS.items(): getattr(ppo, attr).load_state_dict(copy.deepcopy(state[key]))
    if fingerprint(snapshot(ppo)) != fingerprint(state): raise RuntimeError('Learner restore mismatch')


def retention(report):
    c = report['development']['cohorts']
    return all(c[k]['episodes'] == n and c[k]['qualified'] >= q and c[k]['safety_failures'] == 0
               for k, n, q in [('braking', 36, 32), ('terminal', 30, 27)])


@contextmanager
def install(folder, arm, resume):
    import torch
    from simpleflight_lab.ppo import PPO
    from . import terminal_workflow as workflow
    original_init, original_collect, original_rank = PPO.__init__, PPO.collect, workflow.ranking
    live = {}
    accepted = torch.load(folder/'accepted.pt', weights_only=True, map_location='cpu') if resume else None
    collect_count = 0
    def init(self, *args, **kwargs):
        original_init(self, *args, **kwargs); live['ppo'] = self
    def collect(self, env, obs):
        nonlocal collect_count
        live['env'] = env; collect_count += 1
        return original_collect(self, env, obs)
    def continuity():
        ppo = live['ppo']
        d = dict(python=random.getstate(), numpy=np.random.get_state(), torch=torch.get_rng_state(),
                 cuda=torch.cuda.get_rng_state_all(), episode_return=ppo.episode_return,
                 episode_ticks=ppo.episode_ticks, rollout=ppo.rollout, collect_count=collect_count)
        if 'env' in live:
            e = live['env']
            d.update(state=e.state, motors=e.sim.thrust, targets=e.sim.targets,
                     ticks=e.episode_ticks, rows=e.active_row, sampler=e.sampler.state_dict())
        return fingerprint(d)
    def rank(report, bridge=None):
        nonlocal accepted
        ppo = live['ppo']; before = fingerprint(snapshot(ppo)); continuity_before = continuity()
        request = json.loads((folder/'evaluation-request.json').read_text())
        checkpoint = request['checkpoint']
        passed = retention(report)
        if accepted is None:
            if not passed: raise RuntimeError('Initial Fixed A retention failed')
            accepted = dict(learner=snapshot(ppo), checkpoint=checkpoint, result=request['output'])
            decision = 'INITIAL'
        elif arm == 'A' or passed:
            accepted = dict(learner=snapshot(ppo), checkpoint=checkpoint, result=request['output'])
            decision = 'CONTROL_KEEP' if arm == 'A' else 'ACCEPT'
        else:
            restore(ppo, accepted['learner']); decision = 'ROLLBACK'
        after = fingerprint(snapshot(ppo))
        if continuity() != continuity_before: raise RuntimeError('Transaction changed environment/RNG/rollout')
        tmp = folder/'accepted.tmp'; torch.save(accepted, tmp); tmp.replace(folder/'accepted.pt')
        record = dict(candidate=checkpoint, decision=decision, retention_passed=passed,
                      accepted_checkpoint=accepted['checkpoint'], accepted_result=accepted['result'],
                      learner_before=before, learner_after=after, continuity_unchanged=True,
                      fresh_collections_in_process=collect_count)
        with (folder/'transactions.jsonl').open('a') as f: f.write(json.dumps(record)+'\n')
        return original_rank(report, bridge)
    with patch.object(PPO, '__init__', init), patch.object(PPO, 'collect', collect), patch.object(workflow, 'ranking', rank):
        yield
