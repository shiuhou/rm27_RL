"""N1/R9-B-C1: one paired, bounded native-retention-gated PPO experiment."""
import argparse
from contextlib import contextmanager
import copy
import fcntl
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys
import time
import traceback
from types import SimpleNamespace
from unittest.mock import patch
import numpy as np
from .asset import ROOT, digest, read_json, write_result
from . import terminal_workflow as workflow
from . import r8_experiment as r8
from . import regional_update_experiment as launcher
from . import rotation_bridge_experiment as instrumented

CONFIG = ROOT/'configs/rm27_asm2_retention_c1.json'
OUT = ROOT/'.agents/runs/n1-r9-b-c1'
OLD = ROOT/'.agents/runs/asm2-terminal/r8'


def configuration():
    exp = read_json(CONFIG)
    cfg, _, _, _ = r8.configuration()
    cfg.pop('r8'); cfg.pop('regional_update', None)
    cfg.update(config_path=str(CONFIG.relative_to(ROOT)), output=str(OUT.relative_to(ROOT)),
               evaluate_every=32768, evaluation_wait_s=86400,
               budget=dict(per_arm_transitions=98304, total_transitions=196608), retention_c1=exp)
    return cfg


def verify(cfg, out=OUT):
    f = workflow.verify_freeze(cfg, out)
    amendment = read_json(out/'integration-amendment.json') if (out/'integration-amendment.json').exists() else None
    for p, h in f['source_pins'].items():
        if digest(ROOT/p) == h: continue
        if (amendment is None or amendment['freeze_sha256'] != digest(out/'freeze.json')
                or amendment['changes'].get(p) != dict(before_sha256=h,after_sha256=digest(ROOT/p))):
            raise ValueError('Frozen pin changed: '+p)
    return f


def freeze():
    cfg = configuration()
    if (OUT/'freeze.json').exists(): return verify(cfg)
    old = read_json(OLD/'freeze.json')
    for p,h in old['source_pins'].items():
        if digest(ROOT/p) != h: raise ValueError('R8 compatibility mismatch: '+p)
    workflow.legacy_inputs(cfg)
    protocol = workflow.development_module(cfg)['load_protocol'](False)[-1]
    archives = {}
    for name in ('training.npz','bridge-validation.npz','training-bank-certification.json'):
        if digest(OLD/name) != old['archives'][name]: raise ValueError(name)
        shutil.copyfile(OLD/name, OUT/name); archives[name] = digest(OUT/name)
    paths = ['src/rm27_asm2/retention_experiment.py','src/rm27_asm2/retention_transaction.py',
             'tests/test_asm2_retention_transaction.py',str(CONFIG.relative_to(ROOT)),
             str((OUT/'authorization.json').relative_to(ROOT)),str((OLD/'A/eval-000000.json').relative_to(ROOT)),
             str((OLD/'A/checkpoint-000000.npz').relative_to(ROOT)),str((OLD/'freeze.json').relative_to(ROOT))]
    pins = dict(old['source_pins']); pins.update({p:digest(ROOT/p) for p in paths})
    write_result(OUT/'freeze.json', dict(config_sha256=digest(CONFIG), archives=archives,source_pins=pins,
        historical_source_pins={},runtime=old['runtime'],budget=cfg['budget'],native_cap=612,
        development_protocol=protocol, baseline_reuse='R8 A zero-dose Fixed A; identical pinned suites and weights',
        constraints='Development only. No new heldout/replays. Native first contact, not recovery/full mission.',
        restart='Both arms one charged update then fresh valid reset restart; no solver-state resume claim.'))
    return verify(cfg)


def reserve_native(out, label, maximum=102):
    with (out/'native.lock').open('a') as lock:
        fcntl.flock(lock,fcntl.LOCK_EX)
        p = out/'native-ledger.json'
        ledger = read_json(p) if p.exists() else dict(charged=0, cap=612, groups={})
        if ledger['charged'] >= 612 or ledger['groups'].get(label,0) >= maximum:
            raise RuntimeError('Native budget exhausted')
        ledger['charged'] += 1; ledger['groups'][label] = ledger['groups'].get(label,0)+1
        workflow.write_json(p,ledger)
        return ledger['charged']


@contextmanager
def native_budget(cfg,out,label):
    from . import terminal_native_eval as native
    from .backward_frontier import Capture
    original = native.rollout
    (out/'native-records').mkdir(exist_ok=True)
    goal = native.load_evaluation_inputs(ROOT/cfg['task_config'])[-1]
    def observe(plant,state,motors,targets,command,horizon,limits):
        index = reserve_native(out,label)
        folder = out/'native-records'/f'{index:04d}'; folder.mkdir(exist_ok=False)
        write_result(folder/'started.json',dict(label=label,horizon_s=horizon,initial_state=np.asarray(state).tolist(),
            motor_thrust_N=np.asarray(motors).tolist(),motor_target_N=np.asarray(targets).tolist()))
        with Capture(plant,dict(state=state,motor_thrust_N=motors,motor_target_N=targets)) as capture:
            result,trace = original(plant,state,motors,targets,command,horizon,limits)
        with (folder/'physics.npz').open('xb') as f:
            np.savez_compressed(f,states=np.array(capture.states),motor_thrust_N=np.array(capture.motors),
                motor_target_N=np.array(capture.targets),sample_times_s=np.array(capture.times),
                ctbr_N_rad_s=np.array(capture.commands),control_times_s=np.array(capture.command_times),
                allocated_motor_target_N=np.array(capture.allocated),dt=plant.dt)
        native.save_replay(folder/'replay.npz',label+'-'+str(index),trace,result,goal,
            native.target_mesh(plant,plant.spec.legal_targets),plant.profile.policy_dt_s)
        write_result(folder/'contacts.json',capture.contacts)
        result['native_record'] = str(folder.relative_to(ROOT)); write_result(folder/'outcome.json',result)
        return result,trace
    with patch.object(native,'rollout',observe): yield


def filtered_module(cfg):
    module = ORIGINAL_MODULE(cfg)
    load = module['load_protocol']
    def subset(flag):
        loaded = list(load(flag)); indices, protocol = loaded[-2:]
        selected = [j for j,r in enumerate(protocol['rows']) if r['phase'] in ('braking','terminal')]
        protocol = copy.deepcopy(protocol)
        protocol['rows'] = [protocol['rows'][j] for j in selected]
        protocol['denominators'] = dict(rotation=0,braking=36,terminal=30)
        protocol['scope'] = 'Retention subset only; rotation omitted, earlier uses separate 36-case bridge bank.'
        loaded[-2:] = [np.asarray(indices)[selected],protocol]
        if len(selected) != 66: raise ValueError('Retention denominator changed')
        return tuple(loaded)
    module['load_protocol'] = subset
    return module

ORIGINAL_MODULE = workflow.development_module
ORIGINAL_EVALUATE = workflow.native_evaluate


def evaluate(cfg,out,request):
    destination = ROOT/request['output']; cp = ROOT/request['checkpoint']
    n = int(destination.stem.split('-')[-1]); arm = destination.parent.name
    if destination.exists(): return read_json(destination)
    if n == 0:
        with np.load(cp.with_suffix('.npz')) as a, np.load(OLD/'A/checkpoint-000000.npz') as b:
            if set(a.files) != set(b.files): raise ValueError('Baseline actor schema mismatch')
            for k in b.files:
                if k != 'checkpoint_sha256': np.testing.assert_array_equal(a[k],b[k])
        report = copy.deepcopy(read_json(OLD/'A/eval-000000.json'))
        report.update(checkpoint_sha256=digest(cp),weights_sha256=digest(cp.with_suffix('.npz')),
            archived_zero_dose_reuse=str((OLD/'A/eval-000000.json').relative_to(ROOT)))
        report['development']['actor'].update(checkpoint_sha256=report['checkpoint_sha256'],weights_sha256=report['weights_sha256'])
        workflow.write_json(destination,report); return report
    if n not in (32768,65536,98304) or arm not in ('A','B'): raise ValueError('Unregistered endpoint')
    from .rotation_bridge_diagnostics import native_transition_diagnostics
    d = cfg['diagnostics']
    with native_budget(cfg,out,f'{arm}-{n}'), patch.object(workflow,'development_module',filtered_module), native_transition_diagnostics(ROOT/d['transition_protocol'],d['transition_protocol_sha256']):
        return ORIGINAL_EVALUATE(cfg,out,request)


def docker_command(cfg,out,command):
    with patch.object(launcher,'verify_freeze',verify):
        args = launcher.docker_command(cfg,out,command)
    args[args.index('rm27-asm2-regional-update')] = 'rm27-asm2-r9b-c1'
    args[args.index('rm27_asm2.regional_update_experiment')] = 'rm27_asm2.retention_experiment'
    return args


def run(cfg):
    def launch(command,**kw): return subprocess.Popen(docker_command(cfg,OUT,command),**kw)
    with patch.object(workflow,'subprocess',SimpleNamespace(Popen=launch,STDOUT=subprocess.STDOUT)), patch.object(workflow,'native_evaluate',evaluate):
        workflow.host_run(cfg,OUT)


def train(cfg,arm,resume,stop_updates):
    from isaaclab.app import AppLauncher
    app = AppLauncher(headless=True); code = 0
    try:
        import torch
        from .retention_transaction import install
        from .rotation_bridge_metrics import install_metrics
        folder = OUT/arm
        cp = torch.load(folder/'resume.pt',map_location='cpu',weights_only=True) if resume else {}
        with instrumented.training_budget(), install(folder,arm,resume), install_metrics(folder,
                completed_transitions=cp.get('completed_transitions',0),updates=cp.get('workflow_updates',0)):
            workflow.train(cfg,OUT,arm,resume,stop_updates)
    except Exception: traceback.print_exc(); code=2
    sys.stdout.flush(); sys.stderr.flush(); os._exit(code)


def main():
    p=argparse.ArgumentParser();p.add_argument('command',choices=['freeze','run','train'])
    p.add_argument('--workflow-config');p.add_argument('--arm',choices=['A','B']);p.add_argument('--resume',action='store_true');p.add_argument('--stop-updates',type=int,default=0)
    a=p.parse_args()
    if a.command=='freeze': freeze();return
    cfg=configuration();verify(cfg)
    if a.command=='run': run(cfg)
    else: train(cfg,a.arm,a.resume,a.stop_updates)
if __name__=='__main__':main()
