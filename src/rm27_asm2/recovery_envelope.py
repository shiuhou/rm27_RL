"""Measured synthetic recovery sensitivities, with frozen parent and scorer.

This is not a true source suffix: only selected state groups are transplanted.
All source clocks remain provenance; the declared local clock starts at zero.
"""
from __future__ import annotations

import argparse
import copy
import time
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import torch

from . import local_recovery as local
from .asset import ROOT, digest
from .recovery_native import NativeBranch, _before
from .flight_suite import PositionController, flight_settings
from .recurrent_full_task import RecurrentActor

BASE = ROOT / '.agents/runs/recovery-local-20261130'
OUT = BASE / 'residual-v1'
CONFIG = ROOT / 'configs/rm27_asm2_recovery_envelope.json'
PARENT = BASE / 'correction/correction0256.pt'
FACTORS = ('velocity', 'body_rate', 'orientation', 'actuator', 'coupled')


def transplanted_state(anchor, source, factor):
    """Keep complete measured vectors/bundles; no hidden component extrema."""
    if factor not in FACTORS:
        raise ValueError('Unregistered factor')
    state = np.array(anchor['snapshot']['state13'], dtype=float)
    measured = np.array(source['state13'], dtype=float)
    motors = np.array(anchor['snapshot']['actual_motors'], dtype=float)
    held = np.array(anchor['snapshot']['held_targets'], dtype=float)
    previous = np.array(anchor['snapshot']['predecessor_ctbr'], dtype=float)
    for group, part in [('velocity', slice(7, 10)), ('body_rate', slice(10, 13)),
                        ('orientation', slice(3, 7))]:
        if factor in (group, 'coupled'):
            state[part] = measured[part]
    if factor in ('actuator', 'coupled'):
        motors = np.array(source['actual_motor_thrust_N'], dtype=float)
        held = np.array(source['held_motor_targets_N'], dtype=float)
        previous = np.array(source['previous_accepted_ctbr'], dtype=float)
    return state, motors, held, previous


def validate_boundary(state, motors, held, previous, profile):
    if state.shape != (13,) or not np.isfinite(state).all():
        raise ValueError('Invalid state13')
    if not np.isclose(np.linalg.norm(state[3:7]), 1., rtol=0, atol=1e-8):
        raise ValueError('Nonunit quaternion')
    for value in (motors, held):
        if value.shape != (4,) or not np.isfinite(value).all() or np.any(value < 0) or np.any(value > profile.max_rotor_thrust_N):
            raise ValueError('Invalid actual/held motors')
    if previous.shape != (4,) or not np.isfinite(previous).all():
        raise ValueError('Invalid previous command')
    normalized = np.r_[previous[1:]/2., 2*(previous[0]/profile.hover_thrust_N-1)]
    if np.max(abs(normalized)) > 1+1e-6:
        raise ValueError('Previous command outside frozen Actor interface')


def check_geometry(geometry, mode, target_gap):
    if not np.isfinite(geometry['gap_m']) or geometry['gap_m'] < 0:
        raise ValueError('Penetrating reset')
    if abs(geometry['gap_m']-target_gap) > 1e-9:
        raise ValueError('Wrong initial whole-body gap')
    if mode == 'touching' and not geometry['pair'][0].startswith(('contact_front', 'contact_rear')):
        raise ValueError('Body obstructs designated-patch tangency')


def verify_sources(frozen):
    for path, sha in frozen['pins'].items():
        p = Path(path)
        if digest(p if p.is_absolute() else ROOT/p) != sha:
            raise ValueError('Frozen source changed: '+path)


def prepare():
    from .native import records
    config = local.read(CONFIG)
    if config['factors'] != list(FACTORS) or digest(PARENT) != config['parent_actor_sha256']:
        raise ValueError('Unregistered factors or parent')
    measurement = local.read(OUT/'measurement.json')
    anchors = local.read(BASE/'resets.json')
    pins = dict(measurement['source_pins'])
    # Recheck frozen base/code; old histories and studies remain immutable.
    for filename, key in [(BASE/'freeze.json', 'source_pins'), (BASE/'correction/freeze.json', 'pins')]:
        pins.update(local.read(filename)[key])
    for path in (PARENT, CONFIG, Path(__file__), OUT/'measurement.json', OUT/'measure.py',
                 ROOT/'tests/test_asm2_recovery_envelope.py', ROOT/'run_asm2_local_recovery.sh'):
        pins[str(path.relative_to(ROOT))] = digest(path)
    for anchor in anchors:
        directory = BASE/'correction/correction0256'/anchor['case_id']
        if local.read(directory/'assessment.json')['status'] != 'PASS':
            raise ValueError('Original anchor not successful')
        for name in ('assessment.json', 'trajectory.npz', 'commands.npz', 'receipt.json'):
            pins[str((directory/name).relative_to(ROOT))] = digest(directory/name)
    frozen = dict(config=config, pins=pins, stage='PREPARED_NO_PHYSICS',
                  model=measurement['model'], baseline=PARENT.relative_to(ROOT).as_posix())
    verify_sources(frozen)
    local.save(OUT/'registration.json', frozen)
    started = time.perf_counter()
    branch = NativeBranch();p = branch.plant
    if p.metadata != measurement['model']:
        raise ValueError('Model differs from measured contact source')
    rows = []
    for anchor in anchors:
        for factor in FACTORS:
            if time.perf_counter()-started > config['execution_total_wall_seconds']:
                raise RuntimeError('Preparation wall budget')
            sid = measurement['selected_sources'][factor]
            source = next(r for r in measurement['rows'] if r['source_id'] == sid)
            state, motors, held, previous = transplanted_state(anchor, source, factor)
            validate_boundary(state, motors, held, previous, p.profile)
            mode = anchor['case_id'];gap = anchor['initial_gap']['gap_m'];attempts=[]
            for i in range(config['geometry_queries_per_orientation']):
                p.reset(state)
                # Keep measured lag and held controls. Reallocation at this new state
                # would silently replace the imported predecessor boundary.
                p.data.act[:] = motors;p.data.ctrl[:] = held
                branch.mj.mj_forward(p.model, p.data)
                if factor in ('orientation', 'coupled'):
                    geometry = branch.clearance()
                else:
                    geometry = copy.deepcopy(anchor['initial_gap'])
                    geometry['basis'] = 'Exact same pose/model as frozen full-CAD anchor query'
                attempts.append(dict(position=state[:3].copy(), gap=geometry))
                if abs(gap-geometry['gap_m']) <= 1e-9:
                    break
                state[:3] += (gap-geometry['gap_m'])*p.spec.target_normal
            else:
                raise ValueError('Whole-CAD placement failed bounded convergence')
            check_geometry(geometry, mode, gap)
            initial = records(p.model, p.data, p.spec.entries, 0, _before(p.data))
            if any(r['distance_m'] < 0 or r['normal_force_N'] > 0 for r in initial):
                raise ValueError('Admitted synthetic reset already penetrates or loads')
            snapshot = branch.snapshot(predecessor_ctbr=previous, remaining_horizon_s=config['horizon_s'])
            branch.restore(snapshot)
            row = dict(case_id=mode+'__'+factor, mode=mode, factor=factor, source_id=sid,
                source_family='synthetic-measured-state-transplant/single-normal-entry-family', split='development_only',
                synthetic=True, source_absolute_tick=source['tick'], source_absolute_time_s=source['time_s'],
                source_remaining_horizon_s=source['remaining_horizon_s'], source_hashes=source['source_pins'],
                source_clock_usage='PROVENANCE_ONLY_NOT_A_SOURCE_SUFFIX', local_clock='t0_to_3s_cold_once',
                snapshot=snapshot, previous_apply_time_s=0., initial_gap=geometry,
                placement_attempts=attempts, initial_contacts=initial,
                prehistory='SYNTHETIC_BOUNDARY_NO_CLAIM_OF_PRIOR_EXECUTED_COMMAND_HISTORY')
            rows.append(row)
            print('RESET',row['case_id'],sid,geometry['gap_m'],flush=True)
    local.save(OUT/'resets.json', rows)
    frozen['pins'][str((OUT/'resets.json').relative_to(ROOT))] = digest(OUT/'resets.json')
    frozen['preparation_wall_seconds'] = time.perf_counter()-started
    local.save(OUT/'freeze.json', frozen)
    local.save(OUT/'ledger.json',dict(cases=[], physics_steps=0, native_seconds=0., training_seconds=0.,
        bc_updates=0, closed=False, preparation_seconds=frozen['preparation_wall_seconds']))


def run():
    frozen=local.read(OUT/'freeze.json');verify_sources(frozen);config=frozen['config']
    ledger=local.read(OUT/'ledger.json')
    if ledger['closed'] or ledger['cases']:
        raise RuntimeError('No repeat or ordinary resume')
    torch.set_num_threads(1);torch.manual_seed(config['seed'])
    actor=RecurrentActor(initial_std=.5)
    actor.load_state_dict(torch.load(PARENT, weights_only=True, map_location='cpu')['actor'])
    started=time.perf_counter();branch=NativeBranch()
    if branch.plant.metadata != frozen['model']:
        raise ValueError('Unexpected native model')
    local.RUN=OUT;local.BASELINE=PARENT
    config_for_loop=dict(config)
    goal=np.array(config['goal_world_m'])
    controller=PositionController(branch.plant.profile,SimpleNamespace(settings=flight_settings(),dt=.005,
        reference=lambda t:(goal,np.zeros(3),np.zeros(3))))
    answers=[];error=None
    try:
        for row in local.read(OUT/'resets.json'):
            # Reused control loop checks its cumulative native clock every5ms;
            # shrink that allowance to include model/build/geometry wall overhead.
            ledger=local.read(OUT/'ledger.json')
            remaining=config['execution_total_wall_seconds']-(time.perf_counter()-started)
            if remaining<=0:raise RuntimeError('Total execution wall budget')
            config_for_loop['native_wall_seconds']=min(config['native_wall_seconds'],ledger['native_seconds']+remaining)
            result=local.rollout(branch,row,config_for_loop,actor=actor,label='parent')
            item=dict(case_id=row['case_id'],mode=row['mode'],factor=row['factor'],actor=result,teacher='NOT_RUN_ACTOR_PASS')
            if result['status'] != 'PASS':
                ledger=local.read(OUT/'ledger.json')
                remaining=config['execution_total_wall_seconds']-(time.perf_counter()-started)
                if remaining<=0:raise RuntimeError('Total execution wall budget')
                config_for_loop['native_wall_seconds']=min(config['native_wall_seconds'],ledger['native_seconds']+remaining)
                item['teacher']=local.rollout(branch,row,config_for_loop,controller=controller,label='teacher')
            answers.append(item)
            local.save(OUT/'results-progress.json',answers,replace=True)
    except BaseException as exc:
        error=repr(exc);raise
    finally:
        ledger=local.read(OUT/'ledger.json');ledger['closed']=True
        ledger['execution_total_seconds']=time.perf_counter()-started;ledger['technical_error']=error
        local.save(OUT/'ledger.json',ledger,replace=True)
    verify_sources(frozen)
    local.save(OUT/'results.json',dict(answers=answers,ledger=ledger,scope='TEN_MEASURED_SYNTHETIC_SENSITIVITIES',
        original_anchors='REUSED_SEPARATE_1_OF_1_EACH',new_training_updates=0))


def main():
    parser=argparse.ArgumentParser();parser.add_argument('command',choices=['prepare','run']);args=parser.parse_args()
    {'prepare':prepare,'run':run}[args.command]()


if __name__=='__main__':main()
