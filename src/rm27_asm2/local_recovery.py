"""Bounded synthetic recovery research; original task scorers remain unchanged."""
from __future__ import annotations

import argparse
import json
import time
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import torch
from scipy.spatial.transform import Rotation

from .asset import ROOT, digest
from .recovery_native import NativeBranch, native_observation45, state_metrics
from .flight_suite import PositionController, flight_settings, rotation_matrix
from .recovery_native import _before
from .recurrent_full_task import RecurrentActor, actor_input, decode_action

RUN = ROOT / '.agents/runs/recovery-local-20261130'
CONFIG = ROOT / 'configs/rm27_asm2_local_recovery.json'
BASELINE = ROOT / '.agents/runs/n1-r9-normal-entry/v3-recovery-goal-init/actor-001024.pt'
BASELINE_SHA = 'a5f6c706fcb7818465fe05a588279363eaa0e85de138fd07892e986b2afae6e0'


def plain(value):
    if isinstance(value, np.ndarray): return value.tolist()
    if isinstance(value, np.generic): return value.item()
    if isinstance(value, dict): return {k: plain(v) for k, v in value.items()}
    if isinstance(value, (list, tuple)): return [plain(v) for v in value]
    return value


def save(path, value, *, replace=False):
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    text = json.dumps(plain(value), indent=2, allow_nan=False) + '\n'
    if replace:
        temporary = path.with_suffix(path.suffix+'.tmp')
        temporary.write_text(text); temporary.replace(path)
    else:
        with path.open('x') as stream: stream.write(text)


def read(path): return json.loads(Path(path).read_text())


def assess_local(arrays, receipt, thresholds, spec, *, horizon_s=3., dt=.0001):
    """Independent saved-trajectory assessment; no fictional contact prefix."""
    times = arrays['time_s']
    complete = (receipt['hard_failure'] is None and receipt['completed']
        and len(times) == round(horizon_s/dt)+1
        and np.isclose(times[0], 0., atol=1e-10, rtol=0)
        and np.isclose(times[-1], horizon_s, atol=1e-10, rtol=0)
        and np.allclose(np.diff(times), dt, atol=1e-10, rtol=0))
    metrics = state_metrics(arrays['states'], spec)
    stable = ((metrics['tilt_deg'] <= thresholds['tilt_max_deg'])
        & (metrics['speed_norm_m_s'] <= thresholds['speed_norm_max_m_s'])
        & (metrics['body_rate_norm_rad_s'] <= thresholds['body_rate_norm_max_rad_s'])
        & metrics['inside_airspace'])
    clear = ~(arrays['signed_contact'] | arrays['loaded_contact'])
    start = None
    for i in range(1, len(times)):
        if clear[i] and stable[i-1] and stable[i]:
            if start is None: start = times[i-1]
        else: start = None
    trailing = 0. if start is None else float(times[-1]-start)
    passed = complete and metrics['inside_airspace'].all() and trailing+1e-10 >= thresholds['clear_stable_duration_s']
    last = times >= horizon_s-thresholds['clear_stable_duration_s']-1e-10
    return dict(status='PASS' if passed else 'FAIL', complete=bool(complete),
        profile='synthetic-local-retreat-v1', contact_success='NOT_EVALUATED_SYNTHETIC_START',
        trailing_clear_stable_s=trailing, hard_failure=receipt['hard_failure'],
        last_window_max={k: float(v[last].max()) if last.any() else None
                         for k,v in metrics.items() if k != 'inside_airspace'},
        full_flight_inside_airspace=bool(metrics['inside_airspace'].all()),
        maximum_horizontal_speed_m_s=float(np.linalg.norm(arrays['states'][:,7:9],axis=1).max()),
        height_loss_m=float(arrays['states'][0,2]-arrays['states'][:,2].min()),
        peak_body_rate_rad_s=float(metrics['body_rate_norm_rad_s'].max()),
        signed_samples=int(arrays['signed_contact'].sum()), loaded_samples=int(arrays['loaded_contact'].sum()),
        designated_loaded_samples=int(arrays['designated_loaded_contact'].sum()),
        body_loaded_samples=int(arrays['body_loaded_contact'].sum()))


def prepare(branch, config):
    from .native import records as contact_records
    p = branch.plant
    rotation = p.spec.target_rotation
    q = Rotation.from_matrix(rotation).as_quat()[[3,0,1,2]]
    command = np.r_[p.profile.hover_thrust_N*config['initial_motor_fraction_hover'],0.,0.,0.]
    rows = []
    for name, gap in config['initial_gaps_m'].items():
        position = p.spec.target_center + (-p.spec.patch_face_z_m+gap)*p.spec.target_normal
        state = np.r_[position,q,np.zeros(6)]
        attempts = []
        for _ in range(4):
            contacts = p.reset(state)
            saturated = p.set_ctbr(command)
            if saturated: raise ValueError('Synthetic predecessor cannot be allocated')
            p.data.act[:] = p.data.ctrl
            branch.mj.mj_forward(p.model,p.data)
            contacts = contact_records(p.model,p.data,p.spec.entries,0,_before(p.data))
            geometry = branch.clearance()
            attempts.append(dict(position=state[:3].copy(), **geometry))
            # A full finite-CAD query determines any required normal translation.
            error = gap-geometry['gap_m']
            if abs(error)<1e-9: break
            state[:3] += error*p.spec.target_normal
        else: raise ValueError('Finite-CAD tangency did not converge within four queries')
        if geometry['gap_m'] < 0: raise ValueError('Penetrating synthetic start rejected')
        if name == 'touching' and not any(s.startswith(('contact_front','contact_rear')) for s in geometry['pair']):
            raise ValueError('Whole-body CAD blocks legal designated-patch tangency')
        snapshot=branch.snapshot(predecessor_ctbr=command, remaining_horizon_s=config['horizon_s'])
        branch.restore(snapshot)
        row=dict(case_id=name, source_family=config['source_family'], split='development_only',
            synthetic=True, absolute_source_deadline='NOT_APPLICABLE_NO_SOURCE_FLIGHT',
            snapshot=snapshot, previous_apply_time_s=0., initial_gap=geometry,
            nominal_patch_center_world_m=p.state()[:3]+rotation@np.array([0.,0.,p.spec.patch_face_z_m]),
            body_z_normal_error_rad=float(np.arccos(np.clip(rotation[:,2]@p.spec.target_normal,-1,1))),
            placement_attempts=attempts, initial_contacts=contacts,
            support='TO_BE_MEASURED_NO_ADHESION_OR_FIXTURE',
            friction_unique=np.unique(p.model.geom_friction,axis=0),
            model_height_reference='Translated registered board center is world origin; COM z is not floor altitude')
        rows.append(row)
        print('PREPARED',name,geometry,flush=True)
    save(RUN/'resets.json',rows)
    pins={str(path.relative_to(ROOT)):digest(path) for folder in ('src/rm27_asm2','simpleflight_lab')
          for path in (ROOT/folder).glob('*.py')}
    pins.update({str(path.relative_to(ROOT)):digest(path) for path in (CONFIG,ROOT/'run_asm2_local_recovery.sh',RUN/'resets.json')})
    save(RUN/'freeze.json',dict(config=config,source_pins=pins,baseline_sha256=digest(BASELINE),model=p.metadata,
        source_manifest_sha256=digest(RUN/'source-manifest.json'),scorer='local_recovery.assess_local',
        original_scorer_unchanged=True,physics_steps=0))
    save(RUN/'ledger.json',dict(cases=[],physics_steps=0,native_seconds=0.,training_seconds=0.,bc_updates=0,closed=False))
    return rows


def verify():
    frozen=read(RUN/'freeze.json')
    for path,sha in frozen['source_pins'].items():
        if digest(ROOT/path)!=sha: raise ValueError('Frozen input changed: '+path)
    if digest(BASELINE)!=BASELINE_SHA: raise ValueError('Selected baseline changed')
    return frozen['config']


def features(state, previous, goal, hover, when, previous_time, case):
    return actor_input(torch.from_numpy(native_observation45(state,goal)),
        torch.tensor(previous,dtype=torch.float32),hover_thrust_N=hover,
        observation_time_s=float(when), command_apply_time_s=float(previous_time),
        source_id=case,epoch='synthetic-local-v1',input_kind='SIMULATOR_DEVELOPMENT')


def rollout(branch,row,config,*,controller=None,actor=None,label):
    ledger=read(RUN/'ledger.json')
    if ledger['closed'] or len(ledger['cases'])>=config['native_case_cap']:
        raise RuntimeError('Native case cap/closure')
    if ledger['native_seconds']>=config['native_wall_seconds']:
        raise RuntimeError('Native cumulative wall cap')
    case=f'{label}/{row["case_id"]}'
    if case in [x['case_id'] for x in ledger['cases']]: raise ValueError('Duplicate reservation')
    ledger['cases'].append(dict(case_id=case,status='RESERVED'))
    save(RUN/'ledger.json',ledger,replace=True)
    folder=RUN/case;folder.mkdir(parents=True,exist_ok=False)
    branch.restore(row['snapshot']);p=branch.plant
    previous=np.array(row['snapshot']['predecessor_ctbr']);previous_time=0.
    hidden=torch.zeros(1,128);goal=np.array(config['goal_world_m']);start=time.perf_counter()
    states=[p.state()];integration=[branch.integration()];flags=[[False]*4]
    contacts=[];commands=[];obs=[];hidden_before=[];hidden_after=[];pre_states=[];allocation=[]
    failure=None;interrupted=None
    try:
        for control in range(round(config['horizon_s']/config['control_dt_s'])):
            if ledger['native_seconds']+time.perf_counter()-start>=config['native_wall_seconds']:
                failure='NATIVE_WALL_BUDGET';break
            if ledger['physics_steps']+p.tick+50>config['native_physics_step_cap']:
                failure='NATIVE_PHYSICS_BUDGET';break
            x=features(p.state(),previous,goal,p.profile.hover_thrust_N,p.data.time,previous_time,case)
            obs.append(x.numpy());pre_states.append(p.state());hidden_before.append(hidden.numpy()[0].copy())
            if controller is not None:
                command=controller(p.state()[None],control)[0]
            else:
                with torch.no_grad():
                    mean,hidden=actor(x[None,None],hidden,torch.tensor([[control==0]]),torch.ones((1,1),dtype=torch.bool))
                    command=decode_action(mean[0,0],p.profile.hover_thrust_N).numpy().astype(float)
            hidden_after.append(hidden.numpy()[0].copy())
            saturated=p.set_ctbr(command)
            commands.append(command.copy());allocation.append(p.data.ctrl.copy())
            if saturated: failure='ALLOCATION_SATURATION';break
            previous=command.copy();previous_time=float(p.data.time)
            for _ in range(50):
                records=p.step_physics()
                states.append(p.state());integration.append(branch.integration())
                signed=any(r['distance_m']<=0 for r in records)
                loaded=any(r['normal_force_N']>0 for r in records)
                designated=any(r['normal_force_N']>0 and r['group'].startswith('contact_') and r['other_geom'] in p.spec.legal_targets for r in records)
                body=any(r['normal_force_N']>0 and r['group']=='body' for r in records)
                flags.append([signed,loaded,designated,body])
                if records:contacts.append(dict(tick=p.tick,records=records))
                if not state_metrics(np.asarray(states[-1:]),p.spec)['inside_airspace'][0]:failure='FLIGHT_VOLUME_EXIT';break
                if np.any(p.data.act<0) or np.any(p.data.act>p.profile.max_rotor_thrust_N):failure='ACTUATOR_STATE_LIMIT';break
            if failure:break
    except BaseException as error:
        failure='EXECUTION_EXCEPTION';interrupted=repr(error)
        raise
    finally:
        elapsed=time.perf_counter()-start
        full=np.asarray(integration);f=np.asarray(flags,dtype=bool)
        arrays=dict(states=np.asarray(states),integration_states=full,time_s=full[:,0],
            motor_thrust_N=full[:,14:18],motor_targets_N=full[:,24:28],
            **{k:f[:,i] for i,k in enumerate(('signed_contact','loaded_contact','designated_loaded_contact','body_loaded_contact'))})
        with (folder/'trajectory.npz').open('xb') as stream:np.savez_compressed(stream,**arrays)
        with (folder/'commands.npz').open('xb') as stream:
            np.savez_compressed(stream,command=np.asarray(commands),observation=np.asarray(obs),
                state13=np.asarray(pre_states),actor_hidden_before=np.asarray(hidden_before),actor_hidden_after=np.asarray(hidden_after),
                allocated_motor_targets_N=np.asarray(allocation),apply_time_s=np.arange(len(commands))*.005)
        save(folder/'contacts.json',contacts)
        receipt=dict(hard_failure=failure,completed=bool(failure is None and p.tick==round(config['horizon_s']/p.dt)),
            physics_steps=p.tick,wall_seconds=elapsed,interrupted=interrupted,model=p.metadata,
            control='CLOSED_LOOP_POSITION_PD' if controller is not None else 'RECURRENT_ACTOR_MEAN',
            checkpoint_sha256=None if controller is not None else digest(BASELINE if label=='parent' else RUN/(label+'.pt')),
            synthetic_start=True,first_contact_success='NOT_EVALUATED',no_physics_or_hidden_reset=True)
        save(folder/'receipt.json',receipt)
        ledger['physics_steps']+=p.tick;ledger['native_seconds']+=elapsed
        ledger['cases'][-1].update(status='COMPLETE' if receipt['completed'] else 'STOPPED',physics_steps=p.tick)
        save(RUN/'ledger.json',ledger,replace=True)
    result=assess_local(arrays,receipt,config['acceptance'],p.spec,horizon_s=config['horizon_s'],dt=p.dt)
    result['initial_gap_m']=row['initial_gap']['gap_m'];result['final_clearance']=branch.clearance()
    result['max_actual_motor_N']=float(arrays['motor_thrust_N'].max())
    result['min_motor_upper_headroom_N']=float(p.profile.max_rotor_thrust_N-arrays['motor_thrust_N'].max())
    save(folder/'assessment.json',result)
    print('RESULT',case,result['status'],result['trailing_clear_stable_s'],failure,flush=True)
    return result


def load_actor():
    if digest(BASELINE)!=BASELINE_SHA: raise ValueError('Selected baseline changed')
    artifact=torch.load(BASELINE,weights_only=True,map_location='cpu')
    actor=RecurrentActor(initial_std=.5);actor.load_state_dict(artifact['actor']);actor.log_std.requires_grad_(False)
    return actor


def fit(actor,config,until):
    ledger=read(RUN/'ledger.json');start=time.perf_counter()
    if until not in config['endpoints'] or until<=ledger['bc_updates']:raise ValueError('Unregistered endpoint')
    hover=read(RUN/'resets.json')[0]['snapshot']['predecessor_ctbr'][0]/config['initial_motor_fraction_hover']
    sequences=[]
    for name in config['initial_gaps_m']:
        if read(RUN/f'teacher/{name}/assessment.json')['status']!='PASS':raise ValueError('No validated teacher')
        with np.load(RUN/f'teacher/{name}/commands.npz') as z:
            commands=z['command'];x=torch.tensor(z['observation'])
            y=np.c_[commands[:,1:]/2.,2*(commands[:,0]/hover-1.)]
            if np.max(np.abs(y))>1+1e-7:raise ValueError('Teacher outside Actor action range')
            sequences.append((x[:,None],torch.tensor(y,dtype=torch.float32)[:,None]))
    optimizer=torch.optim.Adam([p for p in actor.parameters() if p.requires_grad],lr=config['learning_rate'])
    if ledger['bc_updates']:
        saved=torch.load(RUN/'optimizer.pt',weights_only=True,map_location='cpu');optimizer.load_state_dict(saved)
    initial=None;last=None
    try:
        for update in range(ledger['bc_updates'],until):
            if ledger['training_seconds']+time.perf_counter()-start>=config['training_wall_seconds']:break
            optimizer.zero_grad();loss=0.
            for x,y in sequences:
                valid=torch.ones(x.shape[:2],dtype=torch.bool);starts=torch.zeros_like(valid);starts[0]=True
                mean,_=actor(x,torch.zeros(1,128),starts,valid)
                loss=loss+(mean.tanh()-y).square().mean()/len(sequences)
            if not torch.isfinite(loss):raise ValueError('Nonfinite BC loss')
            if initial is None:initial=float(loss.detach())
            loss.backward();norm=torch.nn.utils.clip_grad_norm_(actor.parameters(),1.)
            if not torch.isfinite(norm):raise ValueError('Nonfinite BC gradient')
            optimizer.step();ledger['bc_updates']=update+1;last=float(loss.detach())
            if (update+1)%32==0:print('BC',update+1,last,flush=True)
    finally:
        ledger['training_seconds']+=time.perf_counter()-start
        save(RUN/'ledger.json',ledger,replace=True)
        label=f'bc{ledger["bc_updates"]:04d}'
        with (RUN/(label+'.pt')).open('xb') as stream:
            torch.save(dict(actor=actor.state_dict(),updates=ledger['bc_updates'],parent_sha256=BASELINE_SHA,
                freeze_sha256=digest(RUN/'freeze.json'),profile=config['profile']),stream)
        torch.save(optimizer.state_dict(),RUN/'optimizer.pt')
        save(RUN/(label+'-fit.json'),dict(initial_loss=initial,final_loss=last,cumulative_seconds=ledger['training_seconds'],
            bc_updates=ledger['bc_updates'],ppo_updates=0,critic_updates=0))
    return label


def main():
    parser=argparse.ArgumentParser();parser.add_argument('command',choices=['prepare','baseline','fit','evaluate']);parser.add_argument('--updates',type=int,default=128)
    args=parser.parse_args();torch.set_num_threads(1)
    config=read(CONFIG);torch.manual_seed(config['seed']);np.random.seed(config['seed'])
    if args.command=='fit':
        config=verify();actor=load_actor();ledger=read(RUN/'ledger.json')
        if ledger['bc_updates']:
            actor.load_state_dict(torch.load(RUN/f'bc{ledger["bc_updates"]:04d}.pt',weights_only=True)['actor'])
        print(fit(actor,config,args.updates));return
    if args.command!='prepare':config=verify()
    branch=NativeBranch()
    if args.command=='prepare':prepare(branch,config);return
    rows=read(RUN/'resets.json')
    if args.command=='baseline':
        goal=np.array(config['goal_world_m'])
        suite=SimpleNamespace(settings=flight_settings(),dt=.005,reference=lambda t:(goal,np.zeros(3),np.zeros(3)))
        controller=PositionController(branch.plant.profile,suite)
        for row in rows:rollout(branch,row,config,controller=controller,label='teacher')
        actor=load_actor()
        for row in rows:rollout(branch,row,config,actor=actor,label='parent')
    else:
        label=f'bc{args.updates:04d}';actor=load_actor()
        actor.load_state_dict(torch.load(RUN/(label+'.pt'),weights_only=True)['actor'])
        for row in rows:rollout(branch,row,config,actor=actor,label=label)


if __name__=='__main__':main()
