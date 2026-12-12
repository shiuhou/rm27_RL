"""Radio-selectable Recovery in the unchanged native ASM2 MuJoCo plant.

Manual sticks move a world-frame position/yaw reference. This is a simulator
integration demo, not a qualification scorer or a hardware flight interface.
"""
from __future__ import annotations

import argparse
import hashlib
import json
import time
from pathlib import Path

import mujoco
import numpy as np
import torch
from scipy.spatial.transform import Rotation

from .asset import ROOT
from .flight import load_profile
from .flight_native import NativeFlight
from .recovery_native import native_observation45
from .rm3_handover import RecoverySupervisor
from .recovery_radio import Radio, mapped_input, setup_radio
from .recovery_v2 import INTERFACE_VERSION, actor_input_v2, allocate_ctbr_v2, decode_action_v2
from .recurrent_full_task import HIDDEN, RecurrentActor

RUNS = ROOT / '.agents/runs/recovery-local-20261130'


class ModeSwitch:
    """Radio-facing view of the R-M3 single-owner supervisor."""
    def __init__(self):
        self.supervisor = RecoverySupervisor()
        self.mode = 'MANUAL'
        self.ready = False

    def update(self, requested, *, manual_exit=False, fault=None):
        previous = self.mode
        state = self.supervisor.update(requested, manual_exit=manual_exit, fault=fault)
        self.mode = 'RECOVERY' if state == 'RECOVERY_ACTIVE' else 'MANUAL'
        self.ready = self.supervisor.off_seen
        return previous != self.mode


class RecoverySimulation:
    def __init__(self, config):
        self.config = config
        self.profile = load_profile()
        checkpoint = ROOT / config['checkpoint']
        self.checkpoint_sha256 = hashlib.sha256(checkpoint.read_bytes()).hexdigest()
        if self.checkpoint_sha256 != config['checkpoint_sha256']:
            raise ValueError('Checkpoint hash mismatch')
        saved = torch.load(checkpoint, map_location='cpu', weights_only=True)
        if saved.get('interface_version') != INTERFACE_VERSION or saved.get('rate_limit_rad_s') != 15.:
            raise ValueError('Expected v2 ±15 rad/s checkpoint')
        self.actor = RecurrentActor(initial_std=.35).eval()
        self.actor.load_state_dict(saved['actor'])
        self.world = NativeFlight(self.profile, 1)
        self.data = self.world.data[0]
        self.model = self.world.model
        with np.load(RUNS / 'cad-support.npz') as archive:
            self.support = archive['vertices_body_m'].copy()
        self.episode = -1
        self.events = []
        self.rows = []
        self.reset()

    def rotation(self):
        return Rotation.from_quat(self.data.qpos[[4, 5, 6, 3]])

    def clearance(self):
        return float(self.data.qpos[2] + np.min(self.support @ self.rotation().as_matrix()[2, :]))

    def reset(self):
        self.episode += 1
        self.world.reset(np.r_[self.config['start_position_m'], 1., 0., 0., 0., np.zeros(6)][None])
        self.switch = ModeSwitch()
        self.hidden = torch.zeros(1, HIDDEN)
        self.previous = np.r_[self.profile.hover_thrust_N, np.zeros(3)]
        self.applied_at = float(self.data.time)
        self.target = self.data.qpos[:3].copy()
        self.yaw = 0.
        self.fault = None
        self.events.append(dict(event='RESET', time_s=0., episode=self.episode))

    def disturb(self):
        if self.fault:
            return
        c = self.config
        q = (Rotation.from_euler('x', c['disturbance_roll_deg'], degrees=True) * self.rotation()).as_quat()
        self.data.qpos[3:7] = q[[3, 0, 1, 2]]
        self.data.qvel[2] = -c['disturbance_sink_m_s']
        self.data.qvel[3] = c['disturbance_roll_rate_rad_s']
        mujoco.mj_forward(self.model, self.data)
        self.events.append(dict(event='INJECT_DISTURBANCE', time_s=float(self.data.time)))

    def select_mode(self, requested, manual_exit=False):
        changed = self.switch.update(requested, manual_exit=manual_exit)
        if changed:
            # Capture current position and discard stale manual target; leave physics
            # and last accepted CTBR untouched on both ownership transitions.
            self.target = self.data.qpos[:3].copy()
            matrix = self.rotation().as_matrix()
            self.yaw = float(np.arctan2(matrix[1, 0], matrix[0, 0]))
            if self.switch.mode == 'RECOVERY':
                self.hidden = torch.zeros(1, HIDDEN)
            self.events.append(dict(event=self.switch.mode, time_s=float(self.data.time),
                                    previous_ctbr=self.previous.tolist(), actual_motors_N=self.data.act.tolist()))
        return changed

    def manual_command(self, sticks):
        c, p, dt = self.config, self.profile, self.profile.policy_dt_s
        # ASM2 FLU: +X forward, -Y right; stick right yaw is negative world yaw.
        right, forward, up, yaw_right = sticks
        velocity = np.array([forward, -right, 0.])
        velocity /= max(1., np.linalg.norm(velocity))
        velocity *= c['horizontal_speed_m_s']
        velocity[2] = up * c['vertical_speed_m_s']
        self.target = np.clip(self.target + velocity * dt, c['target_lower_m'], c['target_upper_m'])
        self.yaw -= yaw_right * c['yaw_speed_rad_s'] * dt
        acceleration = np.array([0., 0., p.gravity_m_s2])
        acceleration += c['position_gain'] * (self.target - self.data.qpos[:3]) - c['velocity_gain'] * self.data.qvel[:3]
        if np.linalg.norm(acceleration) < 1e-8:
            acceleration = np.array([0., 0., p.gravity_m_s2])
        z = acceleration / np.linalg.norm(acceleration)
        heading = np.array([np.cos(self.yaw), np.sin(self.yaw), 0.])
        x = heading - z * np.dot(heading, z)
        if np.linalg.norm(x) < 1e-8:
            heading = np.array([-np.sin(self.yaw), np.cos(self.yaw), 0.])
            x = heading - z * np.dot(heading, z)
        x /= max(np.linalg.norm(x), 1e-12)
        desired = Rotation.from_matrix(np.column_stack((x, np.cross(z, x), z)))
        rates = c['attitude_gain'] * (self.rotation().inv() * desired).as_rotvec() - c['body_rate_damping'] * self.data.qvel[3:6]
        thrust = p.mass_kg * np.dot(acceleration, self.rotation().as_matrix()[:, 2])
        return np.r_[np.clip(thrust, 0., 4*p.max_rotor_thrust_N),
                     np.clip(rates, -c['manual_rate_limit_rad_s'], c['manual_rate_limit_rad_s'])]

    def step(self, sticks=(0., 0., 0., 0.), requested=False, manual_exit=False):
        sticks = np.asarray(sticks, dtype=float)
        if sticks.shape != (4,) or not np.isfinite(sticks).all() or np.any(np.abs(sticks) > 1.):
            raise ValueError('Expected four finite normalized stick inputs')
        if self.fault:
            return False
        entered = self.select_mode(requested, manual_exit)
        p, d = self.profile, self.data
        if self.clearance() <= 0:
            self.fault = 'GROUND_TOUCH'
            return False
        if self.switch.mode == 'RECOVERY':
            observation = actor_input_v2(
                torch.from_numpy(native_observation45(np.r_[d.qpos, d.qvel], self.target))[None],
                torch.tensor(self.previous, dtype=torch.float32)[None],
                hover_thrust_N=p.hover_thrust_N, max_rotor_thrust_N=p.max_rotor_thrust_N,
                rate_limit_rad_s=15., observation_time_s=float(d.time), command_apply_time_s=self.applied_at,
                source_id='radio-simulator', epoch='interactive', input_kind='SIMULATOR_DEVELOPMENT', profile=p)
            start = torch.tensor([[entered]], dtype=torch.bool)
            with torch.inference_mode():
                mean, self.hidden = self.actor(observation[None], self.hidden, start, torch.ones_like(start))
                command = decode_action_v2(mean[0], hover_thrust_N=p.hover_thrust_N,
                    max_rotor_thrust_N=p.max_rotor_thrust_N, rate_limit_rad_s=15., profile=p)[0].numpy()
        else:
            command = self.manual_command(sticks)
        allocation = allocate_ctbr_v2(p, command, d.qvel[3:6], rate_limit_rad_s=15.)
        before = np.r_[d.time, d.qpos, d.qvel, d.act, d.ctrl, self.previous, self.applied_at].copy()
        d.ctrl[:] = allocation.target_thrust_N
        self.previous = command.copy()
        self.applied_at = float(d.time)
        for _ in range(self.world.substeps):
            expected = float(d.time) + p.physics_dt_s
            mujoco.mj_step(self.model, d)
            if (not np.isfinite(np.r_[d.qpos, d.qvel, d.act]).all()
                    or abs(d.time - expected) > 1e-9 or any(w.number for w in d.warning)):
                self.fault = 'SIMULATION_FAULT'
                break
            if self.clearance() <= 0:
                self.fault = 'GROUND_TOUCH'
                break
        self.rows.append((before, np.r_[d.time, d.qpos, d.qvel, d.act].copy(), command.copy(),
                          allocation.saturation_ratio, self.clearance(), self.switch.mode, self.episode))
        return self.fault is None

    def save(self, output):
        output.mkdir(parents=True, exist_ok=False)
        if self.rows:
            before, after, command, sat, gap, mode, episode = zip(*self.rows)
            np.savez_compressed(output / 'trace.npz', before=before, after=after, ctbr=command,
                                motor_saturation_ratio=sat, cad_hull_clearance_m=gap,
                                com_height_above_floor_m=np.asarray(after)[:, 3], mode=mode, episode=episode)
        (output / 'receipt.json').write_text(json.dumps(dict(
            purpose='SIMULATOR_MODE_INTEGRATION_NOT_QUALIFICATION', checkpoint_sha256=self.checkpoint_sha256,
            config=self.config, plant=self.world.metadata, allocation_veto=False, fault=self.fault,
            events=self.events, steps=len(self.rows),
            before_columns='time, qpos7, qvel6, actual4, held4, previous_ctbr4, command_apply_time',
            after_columns='time, qpos7, qvel6, actual4'), indent=2))


def draw_scene(sim, viewer):
    """User-scene geometry only: no plant mass, collision or inertia modifications."""
    with viewer.lock():
        scene = viewer.user_scn
        scene.ngeom = 0
        def geom(kind, size, pos, rotation, rgba):
            i = scene.ngeom
            mujoco.mjv_initGeom(scene.geoms[i], kind, np.array(size, dtype=float),
                               np.array(pos, dtype=float), np.asarray(rotation).ravel(), np.array(rgba, dtype=float))
            scene.ngeom += 1
        identity = np.eye(3)
        geom(mujoco.mjtGeom.mjGEOM_PLANE, [6, 6, .01], [0, 0, 0], identity, [.25, .3, .35, 1])
        rotation = sim.rotation().as_matrix()
        color = [1, .4, .1, 1] if sim.switch.mode == 'RECOVERY' else [.2, .8, 1, 1]
        # Schematic rotor disks/body only; collision clearance uses the full CAD support.
        for hub in sim.profile.hubs_m:
            geom(mujoco.mjtGeom.mjGEOM_CYLINDER, [.045, .004, .004], sim.data.qpos[:3] + rotation @ hub, rotation, color)
        geom(mujoco.mjtGeom.mjGEOM_BOX, [.055, .025, .015], sim.data.qpos[:3], rotation, color)
        geom(mujoco.mjtGeom.mjGEOM_SPHERE, [.025, 0, 0], sim.target, identity, [1, .1, .2, 1])
        viewer.cam.lookat[:] = sim.data.qpos[:3]
    viewer.sync()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--config', type=Path, default=ROOT/'configs/recovery_teleop.json')
    parser.add_argument('--radio-profile', type=Path, default=RUNS/'radio-recovery/radio.json')
    parser.add_argument('--device', type=int, default=0)
    parser.add_argument('--calibrate', action='store_true')
    parser.add_argument('--probe', action='store_true')
    parser.add_argument('--headless-smoke', action='store_true')
    parser.add_argument('--output', type=Path)
    parser.add_argument('--duration', type=float, default=600., help='Maximum wall seconds for interactive session')
    args = parser.parse_args()
    if args.calibrate or args.probe:
        setup_radio(args.radio_profile, calibrate=args.calibrate, index=args.device)
        return
    if not np.isfinite(args.duration) or args.duration <= 0:
        parser.error('--duration must be finite and positive')
    torch.set_num_threads(1)
    sim = RecoverySimulation(json.loads(args.config.read_text()))
    output = args.output or RUNS/'radio-recovery'/time.strftime('%Y%m%d-%H%M%S')
    if output.exists():
        raise FileExistsError(output)
    if args.headless_smoke:
        for i in range(600):
            if i == 40:
                sim.disturb()
            if not sim.step(requested=40 <= i < 480):
                break
        sim.save(output)
        print(json.dumps(dict(steps=len(sim.rows), fault=sim.fault, events=sim.events, output=str(output))))
        if sim.fault:
            raise RuntimeError(sim.fault)
        return
    import mujoco.viewer
    profile = json.loads(args.radio_profile.read_text())
    radio = Radio(args.device)
    paused = True
    try:
        radio.validate(profile)
        with mujoco.viewer.launch_passive(sim.model, sim.data) as viewer:
            viewer.cam.distance = 2.5
            session_start = last = time.monotonic()
            accumulator = 0.
            while viewer.is_running() and time.monotonic() - session_start < args.duration:
                raw, buttons, keys = radio.read()
                sticks, requested = mapped_input(profile, raw, buttons)
                if 'escape' in keys or 'quit' in keys:
                    break
                if 'space' in keys:
                    paused = True
                if 'r' in keys:
                    sim.reset()
                    paused = True
                if 'return' in keys and not requested and max(map(abs, sticks)) <= .02 and not sim.fault:
                    paused = False
                if 'd' in keys and not paused:
                    sim.disturb()
                # Manual exit is handled even between simulation ticks.
                if 'm' in keys:
                    sim.select_mode(requested, manual_exit=True)
                now = time.monotonic()
                elapsed, last = now-last, now
                if elapsed > .25:
                    paused = True
                    sim.events.append(dict(event='WALL_CLOCK_STALL_PAUSE', time_s=float(sim.data.time)))
                accumulator = 0. if paused else accumulator + elapsed
                while accumulator >= sim.profile.policy_dt_s:
                    if not sim.step(sticks, requested):
                        paused = True
                        accumulator = 0.
                        break
                    accumulator -= sim.profile.policy_dt_s
                radio.draw([f'{sim.switch.mode} | {"PAUSED" if paused else "RUNNING"} | {sim.fault or "AIRBORNE"}',
                    'ENTER: start/resume (sticks centered, switch OFF). SPACE: pause.',
                    'Switch ON: Recovery. OFF / M: manual exit. R: reset. ESC: quit.',
                    'D: inject 60deg roll / 6rad/s / 0.5m/s sink (simulator only).',
                    f't={sim.data.time:.3f}s   CAD clearance={sim.clearance():.3f}m',
                    f'Sticks: {np.round(sticks, 2)}   Recovery switch: {requested}',
                    'Manual: right/forward move WORLD target, up changes height, yaw turns.',
                    'Neutral sticks hold target. Throttle must be manually centered.',
                    'exp08 architecture candidate — NOT adopted, ground-truth observation.'])
                draw_scene(sim, viewer)
                time.sleep(.005)
    except Exception as exc:
        sim.events.append(dict(event='INPUT_OR_UI_STOP', time_s=float(sim.data.time), detail=str(exc)))
        raise
    finally:
        radio.close()
        sim.save(output)
        print(f'Saved simulator session: {output}')


if __name__ == '__main__':
    main()
