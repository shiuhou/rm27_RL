"""Experimental Actor boundary: confirmed PX4 publication, never send-as-ACK.

The listener is diagnostic instrumentation in paused local SITL. It establishes
uORB publication, not controller consumption, real-time latency or hardware ACK.
Full-rate ULog must independently validate the float32 values after the run.
"""
import importlib.util
from pathlib import Path
import re
import select
import subprocess
import sys
import time

import numpy as np

from .px4_sitl import action_from_ctbr


def parse_rate_publication(text):
    def field(name):
        match = re.search(r'(?m)^\s*'+name+r':\s*([^\n]+)', text)
        if match is None:
            raise ValueError('Missing uORB field '+name)
        return match.group(1)
    stamp = int(field('timestamp').split()[0])
    rates = [float(field(k).split()[0]) for k in ('roll','pitch','yaw')]
    thrust = [float(v) for v in field('thrust_body').strip().strip('[]').split(',')]
    if len(thrust)!=3 or not np.isfinite(rates+thrust).all():
        raise ValueError('Malformed/nonfinite uORB rates or thrust')
    return dict(timestamp_us=stamp, wire=[-thrust[2], *rates], thrust_xy=thrust[:2])


class AcceptedCTBR:
    """Commit predecessor only after a fresh matching FC publication is observed."""
    def __init__(self, runtime, adapter, *, max_attempts=8):
        self.runtime, self.adapter = runtime, adapter
        self.max_attempts = max_attempts
        self.previous = None
        self.previous_submit_s = None
        self.last_publication_us = -1
        self.records = []

    def listener(self):
        return subprocess.check_output(
            [str(self.runtime.binary.parent/'px4-listener'), '--instance',
             str(self.runtime.instance), 'vehicle_rates_setpoint', '-n', '1'],
            text=True, stderr=subprocess.STDOUT, timeout=2)

    def submit(self, command, native_time_s, *, fresh=True):
        fields = self.adapter.packet(action_from_ctbr(command),native_time_s)
        expected = np.asarray([fields[k] for k in
            ('thrust','body_roll_rate','body_pitch_rate','body_yaw_rate')], dtype=np.float32).astype(float)
        record = dict(index=len(self.records), submit_native_s=float(native_time_s),
                      host_send_monotonic_s=time.monotonic(), requested_ctbr=np.asarray(command).tolist(),
                      expected_wire=expected.tolist(), previous_publication_us=self.last_publication_us,
                      accepted=False, attempts=[])
        self.records.append(record)
        self.runtime.mav.set_attitude_target_send(**fields)
        for _ in range(self.max_attempts):
            raw = self.listener()
            try:
                observed = parse_rate_publication(raw)
            except ValueError:
                record['attempts'].append(dict(raw=raw))
                continue
            record['attempts'].append(dict(raw=raw, **observed))
            # PX4 uORB printer uses %.5f for float fields. This is solely a
            # serialization tolerance; it changes no control/success limits.
            matched = (np.max(np.abs(expected-observed['wire'])) <= 5.01e-6
                       and observed['thrust_xy']==[0.,0.])
            ordered = observed['timestamp_us']>self.last_publication_us if fresh else observed['timestamp_us']>=self.last_publication_us
            if not (matched and ordered):
                continue
            self.previous = np.array([expected[0]*self.adapter.mapping.maximum,
                                      expected[1], -expected[2], -expected[3]])
            self.previous_submit_s = float(native_time_s)
            self.last_publication_us = observed['timestamp_us']
            record.update(accepted=True, publication_us=self.last_publication_us,
                          host_confirm_monotonic_s=time.monotonic(),
                          accepted_ctbr=self.previous.tolist())
            return self.previous.copy()
        raise RuntimeError('PX4 publication absent, stale or different; predecessor not updated')


def load_frozen_actor(checkpoint, residual_source):
    """Load original model classes read-only from explicitly pinned candidate."""
    import torch
    from .recurrent_full_task import RecurrentActor
    for name in ('contact_compact_residual','contact_kernel_residual'):
        qualified = 'rm27_asm2.'+name
        path = Path(residual_source)/(name+'.py')
        if qualified in sys.modules:
            if Path(sys.modules[qualified].__file__).resolve()!=path.resolve():
                raise ValueError('Residual implementation already loaded from another source')
        else:
            spec = importlib.util.spec_from_file_location(qualified,path)
            module = importlib.util.module_from_spec(spec)
            sys.modules[qualified] = module
            # Candidate sources are a read-only dependency, including caches.
            previous_bytecode = sys.dont_write_bytecode
            try:
                sys.dont_write_bytecode = True
                spec.loader.exec_module(module)
            finally:
                sys.dont_write_bytecode = previous_bytecode
    from rm27_asm2.contact_kernel_residual import CubicResidual
    cp = torch.load(checkpoint,map_location='cpu',weights_only=True)
    if cp['kernel']!='cubic':
        raise ValueError('Expected frozen cubic contact candidate')
    state = cp['actor']
    actor = RecurrentActor()
    actor.output = CubicResidual(actor.output,state['output.centers'],state['output.radii'],state['output.coefficients'])
    actor.load_state_dict(state,strict=True)
    actor.eval()
    for parameter in actor.parameters():
        parameter.requires_grad_(False)
    return actor


def flush_logger_after_terminal(runtime):
    """Drain PX4 logging with a separate clock, without advancing the plant.

    PX4 lockstep modules cannot stop while their clock is frozen. These sensor
    packets and discarded motor packets are post-episode cleanup only, never
    flight evidence. Neither NativeContact nor Runtime.advance is called.
    """
    started=time.monotonic()
    native_time=float(runtime.plant.data.time)
    native_tick=runtime.plant.native.tick
    stamp=int(runtime.decoder.last_timestamp)
    packets=[];stop=None
    try:
        for i in range(200):
            if time.monotonic()-started>5:
                raise TimeoutError('PX4 logger cleanup wall limit')
            stamp=(stamp//4000+1)*4000
            sensor=runtime.sensor.hil_sensor();sensor.time_usec=stamp
            runtime.hil.send(sensor)
            deadline=time.monotonic()+.5
            found=False
            while time.monotonic()<deadline and not found:
                if not runtime.pending:
                    if not select.select([runtime.sim],[],[],.02)[0]:continue
                    raw=runtime.sim.recv(65536)
                    if not raw:raise RuntimeError('PX4 disconnected during logger cleanup')
                    runtime.pending.extend(m for m in runtime.sim_parser.parse_buffer(raw) or [] if m.get_type()=='HIL_ACTUATOR_CONTROLS')
                while runtime.pending:
                    message=runtime.pending.popleft()
                    packets.append(dict(source_time_usec=int(message.time_usec),discarded_controls=list(message.controls[:4])))
                    found=found or message.time_usec>=stamp
            if not found:raise TimeoutError('PX4 cleanup actuator response absent')
            if i==9:
                stop=subprocess.Popen([str(runtime.binary.parent/'px4-logger'),'--instance',str(runtime.instance),'stop'],
                    stdout=subprocess.PIPE,stderr=subprocess.STDOUT,text=True)
            if stop is not None and stop.poll() is not None:
                output=stop.communicate(timeout=1)[0]
                if stop.returncode:raise RuntimeError('PX4 logger stop failed: '+output)
                return dict(status='PASS',native_time_s=native_time,native_tick=native_tick,
                    added_physics_steps=0,post_episode_sensor_packets=i+1,
                    last_cleanup_px4_time_usec=stamp,discarded_motor_packets=packets,
                    stop_output=output,wall_seconds=time.monotonic()-started)
        raise TimeoutError('PX4 logger cleanup packet limit')
    finally:
        if stop is not None and stop.poll() is None:
            stop.kill();stop.communicate(timeout=1)
        if runtime.plant.data.time!=native_time or runtime.plant.native.tick!=native_tick:
            raise RuntimeError('Logger cleanup illegally advanced the physical plant')
