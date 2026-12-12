"""SDL radio input and calibration, compatible with se3_radio_starter profiles.

No flight hardware output. Channel roles: right, forward, up, yaw_right.
"""
from __future__ import annotations

import json
import math
from pathlib import Path

CHANNELS = ('right', 'forward', 'up', 'yaw_right')


def normalize(raw, calibration):
    c = calibration
    if (c['sign'] not in (-1, 1) or not c['low'] < c['center'] < c['high']
            or not 0 <= c.get('deadzone', .08) < .5
            or not all(math.isfinite(x) for x in (raw, c['low'], c['center'], c['high']))):
        raise ValueError('Invalid axis calibration or input')
    delta = raw - c['center']
    span = c['high'] - c['center'] if delta >= 0 else c['center'] - c['low']
    value = max(-1., min(1., delta / span)) * c['sign']
    dead = c.get('deadzone', .08)
    return math.copysign(max(0., (abs(value) - dead) / (1 - dead)), value)


def mapped_input(profile, raw, buttons):
    if len(raw) != profile['axis_count'] or not all(math.isfinite(x) for x in raw):
        raise ValueError('Radio axes changed or nonfinite input')
    indices = [profile['axes'][key]['index'] for key in CHANNELS]
    if len(set(indices)) != 4 or any(i < 0 or i >= len(raw) for i in indices):
        raise ValueError('Four distinct valid stick axes required')
    sticks = [normalize(raw[i], profile['axes'][key]) for key, i in zip(CHANNELS, indices)]
    switch = profile['recovery_switch']
    index = switch['index']
    if switch['kind'] == 'axis':
        if index in indices or not 0 <= index < len(raw):
            raise ValueError('Recovery switch must use an independent axis')
        value = raw[index]
    elif switch['kind'] == 'button' and 0 <= index < len(buttons):
        value = buttons[index]
    else:
        raise ValueError('Invalid recovery switch mapping')
    off, on = switch['off'], switch['on']
    if not all(math.isfinite(x) for x in (off, on)) or abs(on - off) < .5:
        raise ValueError('Recovery switch endpoints too close')
    # Middle position is manual; only the calibrated ON endpoint requests recovery.
    recovery = abs(value - on) < abs(on - off) * .25
    return sticks, recovery


class Radio:
    def __init__(self, index=0):
        import os
        os.environ.setdefault('SDL_JOYSTICK_ALLOW_BACKGROUND_EVENTS', '1')
        import pygame
        self.pg = pygame
        pygame.init()
        self.screen = pygame.display.set_mode((880, 410))
        pygame.display.set_caption('ASM2 Recovery — SIMULATOR ONLY')
        self.font = pygame.font.Font(None, 24)
        for i in range(pygame.joystick.get_count()):
            print(i, pygame.joystick.Joystick(i).get_name())
        if not 0 <= index < pygame.joystick.get_count():
            pygame.quit()
            raise RuntimeError('No selected USB joystick. Connect RadioMaster in USB Joystick mode.')
        self.joy = pygame.joystick.Joystick(index)
        self.joy.init()
        self.connected = True

    def read(self):
        keys = set()
        for event in self.pg.event.get():
            if event.type == self.pg.QUIT:
                keys.add('quit')
            if event.type == self.pg.KEYDOWN:
                keys.add(self.pg.key.name(event.key))
            if event.type == self.pg.JOYDEVICEREMOVED and event.instance_id == self.joy.get_instance_id():
                self.connected = False
        if not self.connected or not self.joy.get_attached():
            raise RuntimeError('Radio disconnected: simulation stopped; reconnect and restart.')
        return ([self.joy.get_axis(i) for i in range(self.joy.get_numaxes())],
                [self.joy.get_button(i) for i in range(self.joy.get_numbuttons())], keys)

    def draw(self, lines):
        self.screen.fill((20, 23, 28))
        for i, line in enumerate(lines):
            self.screen.blit(self.font.render(str(line), True, (225, 230, 240)), (15, 15 + i * 30))
        self.pg.display.flip()

    def validate(self, profile):
        if profile.get('version') != 1 or profile['guid'] != self.joy.get_guid() or profile['axis_count'] != self.joy.get_numaxes():
            raise ValueError('Calibration device/version mismatch; calibrate this USB connection.')

    def close(self):
        self.pg.quit()


def setup_radio(path: Path, *, calibrate=False, index=0):
    """Interactive capture: neutral, each positive/negative endpoint, switch OFF/ON."""
    import time
    radio = Radio(index)
    samples = []
    prompts = ['Center ALL sticks (including throttle)']
    for name in CHANNELS:
        prompts += [f'ONLY {name}: full POSITIVE direction', f'ONLY {name}: full NEGATIVE direction']
    prompts += ['Recovery switch OFF; sticks centered', 'Recovery switch ON; other controls unchanged']
    try:
        if calibrate and path.exists():
            raise FileExistsError(f'Refusing to overwrite calibration: {path}')
        while True:
            raw, buttons, keys = radio.read()
            if 'escape' in keys or 'quit' in keys:
                return
            radio.draw([radio.joy.get_name(),
                        prompts[len(samples)] if calibrate else 'Axis/button monitor (ESC exits)',
                        'ENTER captures; hold endpoints still. Positive: right / forward / up / yaw right.',
                        *['  '.join(f'a{i}: {raw[i]:+.3f}' for i in range(j, min(j+4, len(raw))))
                          for j in range(0, len(raw), 4)],
                        f'buttons: {buttons}'])
            if calibrate and 'return' in keys:
                samples.append((raw, buttons))
                if len(samples) == len(prompts):
                    center = samples[0][0]
                    axes = {}
                    used = set()
                    for j, name in enumerate(CHANNELS):
                        positive, negative = samples[1 + 2*j][0], samples[2 + 2*j][0]
                        scores = [min(abs(p-c), abs(n-c)) if (p-c)*(n-c) < 0 else 0
                                  for p, n, c in zip(positive, negative, center)]
                        i = max(range(len(scores)), key=scores.__getitem__)
                        if scores[i] < .2 or i in used or sum(s > .65 * scores[i] for s in scores) != 1:
                            raise ValueError('Ambiguous/duplicate stick axis; rerun calibration one axis at a time.')
                        used.add(i)
                        axes[name] = dict(index=i, low=min(positive[i], negative[i]),
                                          high=max(positive[i], negative[i]), center=center[i],
                                          sign=1 if positive[i] > center[i] else -1, deadzone=.08)
                    switches = []
                    for kind, offset in [('axis', 0), ('button', 1)]:
                        for i, (off, on) in enumerate(zip(samples[-2][offset], samples[-1][offset])):
                            if abs(off-on) >= .5 and not (kind == 'axis' and i in used):
                                switches.append(dict(kind=kind, index=i, off=off, on=on))
                    if len(switches) != 1:
                        raise ValueError('Move only ONE independent switch OFF -> ON; ambiguous mapping.')
                    profile = dict(version=1, name=radio.joy.get_name(), guid=radio.joy.get_guid(),
                                   axis_count=len(center), axes=axes, recovery_switch=switches[0])
                    mapped_input(profile, *samples[-1])
                    path.parent.mkdir(parents=True, exist_ok=True)
                    with path.open('x') as stream:
                        json.dump(profile, stream, indent=2)
                    print(f'Saved calibration: {path}')
                    return
            time.sleep(1/60)
    finally:
        radio.close()
