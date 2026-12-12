"""Non-actuating analysis of pinned, already verified offline G0 projections.

This is not a runtime consumer or an admission/physical-branch substitute.
No plant, command publisher, filter evolution or policy update is constructed.
"""
from hashlib import sha256
import json
from pathlib import Path

import numpy as np

from simpleflight_lab.stage1_native_eval import NativeActor


def read_pinned_json(path, expected_sha256):
    raw = Path(path).read_bytes()
    if sha256(raw).hexdigest() != expected_sha256:
        raise ValueError(f"Content identity mismatch: {path}")
    return json.loads(raw)


def projection_rows(receipt, expected_ids):
    """Only consume successful estimated projections in the declared order."""
    if receipt.get('status') != 'PASS' or receipt.get('scope') != (
            'RECORDED_SIMULATION_STATIC_REFERENCE_OFFLINE_PROJECTION_ONLY'):
        raise ValueError('Expected verified offline estimated projection receipt')
    rows = receipt['rows']
    if [r['snapshot_id'] for r in rows] != list(expected_ids):
        raise ValueError('Scenario identities/order differ from frozen manifest')
    for row in rows:
        if row['status'] != 'PASS' or row['inputs']['trusted'] is not False:
            raise ValueError('Projection status/trust differs from offline scope')
        x = np.asarray(row['observation_45'], dtype=np.float32)
        if x.shape != (45,) or not np.isfinite(x).all():
            raise ValueError('Expected finite 45D projection')
    return rows


def decode_action(action, hover_thrust_N):
    """Match terminal_native_eval.load_controller, including float32 arithmetic."""
    action = np.asarray(action)
    if action.shape != (4,) or action.dtype != np.float32 or not np.isfinite(action).all():
        raise ValueError('Expected finite float32 actor [p,q,r,T]')
    if np.any(np.abs(action) > 1):
        raise ValueError('Expected tanh action bounds')
    return np.r_[hover_thrust_N*(1.+.5*action[3]), 2.*action[:3]]


def shadow_command(observation, layers, hover_thrust_N):
    x = np.asarray(observation, dtype=np.float32)
    if x.shape != (45,) or not np.isfinite(x).all():
        raise ValueError('Expected finite 45D projection')
    action = np.tanh(NativeActor.mean(x[None, :], layers))[0]
    return action, decode_action(action, hover_thrust_N)
