"""Saved-record checks, not simulator restore or live control authority.

Truth is used only to inspect the physical boundary. Previously computed
estimated-state Actor outputs stay immutable and are joined by ID and hash.
"""
import numpy as np


def join_shadow(branch, shadow):
    if (branch['scenario_id'] != shadow['snapshot_id']
            or branch['snapshot_sha256'] != shadow['snapshot_sha256']
            or branch['source_family_id'] != shadow['source_family']):
        raise ValueError('Branch/shadow source identity mismatch')
    if abs(branch['truth_native']['native_time_s']-shadow['state_time_s']) > 1e-9:
        raise ValueError('Native/estimated timestamp binding mismatch')
    if shadow['observation_origin'] != 'ESTIMATED, not diagnostic truth':
        raise ValueError('Only archived estimated-input shadow output is supported')
    return np.asarray(shadow['shadow_allocated_motor_targets_N'], dtype=np.float64).copy()


def filter_endpoint(actual, target, duration_s, tau_s):
    """Analytic actuator-only consistency equation; does not integrate flight."""
    actual, target = np.asarray(actual, dtype=np.float64), np.asarray(target, dtype=np.float64)
    if actual.shape != (4,) or target.shape != (4,) or not np.isfinite([actual, target]).all():
        raise ValueError('Expected four finite motor activations and targets')
    if not np.isfinite([duration_s, tau_s]).all() or duration_s <= 0 or tau_s <= 0:
        raise ValueError('Expected positive finite filter duration and time constant')
    return actual + (target-actual)*(-np.expm1(-duration_s/tau_s))


def inspect_interval(branch, next_integration):
    """Compare recorded endpoints with next-command and wrong-held predictions."""
    timing = branch['actuator_timing']
    layout = branch['integration']['layout']
    if timing['filter'] != 'filterexact' or timing['actearly'] is not False:
        raise ValueError('Unsupported source filter semantics')
    first = np.asarray(branch['integration']['values'], dtype=np.float64)
    last = np.asarray(next_integration, dtype=np.float64)
    if first.shape != (63,) or last.shape != (63,) or not np.isfinite([first,last]).all():
        raise ValueError('Expected complete finite recorded 63D integration rows')
    dt = float(last[0]-first[0])
    if abs(dt-timing['control_dt_s']) > 1e-12:
        raise ValueError('Adjacent recorded control boundary required')
    act_slice = slice(*layout['act'])
    ctrl_slice = slice(*layout['ctrl'])
    actual = np.asarray(timing['actual_activation_N'], float)
    held = np.asarray(timing['predecessor_held_targets_N'], float)
    issued = np.asarray(timing['same_boundary_next_targets_N'], float)
    if (not np.array_equal(first[act_slice], actual)
            or not np.array_equal(first[ctrl_slice][1:], held)
            or not np.array_equal(last[ctrl_slice][1:], issued)):
        raise ValueError('Recorded state/held/issued command binding mismatch')
    predicted = filter_endpoint(actual, issued, dt, timing['time_constant_s'])
    wrong = filter_endpoint(actual, held, dt, timing['time_constant_s'])
    return dict(duration_s=dt, actual_start_N=actual.tolist(),
                recorded_end_N=last[act_slice].tolist(),
                predicted_end_N=predicted.tolist(),
                max_correct_error_N=float(np.max(np.abs(predicted-last[act_slice]))),
                max_wrong_held_error_N=float(np.max(np.abs(wrong-last[act_slice]))),
                recorded_command_change_N=(issued-held).tolist())
