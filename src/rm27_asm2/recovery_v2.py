"""Versioned R-M2 recovery action and allocation interface.

The v1 recurrent interface remains in :mod:`recurrent_full_task`.  This module
owns only the R-M2 contract, so a later policy can use wider angular-rate
authority without changing the frozen actor's input or decoder.
"""

from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Any

import numpy as np
import torch

from .flight import FlightProfile


INTERFACE_VERSION = "rm27.recovery_interface/2"
SUPPORTED_RATE_LIMITS_RAD_S = (10.0, 15.0)


def _finite_torch(value: torch.Tensor, last_dim: int | None = None) -> None:
    if not isinstance(value, torch.Tensor) or not value.is_floating_point():
        raise ValueError("Expected a floating-point torch tensor")
    if last_dim is not None and (value.ndim == 0 or value.shape[-1] != last_dim):
        raise ValueError(f"Expected the last dimension to be {last_dim}")
    if not torch.isfinite(value).all():
        raise ValueError("Tensor values must be finite")


def validate_rate_limit(profile: FlightProfile, rate_limit_rad_s: float) -> float:
    """Validate R-M2 authority against the profile's native rate contract."""
    limit = float(rate_limit_rad_s)
    if not math.isfinite(limit) or limit <= 0.0:
        raise ValueError("rate_limit_rad_s must be finite and positive")
    if limit > profile.native_rate_limit_rad_s:
        raise ValueError(
            "R-M2 rate authority cannot exceed the profile native rate limit"
        )
    if not any(math.isclose(limit, supported, rel_tol=0.0, abs_tol=1e-12)
               for supported in SUPPORTED_RATE_LIMITS_RAD_S):
        raise ValueError("R-M2 currently supports only ±10 or ±15 rad/s")
    return limit


def _validate_unbound_rate_limit(rate_limit_rad_s: float) -> float:
    limit = float(rate_limit_rad_s)
    if (not math.isfinite(limit) or limit <= 0.0
            or not any(math.isclose(limit, supported, rel_tol=0.0, abs_tol=1e-12)
                       for supported in SUPPORTED_RATE_LIMITS_RAD_S)):
        raise ValueError("R-M2 currently supports only finite ±10 or ±15 rad/s")
    return limit


def _validate_thrust_scalars(hover_thrust_N: float, max_rotor_thrust_N: float) -> tuple[float, float]:
    hover = float(hover_thrust_N)
    maximum = float(max_rotor_thrust_N)
    if (not math.isfinite(hover) or not math.isfinite(maximum)
            or hover <= 0.0 or maximum <= 0.0 or hover >= 4.0 * maximum):
        raise ValueError("Expected positive hover and rotor thrust values with hover below full collective")
    return hover, maximum


def collective_from_tanh_v2(raw_collective: torch.Tensor, *, hover_thrust_N: float,
                            max_rotor_thrust_N: float) -> torch.Tensor:
    """Map a tanh collective action to physical total thrust.

    The explicit zero branch preserves the hover anchor exactly in floating
    point.  The negative and positive branches are continuous at zero.
    """
    _finite_torch(raw_collective)
    hover, maximum = _validate_thrust_scalars(hover_thrust_N, max_rotor_thrust_N)
    a = raw_collective.tanh()
    lower = hover * (a + 1.0)
    upper = hover + a * (4.0 * maximum - hover)
    return torch.where(a == 0, raw_collective.new_tensor(hover), torch.where(a < 0, lower, upper))


def tanh_from_collective_v2(collective_N: torch.Tensor, *, hover_thrust_N: float,
                            max_rotor_thrust_N: float) -> torch.Tensor:
    """Return the bounded tanh-space value inverse to the collective mapping."""
    _finite_torch(collective_N)
    hover, maximum = _validate_thrust_scalars(hover_thrust_N, max_rotor_thrust_N)
    full = 4.0 * maximum
    if torch.any((collective_N < 0.0) | (collective_N > full)):
        raise ValueError("Collective thrust is outside [0, 4*max_rotor_thrust_N]")
    negative = collective_N / hover - 1.0
    positive = (collective_N - hover) / (full - hover)
    return torch.where(collective_N == hover, collective_N.new_zeros(()),
                       torch.where(collective_N < hover, negative, positive)).clamp(-1.0, 1.0)


def decode_action_v2(raw_action: torch.Tensor, *, hover_thrust_N: float,
                     max_rotor_thrust_N: float, rate_limit_rad_s: float,
                     profile: FlightProfile | None = None) -> torch.Tensor:
    """Decode raw ``[p, q, r, collective]`` into physical ``[T, p, q, r]``."""
    _finite_torch(raw_action, 4)
    limit = (validate_rate_limit(profile, rate_limit_rad_s) if profile is not None
             else _validate_unbound_rate_limit(rate_limit_rad_s))
    a = raw_action.tanh()
    collective = collective_from_tanh_v2(
        raw_action[..., 3], hover_thrust_N=hover_thrust_N,
        max_rotor_thrust_N=max_rotor_thrust_N,
    )
    rates = limit * a[..., :3]
    return torch.cat((collective[..., None], rates), dim=-1)


def normalize_accepted_ctbr_v2(accepted_ctbr: torch.Tensor, *, hover_thrust_N: float,
                               max_rotor_thrust_N: float, rate_limit_rad_s: float,
                               profile: FlightProfile | None = None) -> torch.Tensor:
    """Invert the v2 physical command into actor previous-command order."""
    _finite_torch(accepted_ctbr, 4)
    limit = (validate_rate_limit(profile, rate_limit_rad_s) if profile is not None
             else _validate_unbound_rate_limit(rate_limit_rad_s))
    _validate_thrust_scalars(hover_thrust_N, max_rotor_thrust_N)
    if torch.any(accepted_ctbr[..., 1:].abs() > limit + 1e-7):
        raise ValueError("Accepted CTBR rate exceeds the configured v2 authority")
    collective = tanh_from_collective_v2(
        accepted_ctbr[..., 0], hover_thrust_N=hover_thrust_N,
        max_rotor_thrust_N=max_rotor_thrust_N,
    )
    previous = torch.cat((accepted_ctbr[..., 1:] / limit, collective[..., None]), dim=-1)
    if torch.any(previous.abs() > 1.0 + 1e-6):
        raise ValueError("Accepted CTBR inverse normalization is outside [-1, 1]")
    return previous


def actor_input_v2(observation45: torch.Tensor, accepted_ctbr: torch.Tensor, *,
                   hover_thrust_N: float, max_rotor_thrust_N: float,
                   rate_limit_rad_s: float, observation_time_s: float,
                   command_apply_time_s: float, source_id: str, epoch: str,
                   input_kind: str, profile: FlightProfile | None = None) -> torch.Tensor:
    """Build a 49D v2 observation using the last accepted command only."""
    _finite_torch(observation45, 45)
    _finite_torch(accepted_ctbr, 4)
    if observation45.shape[:-1] != accepted_ctbr.shape[:-1]:
        raise ValueError("Observation and accepted CTBR batch shapes must agree")
    if (not source_id or not epoch
            or input_kind not in {"ESTIMATED_REGISTERED", "SIMULATOR_DEVELOPMENT", "SYNTHETIC_TEST"}
            or not math.isfinite(float(observation_time_s))
            or not math.isfinite(float(command_apply_time_s))
            or command_apply_time_s > observation_time_s):
        raise ValueError("Missing provenance or predecessor command is from the future")
    repeated = observation45[..., :3].repeat(*([1] * (observation45.ndim - 1)), 10)
    if not torch.equal(observation45[..., :30], repeated):
        raise ValueError("Original 0:30 features must repeat the current goal-COM ten times")
    previous = normalize_accepted_ctbr_v2(
        accepted_ctbr, hover_thrust_N=hover_thrust_N,
        max_rotor_thrust_N=max_rotor_thrust_N, rate_limit_rad_s=rate_limit_rad_s,
        profile=profile,
    )
    return torch.cat((observation45, previous), dim=-1)


@dataclass(frozen=True)
class AllocationResult:
    """Physical v2 allocation with clipping evidence and no veto semantics."""

    target_thrust_N: np.ndarray
    requested_thrust_N: np.ndarray
    saturation_mask: np.ndarray
    saturation_ratio: float
    allocation_veto: bool = False

    def __iter__(self):
        yield self.target_thrust_N
        yield self.saturation_mask


def allocate_ctbr_v2(profile: FlightProfile, command: Any, body_rates: Any,
                     *, rate_limit_rad_s: float) -> AllocationResult:
    """Allocate CTBR under ±10/±15 authority and clip each rotor physically."""
    limit = validate_rate_limit(profile, rate_limit_rad_s)
    command_array = np.asarray(command, dtype=np.float64)
    rates_array = np.asarray(body_rates, dtype=np.float64)
    single = command_array.ndim == 1
    if single:
        command_array = command_array[None, :]
        rates_array = rates_array[None, :]
    if command_array.ndim != 2 or command_array.shape[1] != 4 or rates_array.shape != (len(command_array), 3):
        raise ValueError("Expected CTBR shape (N,4) and body-rate shape (N,3)")
    if not np.isfinite(command_array).all() or not np.isfinite(rates_array).all():
        raise ValueError("CTBR commands and body rates must be finite")
    collective = np.clip(command_array[:, :1], 0.0, 4.0 * profile.max_rotor_thrust_N)
    setpoint = np.clip(command_array[:, 1:], -limit, limit)
    angular_accel = profile.rate_gain_per_s * (setpoint - rates_array)
    inertia = profile.inertia_kg_m2
    torque = angular_accel @ inertia.T + np.cross(rates_array, rates_array @ inertia.T)
    requested = np.concatenate((collective, torque), axis=1) @ profile.inverse_mixer.T
    saturation_mask = (requested < 0.0) | (requested > profile.max_rotor_thrust_N)
    target = np.clip(requested, 0.0, profile.max_rotor_thrust_N)
    ratio = float(np.mean(saturation_mask)) if saturation_mask.size else 0.0
    result = AllocationResult(target, requested, saturation_mask, ratio, False)
    if single:
        return AllocationResult(target[0], requested[0], saturation_mask[0], ratio, False)
    return result


def preflight_v2(profile: FlightProfile, *, rate_limits_rad_s: tuple[float, ...] = SUPPORTED_RATE_LIMITS_RAD_S) -> dict[str, Any]:
    """Return deterministic interface checks suitable for an R-M2 receipt."""
    validated = [validate_rate_limit(profile, value) for value in rate_limits_rad_s]
    hover = profile.hover_thrust_N
    anchor = collective_from_tanh_v2(torch.zeros(1, dtype=torch.float64), hover_thrust_N=hover,
                                     max_rotor_thrust_N=profile.max_rotor_thrust_N)[0]
    if float(anchor) != float(hover):
        raise RuntimeError("v2 collective hover anchor is not exact")
    return {
        "interface_version": INTERFACE_VERSION,
        "rate_limits_rad_s": validated,
        "native_rate_limit_rad_s": profile.native_rate_limit_rad_s,
        "hover_anchor_exact": True,
        "allocation_veto": False,
        "rotor_clip_range_N": [0.0, profile.max_rotor_thrust_N],
    }

