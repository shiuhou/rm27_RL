"""Round-4 reward for gentle surface contact.

The functions in this module provide learning-shaped signals only.  They do
not import or mutate :class:`ContactScorerV2` thresholds.  A success bonus is
accepted only from a result already produced by the independent scorer.
"""

from __future__ import annotations

from dataclasses import dataclass
import math

import numpy as np

from .contact_environment import PlatformSpec


@dataclass(frozen=True)
class RewardConfig:
    # Historical defaults reproduce R4. The finite-horizon candidate is opt-in.
    terminal_potential_zero: bool = False
    # Keep reward shaping on the exact discount used by simpleflight_lab PPO.
    gamma: float = .995
    success_bonus: float = 40.0
    quality_bonus: float = 5.0
    failed_contact_penalty: float = 1.5
    timeout_penalty: float = 5.0
    potential_scale: float = 1.5
    crash_penalty: float = 24.0
    step_cost: float = .008
    distance_weight: float = 1.0
    alignment_weight: float = 1.0
    normal_speed_weight: float = .5
    tangential_prediction_weight: float = .5
    body_rate_weight: float = .005
    distance_scale_m: float = .5
    speed_slope: float = .5
    far_speed_m_s: float = 2.0

    def __post_init__(self) -> None:
        if not all(math.isfinite(value) for value in self.__dict__.values()):
            raise ValueError("Reward configuration must be finite")
        if not 0 < self.gamma <= 1 or self.step_cost <= 0:
            raise ValueError("Reward discount and step cost are invalid")

    @classmethod
    def finite_horizon_candidate(cls) -> "RewardConfig":
        """Undiscounted 3-second task with equal terminal potential for all outcomes."""
        return cls(gamma=1.0, terminal_potential_zero=True)


def _contact_velocity(state: dict, airframe_reference_body_m: np.ndarray) -> np.ndarray:
    rotation = np.asarray(state["rotation"], dtype=float)
    return (np.asarray(state["velocity"], dtype=float)
            + np.cross(rotation @ np.asarray(state["body_rate"], dtype=float),
                       rotation @ airframe_reference_body_m))


def reward_potential(state: dict, platform: PlatformSpec, config: RewardConfig,
                     airframe_reference_body_m: np.ndarray) -> float:
    position = np.asarray(state["position"], dtype=float)
    rotation = np.asarray(state["rotation"], dtype=float)
    contact_point = position + rotation @ airframe_reference_body_m
    local_position = platform.rotation.T @ (contact_point - platform.surface_center_m)
    distance = float(np.linalg.norm(local_position))
    gate = math.exp(-distance / config.distance_scale_m)
    contact_velocity = _contact_velocity(state, airframe_reference_body_m)
    local_velocity = platform.rotation.T @ contact_velocity
    normal_speed = -float(platform.normal_world @ contact_velocity)
    target_speed = min(.5 * (0.02 + .35) + config.speed_slope * distance,
                       config.far_speed_m_s)
    alignment = math.acos(float(np.clip(rotation[:, 2] @ platform.normal_world, -1., 1.)))
    height = float(local_position[2])
    predicted_tangent = local_velocity[:2]
    if 0 <= height < .12 and normal_speed > 0 and height / normal_speed <= .15:
        gravity_local = platform.rotation.T @ np.array([0., 0., -9.81])
        predicted_tangent = predicted_tangent + gravity_local[:2] * (height / normal_speed)
    cost = (config.distance_weight * distance
            + gate * (config.alignment_weight * alignment ** 2
                      + config.normal_speed_weight * (normal_speed - target_speed) ** 2
                      + config.tangential_prediction_weight * float(predicted_tangent @ predicted_tangent)
                      + config.body_rate_weight * float(np.asarray(state["body_rate"]) @ np.asarray(state["body_rate"]))))
    return -config.potential_scale * math.tanh(float(cost) / config.potential_scale)


def success_quality(metrics: dict) -> float:
    """Return a bounded quality factor from already-scored metrics."""
    alignment = float(metrics["alignment_deg"]) / 8.0
    normal_speed = float(metrics["normal_approach_speed_m_s"])
    speed_quality = math.exp(-((normal_speed - .185) / .165) ** 2)
    rate_quality = math.exp(-(float(metrics["body_rate_rad_s"]) / 1.5) ** 2)
    return float(math.exp(-alignment ** 2) * speed_quality * rate_quality)


def contact_excess_cost(metrics: dict, platform: PlatformSpec) -> float:
    normal = metrics["normal_approach_speed_m_s"]
    usable = platform.half_size_m - platform.edge_margin_m
    position = np.abs(metrics["platform_position_m"][:2])
    excess = np.array([max(.02 - normal, normal - .35, 0.) / .33,
                       max(metrics["tangential_speed_m_s"] / .25 - 1., 0.),
                       max(metrics["alignment_deg"] / 8. - 1., 0.),
                       max(metrics["body_rate_rad_s"] / 1.5 - 1., 0.),
                       *np.maximum(position / usable - 1., 0.)])
    return float(excess @ excess)


def reward_step(previous: dict, current: dict, *, done: bool, scorer_result: dict | None,
                platform: PlatformSpec, config: RewardConfig,
                airframe_reference_body_m: np.ndarray) -> float:
    phi_previous = reward_potential(previous, platform, config, airframe_reference_body_m)
    success = done and scorer_result is not None and scorer_result.get("outcome") == "SUCCESS"
    zero_terminal = success or (done and config.terminal_potential_zero)
    phi_current = 0.0 if zero_terminal else reward_potential(current, platform, config, airframe_reference_body_m)
    value = config.gamma * phi_current - phi_previous - config.step_cost
    if done and scorer_result is not None:
        outcome = scorer_result.get("outcome")
        if outcome == "SUCCESS":
            value += config.success_bonus + config.quality_bonus * success_quality(scorer_result["metrics"])
        elif outcome == "CRASH":
            value -= config.crash_penalty
        elif outcome == "TIMEOUT" or scorer_result.get("reason") in {"TIMEOUT", "NO_DESIGNATED_TOUCH"}:
            value -= config.timeout_penalty
        elif scorer_result.get("reason") in {"KINEMATIC_GATE", "FIRST_TOUCH_UNLOADED"}:
            value -= config.failed_contact_penalty + contact_excess_cost(scorer_result["metrics"], platform)
    return float(value)


def contact_cost(metrics: dict) -> float:
    return float(metrics["normal_approach_speed_m_s"] > .35
                 or metrics["tangential_speed_m_s"] > .25
                 or metrics["body_rate_rad_s"] > 1.5)


def counterexample_report() -> dict:
    """Run the five deterministic pre-training reward checks."""
    platform = PlatformSpec.m2_inclined_27p5()
    config = RewardConfig()
    reference = np.array([0., 0., -.01986282])
    rotation = platform.rotation.copy()
    origin = platform.surface_center_m + platform.normal_world * .3

    def state(position=origin, velocity=None, body_rate=None, body_rotation=rotation):
        return {"position": np.asarray(position), "velocity": np.zeros(3) if velocity is None else np.asarray(velocity),
                "rotation": np.asarray(body_rotation), "body_rate": np.zeros(3) if body_rate is None else np.asarray(body_rate)}

    slow_state = state(velocity=-.15 * platform.normal_world)
    fast_state = state(velocity=-1.0 * platform.normal_world)
    hover_states = [state()] * 300
    slow_states = [state(position=platform.surface_center_m + platform.normal_world * d,
                         velocity=-.15 * platform.normal_world)
                   for d in np.linspace(.3, .01, 60)]
    fast_states = [state(position=platform.surface_center_m + platform.normal_world * d,
                         velocity=-1.0 * platform.normal_world)
                   for d in np.linspace(.3, .01, 60)]

    def rollout(states, result=None):
        total = 0.0
        discount = 1.0
        for index in range(len(states) - 1):
            done = index == len(states) - 2
            total += discount * reward_step(states[index], states[index + 1], done=done,
                                            scorer_result=result if done else None,
                                            platform=platform, config=config,
                                            airframe_reference_body_m=reference)
            discount *= config.gamma
        return total

    success_metrics = {"alignment_deg": 2., "normal_approach_speed_m_s": .15,
                       "tangential_speed_m_s": .05, "body_rate_rad_s": .2}
    success_result = {"outcome": "SUCCESS", "metrics": success_metrics}
    crash_result = {"outcome": "CRASH"}
    centered = state(position=platform.surface_center_m + platform.normal_world * .01)
    far_center = state(position=platform.surface_center_m + platform.normal_world * .3)
    angle = np.deg2rad(27.5)
    tilt = np.array([[np.cos(angle), 0., np.sin(angle)],
                     [0., 1., 0.], [-np.sin(angle), 0., np.cos(angle)]])
    tilted = rotation @ tilt
    report = {
        "hover_below_slow_success": rollout(hover_states) < rollout(slow_states, success_result),
        "fast_below_slow_success": rollout(fast_states, crash_result) < rollout(slow_states, success_result),
        "centroid_near_without_contact_no_success_bonus": reward_step(far_center, centered, done=True,
            scorer_result={"outcome": "MISS"}, platform=platform, config=config,
            airframe_reference_body_m=reference) == reward_step(far_center, centered, done=True,
            scorer_result=None, platform=platform, config=config,
            airframe_reference_body_m=reference),
        "rotation_is_not_penalized_at_far_distance": abs(
            reward_potential(far_center, platform, config, reference)
            - reward_potential(state(body_rotation=tilted), platform, config, reference)) < .5,
        "abort_timeout_not_better_than_contact_attempt": rollout(hover_states[:60]) < rollout(slow_states, success_result),
    }
    # Identical initial state and horizon for the contact funnel ordering.
    near_miss = dict(success_metrics, alignment_deg=8.1, platform_position_m=[0., 0., 0.])
    hard_miss = dict(near_miss, alignment_deg=30., normal_approach_speed_m_s=1.0,
                     tangential_speed_m_s=.9, body_rate_rad_s=4., platform_position_m=[.2, .2, 0.])
    shared_start = [state()]
    slow = shared_start + slow_states[1:]
    hover = shared_start * len(slow)
    escape = shared_start + [state(position=origin + platform.normal_world * .001 * i,
                                   velocity=.2 * platform.normal_world) for i in range(1, 601)]
    checks = {}
    for reason in ("KINEMATIC_GATE", "FIRST_TOUCH_UNLOADED"):
        def miss(metrics):
            return {"outcome": "MISS", "reason": reason, "metrics": metrics}
        timeout = {"outcome": "MISS", "reason": "NO_DESIGNATED_TOUCH"}
        values = dict(success=rollout(slow, success_result), marginal=rollout(slow, miss(near_miss)),
                      hover_timeout=rollout(hover, timeout),
                      full_horizon_timeout=rollout(shared_start * 601, timeout),
                      escape_timeout=rollout(escape, timeout),
                      hard_contact=rollout(shared_start + fast_states[1:], miss(hard_miss)),
                      crash=rollout(shared_start + fast_states[1:], crash_result))
        checks[reason] = values
        low = max(values["hard_contact"], values["crash"])
        report[reason + "_ordered"] = all(values["success"] > values["marginal"] > values[k] > low
                                          for k in ("hover_timeout", "full_horizon_timeout", "escape_timeout"))
        report[reason + "_hard_close_to_crash"] = abs(values["hard_contact"] - values["crash"]) < 1.
    edge = {"outcome": "SUCCESS", "metrics": dict(success_metrics, alignment_deg=8.,
            normal_approach_speed_m_s=.35, tangential_speed_m_s=.25, body_rate_rad_s=1.5)}
    long_approach = shared_start + [state(position=origin - platform.normal_world * .00055 * i,
                                         velocity=-.11 * platform.normal_world) for i in range(1, 501)]
    long_return = rollout(long_approach, edge)
    report["long_boundary_success_positive"] = long_return > 1.
    report["hover_step_negative"] = config.step_cost > (1. - config.gamma) * config.potential_scale
    report["all_pass"] = all(report.values())
    report["discounted_returns"] = {**checks, "boundary_success_500_steps": long_return}
    return report


__all__ = ["RewardConfig", "contact_cost", "counterexample_report", "reward_potential", "reward_step"]
