"""Versioned 27.5 degree contact scorer, independent from the legacy scorer.

This module consumes collider traces and never provides a reward or training
signal.  Its candidate thresholds are explicit configuration so P0 values can
be frozen after the non-training S1--S3 evidence review.
"""

from __future__ import annotations

from dataclasses import asdict, dataclass
import hashlib
import json
import math
from typing import Sequence

import numpy as np

from .contact_environment import PlatformSpec
from .flight_suite import rotation_matrix


PATCH_GROUPS = frozenset(("contact_front", "contact_rear"))


@dataclass(frozen=True)
class ContactScorerV2Config:
    """Candidate P0 values for Scorer v2.

    ``status`` is ``FROZEN`` after the P0 decision.  A qualifying
    event is sustained compressive loading on one designated contact group.
    Dual-group loading is retained as a secondary contact-quality diagnostic.
    """

    version: str = "rm27.contact_scorer_v2/1"
    status: str = "FROZEN"
    window_s: float = .0016
    first_load_delay_s: float = .001
    t_end_s: float = 3.0
    normal_impulse_min_N_s: float = 1e-7
    load_confirm_steps: int = 3
    normal_speed_min_m_s: float = .02
    normal_speed_max_m_s: float = .35
    tangent_speed_max_m_s: float = .25
    alignment_max_deg: float = 8.0
    body_rate_max_rad_s: float = 1.5
    plane_error_max_m: float = .0006
    penetration_max_m: float = .00025
    crash_penetration_m: float = .005
    provenance: str = "S1 revised sustained single-group load event; dual-group timing retained as secondary quality"

    def __post_init__(self) -> None:
        values = (self.window_s, self.first_load_delay_s, self.t_end_s, self.normal_impulse_min_N_s,
                  self.normal_speed_min_m_s, self.normal_speed_max_m_s,
                  self.tangent_speed_max_m_s, self.alignment_max_deg,
                  self.body_rate_max_rad_s, self.plane_error_max_m,
                  self.penetration_max_m, self.crash_penetration_m)
        if not all(math.isfinite(value) for value in values) or any(value < 0 for value in values):
            raise ValueError("Scorer v2 candidate values must be finite and non-negative")
        if self.window_s <= 0 or self.first_load_delay_s <= 0 or self.t_end_s <= 0:
            raise ValueError("Scorer v2 timing windows must be positive")
        if not isinstance(self.load_confirm_steps, int) or self.load_confirm_steps < 1:
            raise ValueError("Scorer v2 load confirmation steps must be a positive integer")
        if self.normal_speed_max_m_s < self.normal_speed_min_m_s:
            raise ValueError("Scorer v2 normal-speed bounds are invalid")
        if self.status not in {"PROPOSED", "FROZEN"}:
            raise ValueError("Scorer v2 status must be PROPOSED or FROZEN")

    @property
    def sha256(self) -> str:
        return hashlib.sha256(json.dumps(asdict(self), sort_keys=True).encode()).hexdigest()


def _angle_deg(first: np.ndarray, second: np.ndarray) -> float:
    return float(np.rad2deg(np.arccos(np.clip(float(first @ second), -1., 1.))))


class ContactScorerV2:
    """Evaluate complete traces with Crash > Success > Miss precedence."""

    def __init__(self, platform: PlatformSpec, config: ContactScorerV2Config | None = None):
        self.platform = platform
        self.config = ContactScorerV2Config() if config is None else config
        self.reset()

    def reset(self) -> None:
        self._result = None

    def reset_incremental(self) -> None:
        """Reset the streaming state used by the environment control loop."""
        self._inc_result = None
        self._inc_dt = .0001
        self._inc_seen_sample = False
        self._inc_previous_sample = None
        self._inc_first_touch = None
        self._inc_first_designated = None
        self._inc_load_ticks = {group: None for group in PATCH_GROUPS}
        self._inc_load_rows = {group: None for group in PATCH_GROUPS}
        self._inc_load_streaks = {group: 0 for group in PATCH_GROUPS}
        self._inc_last_loaded_tick = {group: None for group in PATCH_GROUPS}
        self._inc_event_ticks = {group: None for group in PATCH_GROUPS}
        self._inc_event_rows = {group: None for group in PATCH_GROUPS}
        self._inc_event_pre_samples = {group: None for group in PATCH_GROUPS}

    def _incremental_common(self) -> dict:
        return {
            "config_sha256": self.config.sha256,
            "first_touch": self._inc_first_touch,
            "first_designated": self._inc_first_designated,
            "load_ticks": dict(self._inc_load_ticks),
            "load_confirmed_ticks": dict(self._inc_event_ticks),
            "load_confirmation_steps": self.config.load_confirm_steps,
        }

    def _incremental_event_result(self) -> dict | None:
        first_designated = self._inc_first_designated
        event_ticks = self._inc_event_ticks
        if first_designated is None:
            return None
        confirmed = [tick for tick in event_ticks.values() if tick is not None]
        first_tick = min(confirmed) if confirmed else None
        if first_tick is None:
            return None
        if (first_tick - first_designated["tick"]) * self._inc_dt > self.config.first_load_delay_s:
            return {**self._incremental_common(), "outcome": "MISS",
                    "reason": "FIRST_TOUCH_UNLOADED"}
        event_group = min((group for group, tick in event_ticks.items() if tick is not None),
                          key=lambda group: event_ticks[group])
        event_tick = event_ticks[event_group]
        row = self._inc_event_rows[event_group]
        previous = self._inc_event_pre_samples[event_group]
        if row is None or previous is None or int(previous["tick"]) != event_tick - 1:
            return {**self._incremental_common(), "outcome": "INVALID",
                    "reason": "MISSING_TC_MINUS_ONE_STATE"}
        metrics = self._metrics(np.asarray(previous["pre_state"], dtype=float),
                                np.asarray(row["position_world_m"], dtype=float), row)
        failures = self._kinematic_failures(metrics)
        load_ticks = self._inc_load_ticks
        dual_load_delta_ms = None
        if all(tick is not None for tick in load_ticks.values()):
            dual_load_delta_ms = ((max(load_ticks.values()) - min(load_ticks.values()))
                                  * self._inc_dt * 1000.)
        result = {**self._incremental_common(), "qualified_tick": event_tick,
                  "tc_minus_one_tick": event_tick - 1,
                  "load_event_group": event_group,
                  "load_delta_ms": (event_tick - first_tick) * self._inc_dt * 1000.,
                  "dual_group_load_delta_ms": dual_load_delta_ms,
                  "dual_group_within_window": (dual_load_delta_ms is not None
                                                and dual_load_delta_ms <= self.config.window_s * 1000.),
                  "metrics": metrics, "kinematic_failures": failures}
        if failures:
            result.update(outcome="MISS", reason="KINEMATIC_GATE")
        else:
            result.update(outcome="SUCCESS", reason="QUALIFIED")
        return result

    def update_incremental(self, samples: Sequence[dict]) -> dict | None:
        """Consume only newly appended physics samples.

        The method performs constant work per sample and returns a terminal
        scorer result as soon as one is knowable.  The caller can independently
        verify that result with :meth:`evaluate` over the saved complete trace.
        """
        if not hasattr(self, "_inc_result"):
            self.reset_incremental()
        if self._inc_result is not None:
            return self._inc_result
        pending_terminal = None
        for sample in samples:
            if not self._inc_seen_sample:
                rows = sample.get("records", [])
                if rows and rows[0].get("physics_dt_s"):
                    self._inc_dt = float(rows[0]["physics_dt_s"])
                self._inc_seen_sample = True
            if int(sample.get("tick", 0)) * self._inc_dt > self.config.t_end_s:
                continue
            if not self._finite_trace([sample]):
                self._inc_result = {"outcome": "INVALID", "reason": "INVALID_TRACE",
                                    "config_sha256": self.config.sha256}
                return self._inc_result
            tick = int(sample["tick"])
            if sample.get("crash", False):
                self._inc_result = {"outcome": "CRASH", "reason": "EXPLICIT_CRASH_FLAG",
                                    "config_sha256": self.config.sha256}
                return self._inc_result
            for row in sample.get("records", []):
                if row.get("group") == "body" and -float(row.get("distance_m", 0.)) > self.config.crash_penetration_m:
                    self._inc_result = {"outcome": "CRASH", "reason": "BODY_PENETRATION",
                                        "config_sha256": self.config.sha256}
                    return self._inc_result
            touching = [row for row in sample.get("records", []) if float(row["distance_m"]) <= 0.]
            if touching and self._inc_first_touch is None:
                self._inc_first_touch = {"tick": tick,
                                         "groups": sorted({row["group"] for row in touching})}
            designated = [row for row in touching if row.get("group") in PATCH_GROUPS
                          and row.get("other_geom") == "m2_platform"]
            if designated and self._inc_first_designated is None:
                self._inc_first_designated = {"tick": tick,
                                              "groups": sorted({row["group"] for row in designated})}
            designated_by_group = {group: [row for row in designated if row["group"] == group]
                                   for group in PATCH_GROUPS}
            for group, group_rows in designated_by_group.items():
                loaded_rows = [row for row in group_rows
                               if self._normal_impulse(row) >= self.config.normal_impulse_min_N_s]
                if not loaded_rows:
                    self._inc_load_streaks[group] = 0
                    self._inc_last_loaded_tick[group] = None
                    continue
                last_tick = self._inc_last_loaded_tick[group]
                if last_tick is not None and tick == last_tick + 1:
                    self._inc_load_streaks[group] += 1
                else:
                    self._inc_load_streaks[group] = 1
                self._inc_last_loaded_tick[group] = tick
                if self._inc_load_ticks[group] is None:
                    self._inc_load_ticks[group] = tick - self._inc_load_streaks[group] + 1
                    self._inc_load_rows[group] = loaded_rows[0]
                if (self._inc_event_ticks[group] is None
                        and self._inc_load_streaks[group] >= self.config.load_confirm_steps):
                    self._inc_event_ticks[group] = tick
                    self._inc_event_rows[group] = loaded_rows[0]
                    self._inc_event_pre_samples[group] = self._inc_previous_sample
            candidate = self._incremental_event_result()
            if candidate is not None:
                pending_terminal = candidate
            if (self._inc_first_designated is not None
                    and not any(tick is not None for tick in self._inc_event_ticks.values())
                    and (tick - self._inc_first_designated["tick"]) * self._inc_dt > self.config.first_load_delay_s):
                pending_terminal = {**self._incremental_common(), "outcome": "MISS",
                                    "reason": "FIRST_TOUCH_UNLOADED"}
            self._inc_previous_sample = sample
        if pending_terminal is not None:
            self._inc_result = pending_terminal
            return pending_terminal
        return None

    def finalize_incremental(self) -> dict:
        """Finish a stream at the episode horizon without rescanning it."""
        if not hasattr(self, "_inc_result"):
            self.reset_incremental()
        if self._inc_result is not None:
            return self._inc_result
        if not self._inc_seen_sample:
            self._inc_result = {"outcome": "INVALID", "reason": "INVALID_TRACE",
                                "config_sha256": self.config.sha256}
            return self._inc_result
        candidate = self._incremental_event_result()
        if candidate is not None:
            self._inc_result = candidate
        elif self._inc_first_designated is None:
            self._inc_result = {**self._incremental_common(), "outcome": "MISS",
                                "reason": "NO_DESIGNATED_TOUCH"}
        else:
            self._inc_result = {**self._incremental_common(), "outcome": "MISS",
                                "reason": "FIRST_TOUCH_UNLOADED"}
        return self._inc_result

    @staticmethod
    def _finite_trace(trace: Sequence[dict]) -> bool:
        for sample in trace:
            state = np.asarray(sample.get("pre_state", []), dtype=float)
            if state.shape != (13,) or not np.isfinite(state).all():
                return False
            for row in sample.get("records", []):
                for key in ("position_world_m", "normal_other_to_drone_world",
                            "relative_velocity_world_m_s", "impulse_on_drone_world_Ns"):
                    value = np.asarray(row.get(key, []), dtype=float)
                    if value.shape != (3,) or not np.isfinite(value).all():
                        return False
        return True

    @staticmethod
    def _normal_impulse(row: dict) -> float:
        normal = np.asarray(row["normal_other_to_drone_world"], dtype=float)
        impulse = np.asarray(row["impulse_on_drone_world_Ns"], dtype=float)
        return float(normal @ impulse)

    def _metrics(self, state: np.ndarray, point: np.ndarray, row: dict) -> dict:
        body_rotation = rotation_matrix(state[3:7])
        normal = np.asarray(row["normal_other_to_drone_world"], dtype=float)
        velocity = np.asarray(state[7:10], dtype=float)
        angular_world = body_rotation @ state[10:13]
        r_world = point - state[:3]
        contact_velocity = velocity + np.cross(angular_world, r_world)
        normal_velocity = float(normal @ contact_velocity)
        tangent_velocity = contact_velocity - normal_velocity * normal
        local = self.platform.rotation.T @ (point - self.platform.surface_center_m)
        return {
            "normal_approach_speed_m_s": -normal_velocity,
            "tangential_speed_m_s": float(np.linalg.norm(tangent_velocity)),
            "alignment_deg": _angle_deg(body_rotation[:, 2], self.platform.normal_world),
            "surface_normal_error_deg": _angle_deg(normal, self.platform.normal_world),
            "body_rate_rad_s": float(np.linalg.norm(state[10:13])),
            "platform_position_m": local.tolist(),
            "penetration_m": max(-float(row["distance_m"]), 0.),
        }

    def _kinematic_failures(self, metrics: dict) -> list[str]:
        cfg = self.config
        half_size = self.platform.half_size_m - self.platform.edge_margin_m
        local = np.asarray(metrics["platform_position_m"])
        failures = []
        if not cfg.normal_speed_min_m_s <= metrics["normal_approach_speed_m_s"] <= cfg.normal_speed_max_m_s:
            failures.append("normal_speed")
        if metrics["tangential_speed_m_s"] > cfg.tangent_speed_max_m_s:
            failures.append("tangential_speed")
        if metrics["alignment_deg"] > cfg.alignment_max_deg:
            failures.append("alignment")
        if metrics["surface_normal_error_deg"] > cfg.alignment_max_deg:
            failures.append("surface_normal")
        if np.any(np.abs(local[:2]) > half_size):
            failures.append("patch_position")
        if abs(local[2]) > cfg.plane_error_max_m:
            failures.append("plane_error")
        if metrics["penetration_m"] > cfg.penetration_max_m:
            failures.append("penetration")
        if metrics["body_rate_rad_s"] > cfg.body_rate_max_rad_s:
            failures.append("angular_rate")
        return failures

    def _crash_reason(self, trace: Sequence[dict]) -> str | None:
        for sample in trace:
            if sample.get("crash", False):
                return "EXPLICIT_CRASH_FLAG"
            for row in sample.get("records", []):
                if row.get("group") == "body" and -float(row.get("distance_m", 0.)) > self.config.crash_penetration_m:
                    return "BODY_PENETRATION"
        return None

    def evaluate(self, trace: Sequence[dict]) -> dict:
        """Return ``SUCCESS``, ``MISS``, ``CRASH`` or ``INVALID`` for a trace."""
        self.reset()
        trace = list(trace)
        if not trace or not self._finite_trace(trace):
            return {"outcome": "INVALID", "reason": "INVALID_TRACE",
                    "config_sha256": self.config.sha256}
        dt = self._dt(trace)
        trace = [sample for sample in trace if int(sample["tick"]) * dt <= self.config.t_end_s]
        if not trace:
            return {"outcome": "MISS", "reason": "TIMEOUT",
                    "config_sha256": self.config.sha256}
        crash_reason = self._crash_reason(trace)
        if crash_reason is not None:
            return {"outcome": "CRASH", "reason": crash_reason,
                    "config_sha256": self.config.sha256}

        samples = {int(sample["tick"]): sample for sample in trace}
        first_touch = None
        first_designated = None
        load_ticks: dict[str, int | None] = {group: None for group in PATCH_GROUPS}
        load_rows: dict[str, dict | None] = {group: None for group in PATCH_GROUPS}
        load_streaks: dict[str, int] = {group: 0 for group in PATCH_GROUPS}
        last_loaded_tick: dict[str, int | None] = {group: None for group in PATCH_GROUPS}
        event_ticks: dict[str, int | None] = {group: None for group in PATCH_GROUPS}
        event_rows: dict[str, dict | None] = {group: None for group in PATCH_GROUPS}
        for sample in trace:
            tick = int(sample["tick"])
            touching = [row for row in sample.get("records", []) if float(row["distance_m"]) <= 0.]
            if touching and first_touch is None:
                first_touch = {"tick": tick, "groups": sorted({row["group"] for row in touching})}
            designated = [row for row in touching if row.get("group") in PATCH_GROUPS
                          and row.get("other_geom") == "m2_platform"]
            if designated and first_designated is None:
                first_designated = {"tick": tick, "groups": sorted({row["group"] for row in designated})}
            designated_by_group = {group: [row for row in designated if row["group"] == group]
                                   for group in PATCH_GROUPS}
            for group, rows in designated_by_group.items():
                loaded_rows = [row for row in rows
                               if self._normal_impulse(row) >= self.config.normal_impulse_min_N_s]
                if not loaded_rows:
                    load_streaks[group] = 0
                    last_loaded_tick[group] = None
                    continue
                if last_loaded_tick[group] is not None and tick == last_loaded_tick[group] + 1:
                    load_streaks[group] += 1
                else:
                    load_streaks[group] = 1
                last_loaded_tick[group] = tick
                if load_ticks[group] is None:
                    load_ticks[group] = tick - load_streaks[group] + 1
                    load_rows[group] = loaded_rows[0]
                if (event_ticks[group] is None
                        and load_streaks[group] >= self.config.load_confirm_steps):
                    event_ticks[group] = tick
                    event_rows[group] = loaded_rows[0]

        common = {"config_sha256": self.config.sha256,
                  "first_touch": first_touch, "first_designated": first_designated,
                  "load_ticks": load_ticks,
                  "load_confirmed_ticks": event_ticks,
                  "load_confirmation_steps": self.config.load_confirm_steps}
        if first_designated is None:
            return {**common, "outcome": "MISS", "reason": "NO_DESIGNATED_TOUCH"}
        first_tick = min(tick for tick in event_ticks.values() if tick is not None) if any(
            tick is not None for tick in event_ticks.values()) else None
        if first_tick is None or (first_tick - first_designated["tick"]) * self._dt(trace) > self.config.first_load_delay_s:
            return {**common, "outcome": "MISS", "reason": "FIRST_TOUCH_UNLOADED"}
        event_group = min((group for group, tick in event_ticks.items() if tick is not None),
                          key=lambda group: event_ticks[group])
        event_tick = event_ticks[event_group]
        tc_minus_one = samples.get(event_tick - 1)
        row = event_rows[event_group]
        if tc_minus_one is None or row is None:
            return {**common, "outcome": "INVALID", "reason": "MISSING_TC_MINUS_ONE_STATE"}
        metrics = self._metrics(np.asarray(tc_minus_one["pre_state"], dtype=float),
                                np.asarray(row["position_world_m"], dtype=float), row)
        failures = self._kinematic_failures(metrics)
        dual_load_delta_ms = None
        if all(tick is not None for tick in load_ticks.values()):
            dual_load_delta_ms = ((max(load_ticks.values()) - min(load_ticks.values()))
                                  * self._dt(trace) * 1000.)
        result = {**common, "qualified_tick": event_tick,
                  "tc_minus_one_tick": event_tick - 1,
                  "load_event_group": event_group,
                  "load_delta_ms": (event_tick - first_tick) * self._dt(trace) * 1000.,
                  "dual_group_load_delta_ms": dual_load_delta_ms,
                  "dual_group_within_window": (dual_load_delta_ms is not None
                                                and dual_load_delta_ms <= self.config.window_s * 1000.),
                  "metrics": metrics, "kinematic_failures": failures}
        if failures:
            return {**result, "outcome": "MISS", "reason": "KINEMATIC_GATE"}
        return {**result, "outcome": "SUCCESS", "reason": "QUALIFIED"}

    @staticmethod
    def _dt(trace: Sequence[dict]) -> float:
        rows = trace[0].get("records", [])
        if rows and rows[0].get("physics_dt_s"):
            return float(rows[0]["physics_dt_s"])
        return .0001


__all__ = ["ContactScorerV2", "ContactScorerV2Config", "PATCH_GROUPS"]
