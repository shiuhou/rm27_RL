"""Fixed native-event reward for one full-task PPO development pilot.

The coefficients are preregistered research scales, never qualification gates.
The optional analytic approach potential supplies current-state progress, never
a success probability, reference action or phase schedule. Contact and recovery
success still come from native scoring. The default baseline is unchanged.
"""
from __future__ import annotations

import copy
import hashlib
import json
import math

import numpy as np

from .entry_feasibility import state_metrics
from .full_task_approach import PROFILE as APPROACH_PROFILE, PARAMETERS as APPROACH_PARAMETERS, approach_metrics


VERSION = "rm27.native_full_task_reward/1"
RECOVERY_PROFILES = ("baseline", "reflex_continuous_v1")
CONTINUOUS_VERSION = "rm27.native_full_task_reward/reflex-continuous-v1"
# REFLEX III-E state weights; the bounded D/(1+D) shape is an RM27 adaptation.
# Units make D dimensionless: rad^-1, s/rad, and dimensionless velocity costs.
CONTINUOUS_PARAMETERS = dict(tilt_per_rad=3., rate_per_rad_s=.1,
    vertical_weight=1.5, horizontal_weight=1., velocity_scale_m_s=.5)
WEIGHTS = {
    "living": -.001,
    "effort": -.001,
    "qualified_once": 4.,
    "rejected_once": -4.,
    "body_load_once": -4.,
    "body_load_occupancy": -.1,
    "stable_free": .01,
    "stabilization_excess": -.01,
    "full_task_terminal": 12.,
    "failed_terminal": -4.,
    # Before any policy evaluation: -4 alone makes immediate abort beat a
    # 600-step failed timeout because living/effort are negative. The extra
    # penalty exceeds the <=6 stabilization and <=1.2 living/effort scale.
    "hard_failure_terminal": -8.,
}


def _boolean(value, shape, name):
    result = np.asarray(value)
    if result.dtype != np.bool_ or result.shape != shape:
        raise ValueError("Expected complete boolean evidence: " + name)
    return result


def reward_version(recovery_profile, approach_profile="disabled"):
    if recovery_profile not in RECOVERY_PROFILES:
        raise ValueError("Unknown frozen recovery reward profile")
    if approach_profile not in {"disabled", APPROACH_PROFILE, "balanced_potential_v2"}:
        raise ValueError("Unknown frozen approach reward profile")
    if approach_profile != "disabled":
        if recovery_profile != "baseline":
            raise ValueError("Do not combine unregistered learning changes")
        return ("rm27.native_full_task_reward/balanced-approach-potential-v2"
                if approach_profile == "balanced_potential_v2" else
                "rm27.native_full_task_reward/joint-approach-potential-v1")
    return VERSION if recovery_profile == "baseline" else CONTINUOUS_VERSION


def reward_metrics(states, spec, recovery_profile="baseline", approach_profile="disabled", *,
                   approach_parameters=None):
    """Current physical samples only; none of these extra fields enter Actor input."""
    reward_version(recovery_profile, approach_profile)
    result = state_metrics(states, spec)
    if recovery_profile != "baseline":
        x = np.asarray(states, dtype=float)
        result.update(world_vertical_velocity_m_s=x[:, 9].copy(),
                      world_horizontal_speed_m_s=np.linalg.norm(x[:, 7:9], axis=1))
    if approach_profile != "disabled":
        if approach_profile == "balanced_potential_v2":
            from .full_task_approach_v2 import approach_metrics as balanced_metrics
            result.update(balanced_metrics(states, spec, approach_parameters))
        else:
            result.update(approach_metrics(states, spec))
    return result


def continuous_recovery_error(tilt_deg, body_rate_norm_rad_s, vz_m_s, vxy_m_s):
    """Dimensionless error in [0,1), tilt relative to world up, not the board.

    REFLEX contributes the state-error weights and velocity scale, not its
    reset distribution, hover-thrust reward, switching controller or success gate.
    """
    p = CONTINUOUS_PARAMETERS
    vz = np.asarray(vz_m_s) / p["velocity_scale_m_s"]
    vxy = np.asarray(vxy_m_s) / p["velocity_scale_m_s"]
    # hypot avoids overflow for finite large inputs; 1-phi is even in velocity.
    vertical = 1. - np.square(1. / np.hypot(1., vz))
    horizontal = 1. - np.square(1. / np.hypot(1., vxy))
    d = (p["tilt_per_rad"] * np.radians(tilt_deg)
         + p["rate_per_rad_s"] * np.asarray(body_rate_norm_rad_s)
         + p["vertical_weight"] * vertical + p["horizontal_weight"] * horizontal)
    return d / (1. + d)


class FullTaskReward:
    """A persistent event ledger belonging to one real RL episode.

    ``step`` consumes ONE newly completed control transition, including a
    zero-physics terminal allocation rejection. Collection blocks do not close
    or recreate this object. External truncation closes without a task bonus.
    """
    def __init__(self, recovery_limits, *, episode_id, physics_dt_s=.0001, control_dt_s=.005,
                 recovery_profile="baseline", approach_profile="disabled", shaping_gamma=.995):
        if (not isinstance(episode_id, str) or not episode_id
                or not math.isfinite(physics_dt_s) or physics_dt_s <= 0
                or not math.isfinite(control_dt_s) or control_dt_s <= 0
                or not np.isclose(control_dt_s / physics_dt_s, round(control_dt_s / physics_dt_s),
                                  atol=1e-12, rtol=0)):
            raise ValueError("Valid episode identity and complete control interval required")
        self.period = round(control_dt_s / physics_dt_s)
        self.version = reward_version(recovery_profile, approach_profile)
        self.recovery_profile = recovery_profile
        self.approach_profile = approach_profile
        self.weights = dict(WEIGHTS)
        if approach_profile != "disabled":
            parameters = APPROACH_PARAMETERS
            if approach_profile == "balanced_potential_v2":
                from .full_task_approach_v2 import get_parameters
                parameters = self.approach_parameters = copy.deepcopy(get_parameters())
                self.approach_parameters_sha256 = hashlib.sha256(json.dumps(
                    parameters, sort_keys=True, separators=(",", ":"), allow_nan=False).encode()).hexdigest()
            if shaping_gamma != parameters["gamma"]:
                raise ValueError("Approach discount must match the frozen learner gamma")
            self.weights["approach_potential"] = parameters["amplitude"]
        self.shaping_gamma = shaping_gamma
        self.dt, self.control_dt = float(physics_dt_s), float(control_dt_s)
        self.episode_id = episode_id
        self.limits = {k: float(recovery_limits[k]) for k in
            ("tilt_max_deg", "body_rate_norm_max_rad_s", "speed_norm_max_m_s")}
        if any(not math.isfinite(v) or v <= 0 for v in self.limits.values()):
            raise ValueError("Invalid frozen recovery limits")
        self.last_request = -1
        self.last_tick = None
        self.native_decision = None
        self.first_signed_tick = None
        self.qualified_tick = None
        self.body_loaded_seen = False
        self.closed = False
        self.totals = {k: 0. for k in self.weights}

    def step(self, *, request_index, start_tick, end_tick, raw_action, metrics,
             signed_contact, loaded_contact, body_loaded_contact, native_result,
             terminated=False, truncated=False, complete_horizon=False,
             recovery_pass=False, hard_failure=None):
        """Return ``{reward, components, ...}`` from current transition evidence.

        Metrics contain both endpoints (N+1 rows). Contact flags cover the N
        intervals. ``native_result`` is the current scorer result (None while
        pending); it must not be obtained by calling finish during collection.
        At a true episode end the caller may finish the native scorer normally.
        """
        if self.closed:
            raise ValueError("Reward ledger already closed")
        if (type(request_index) is not int or request_index != self.last_request+1
                or type(start_tick) is not int or type(end_tick) is not int
                or start_tick < 0 or not 0 <= end_tick-start_tick <= self.period
                or (self.last_tick is not None and start_tick != self.last_tick)):
            raise ValueError("Duplicate, missing or out-of-order reward transition")
        for value in (terminated, truncated, complete_horizon, recovery_pass):
            if type(value) is not bool:
                raise ValueError("Explicit boolean episode evidence required")
        if terminated and truncated:
            raise ValueError("A transition cannot be both terminal and truncated")
        if hard_failure is not None and (not isinstance(hard_failure, str) or not hard_failure):
            raise ValueError("Explicit hard-failure reason required")
        n = end_tick-start_tick
        if not n and not terminated:
            raise ValueError("Zero-physics transitions are terminal allocation failures only")
        if not n and hard_failure is None:
            raise ValueError("Zero-physics terminal transition needs a failure reason")
        action = np.asarray(raw_action, dtype=float)
        if action.shape != (4,) or not np.isfinite(action).all():
            raise ValueError("Finite raw Gaussian [p,q,r,T] action required")
        values = {}
        for key in ("tilt_deg", "body_rate_norm_rad_s", "speed_norm_m_s"):
            values[key] = np.asarray(metrics[key], dtype=float)
            if (values[key].shape != (n+1,) or not np.isfinite(values[key]).all()
                    or np.any(values[key] < 0)):
                raise ValueError("Incomplete physical recovery metric: " + key)
        inside = _boolean(metrics["inside_airspace"], (n+1,), "inside_airspace")
        if self.recovery_profile != "baseline":
            for key in ("world_vertical_velocity_m_s", "world_horizontal_speed_m_s"):
                if key not in metrics:
                    raise ValueError("Missing current world velocity evidence: " + key)
                values[key] = np.asarray(metrics[key], dtype=float)
                if values[key].shape != (n+1,) or not np.isfinite(values[key]).all():
                    raise ValueError("Incomplete world velocity evidence: " + key)
            vz, vxy = values["world_vertical_velocity_m_s"], values["world_horizontal_speed_m_s"]
            if (np.any(vxy < 0) or np.any(values["tilt_deg"] > 180)
                    or not np.allclose(np.hypot(vz, vxy), values["speed_norm_m_s"], atol=1e-9, rtol=1e-9)):
                raise ValueError("Inconsistent physical recovery coordinate/velocity evidence")
        signed = _boolean(signed_contact, (n,), "signed_contact")
        loaded = _boolean(loaded_contact, (n,), "loaded_contact")
        body = _boolean(body_loaded_contact, (n,), "body_loaded_contact")
        if np.any(body & ~loaded):
            raise ValueError("Body loading requires an actual loaded contact")

        native_decision, first_signed_tick = self.native_decision, self.first_signed_tick
        qualified_tick, body_loaded_seen = self.qualified_tick, self.body_loaded_seen
        parts = {k: 0. for k in self.weights}
        # PBRS uses the learner's decision discount, NOT dt-scaled gamma.
        # First signed contact is an absorbing gate, even if rejected/unloaded.
        # A collector cut/truncation retains Phi(next); only true terminal uses 0.
        if self.approach_profile != "disabled":
            phi = np.asarray(metrics.get("approach_potential"), dtype=float)
            if (phi.shape != (n+1,) or not np.isfinite(phi).all()
                    or np.any((phi < 0) | (phi > 1))):
                raise ValueError("Complete bounded current approach potential required")
            before = float(phi[0]) if self.first_signed_tick is None else 0.
            after = float(phi[-1]) if self.first_signed_tick is None and not signed.any() and not terminated else 0.
            parts["approach_potential"] = self.weights["approach_potential"]*(self.shaping_gamma*after-before)
        duration = n/self.period
        parts["living"] = WEIGHTS["living"]*duration
        parts["effort"] = WEIGHTS["effort"]*float(np.mean(np.tanh(action)**2))*duration
        if first_signed_tick is None and signed.any():
            first_signed_tick = start_tick+1+int(np.flatnonzero(signed)[0])

        # First-contact event identity is latched. NO_SIGNED_TOUCH is absence
        # of a first touch and does not earn a second rejection-event penalty.
        if native_result is not None:
            if (not isinstance(native_result, dict)
                    or type(native_result.get("qualified")) is not bool
                    or not isinstance(native_result.get("reason"), str)):
                raise ValueError("Invalid current native scorer result")
            first = native_result.get("first_touch")
            if first is not None:
                tick = first.get("tick")
                if type(tick) is not int or tick != first_signed_tick or tick > end_tick:
                    raise ValueError("Native first-touch event is outside available reward history")
                decision = (native_result["reason"], native_result["qualified"], tick)
                if native_decision is None:
                    native_decision = decision
                    if native_result["qualified"]:
                        loaded_manifold = native_result.get("first_loaded")
                        qtick = loaded_manifold.get("tick") if loaded_manifold is not None else tick
                        if type(qtick) is not int or not tick <= qtick <= end_tick:
                            raise ValueError("Qualified load cannot come from future state")
                        qualified_tick = qtick
                        parts["qualified_once"] = WEIGHTS["qualified_once"]
                    else:
                        parts["rejected_once"] = WEIGHTS["rejected_once"]
                elif decision != native_decision:
                    raise ValueError("Native first-contact decision changed within an episode")
            elif native_result["qualified"]:
                raise ValueError("Qualification needs a genuine native first touch")
        if body.any() and not body_loaded_seen:
            parts["body_load_once"] = WEIGHTS["body_load_once"]
        body_loaded_seen = body_loaded_seen or bool(body.any())
        parts["body_load_occupancy"] = WEIGHTS["body_load_occupancy"]*float(body.sum())/self.period

        if qualified_tick is not None and not body_loaded_seen and n:
            tilt = values["tilt_deg"]/self.limits["tilt_max_deg"]
            rates = values["body_rate_norm_rad_s"]/self.limits["body_rate_norm_max_rad_s"]
            speed = values["speed_norm_m_s"]/self.limits["speed_norm_max_m_s"]
            stable = (tilt <= 1) & (rates <= 1) & (speed <= 1) & inside
            after_qualification = np.arange(start_tick+1, end_tick+1) >= qualified_tick
            free = stable[:-1] & stable[1:] & ~signed & ~loaded & after_qualification
            parts["stable_free"] = WEIGHTS["stable_free"]*float(free.sum())/self.period
            excess = np.mean(np.minimum(np.maximum(np.stack((tilt[1:], rates[1:], speed[1:]))-1, 0.), 1.), axis=0)
            if self.recovery_profile != "baseline":
                excess = continuous_recovery_error(values["tilt_deg"][1:],
                    values["body_rate_norm_rad_s"][1:],
                    values["world_vertical_velocity_m_s"][1:],
                    values["world_horizontal_speed_m_s"][1:])
            parts["stabilization_excess"] = WEIGHTS["stabilization_excess"]*float(excess[after_qualification].sum())/self.period

        full = bool(terminated and complete_horizon and recovery_pass and hard_failure is None
                    and qualified_tick is not None and not body_loaded_seen)
        if terminated:
            parts["full_task_terminal" if full else "failed_terminal"] = WEIGHTS["full_task_terminal" if full else "failed_terminal"]
            if hard_failure is not None:
                parts["hard_failure_terminal"] = WEIGHTS["hard_failure_terminal"]
        self.native_decision, self.first_signed_tick = native_decision, first_signed_tick
        self.qualified_tick, self.body_loaded_seen = qualified_tick, body_loaded_seen
        self.last_request, self.last_tick = request_index, end_tick
        self.closed = terminated or truncated
        for key, value in parts.items():
            self.totals[key] += value
        return dict(version=self.version, reward=float(sum(parts.values())), components=parts,
                    full_task_terminal=full, native_qualified=self.qualified_tick is not None,
                    body_loaded_ever=self.body_loaded_seen, ledger_closed=self.closed)

    def state_dict(self):
        result = copy.deepcopy(dict(version=self.version, episode_id=self.episode_id, limits=self.limits,
            period=self.period, dt=self.dt, control_dt=self.control_dt, last_request=self.last_request,
            last_tick=self.last_tick, native_decision=None if self.native_decision is None else list(self.native_decision),
            first_signed_tick=self.first_signed_tick, qualified_tick=self.qualified_tick,
            body_loaded_seen=self.body_loaded_seen, closed=self.closed, totals=self.totals))
        if self.approach_profile != "disabled":
            result.update(approach_profile=self.approach_profile, shaping_gamma=self.shaping_gamma)
        if self.approach_profile == "balanced_potential_v2":
            result["approach_parameters_sha256"] = self.approach_parameters_sha256
        return result

    def load_state_dict(self, state):
        candidate = copy.deepcopy(state)
        identity = ("version", "episode_id", "limits", "period", "dt", "control_dt")
        if self.approach_profile != "disabled":
            identity += ("approach_profile", "shaping_gamma")
        if self.approach_profile == "balanced_potential_v2":
            identity += ("approach_parameters_sha256",)
        current = self.state_dict()
        if set(candidate) != set(current) or any(candidate[k] != current[k] for k in identity):
            raise ValueError("Cross-episode or incompatible reward state")
        if type(candidate["last_request"]) is not int or candidate["last_request"] < -1:
            raise ValueError("Invalid reward cursor")
        if set(candidate["totals"]) != set(self.weights) or not all(math.isfinite(v) for v in candidate["totals"].values()):
            raise ValueError("Invalid reward totals")
        if candidate["last_request"] == -1 and candidate["last_tick"] is not None:
            raise ValueError("Invalid initial reward clock")
        if candidate["last_request"] >= 0 and (type(candidate["last_tick"]) is not int or candidate["last_tick"] < 0):
            raise ValueError("Invalid reward clock")
        for key in ("first_signed_tick", "qualified_tick"):
            value = candidate[key]
            if value is not None and (type(value) is not int or candidate["last_tick"] is None or not 0 <= value <= candidate["last_tick"]):
                raise ValueError("Reward contact cursor is in the future")
        if any(type(candidate[k]) is not bool for k in ("body_loaded_seen", "closed")):
            raise ValueError("Invalid reward event flags")
        if candidate["native_decision"] is not None:
            candidate["native_decision"] = tuple(candidate["native_decision"])
        for key in ("last_request", "last_tick", "native_decision", "first_signed_tick", "qualified_tick", "body_loaded_seen", "closed", "totals"):
            setattr(self, key, candidate[key])


def consume_transition(episode, transition_index, reward):
    """Reward the latest NativeFullTaskEpisode transition without future leakage.

    Call after ``collect(1)``. A scorer result from the end of a 64-control block
    must not be used to retrospectively label an earlier control's reward.
    """
    if episode.missing_contact_evidence_ticks:
        raise ValueError("Cannot reward missing native interval evidence")
    if transition_index != len(episode.transitions)-1:
        raise ValueError("Reward only the current transition; later scorer state is unavailable")
    transition = episode.transitions[transition_index]
    if transition["end_tick"] != episode.plant.tick:
        raise ValueError("Scorer state is later than the requested transition")
    start = transition["start_tick"]-episode.start_tick
    end = transition["end_tick"]-episode.start_tick
    packet = episode.requests[transition["request_index"]]
    metrics = reward_metrics(np.asarray(episode.states[start:end+1]), episode.plant.spec,
                             reward.recovery_profile, reward.approach_profile,
                             approach_parameters=getattr(reward, "approach_parameters", None))
    body = np.zeros(end-start, dtype=bool)
    for event in episode.contacts:
        tick = event["tick"]
        if transition["start_tick"] < tick <= transition["end_tick"]:
            body[tick-transition["start_tick"]-1] |= any(
                row["group"] == "body" and row["normal_force_N"] > 0 for row in event["records"])
    terminal = bool(transition["terminated"])
    if terminal:
        # Native finalization is allowed only after the episode really ends.
        outcome = episode.assess()
        complete, recovered = bool(outcome.get("complete_horizon", False)), outcome.get("recovery", {})
        recovery_pass = isinstance(recovered, dict) and recovered.get("recovery") == "PASS"
    else:
        complete = recovery_pass = False
    return reward.step(request_index=transition["request_index"], start_tick=transition["start_tick"],
        end_tick=transition["end_tick"], raw_action=packet["raw_action"], metrics=metrics,
        signed_contact=np.asarray(episode.signed[start+1:end+1], dtype=bool),
        loaded_contact=np.asarray(episode.loaded[start+1:end+1], dtype=bool), body_loaded_contact=body,
        native_result=episode.scorer.result, terminated=terminal, truncated=bool(transition["truncated"]),
        complete_horizon=complete, recovery_pass=bool(recovery_pass), hard_failure=episode.hard_failure)


def score_saved_records(arrays, contacts, outcome, *, spec, recovery_limits, episode_id,
                        raw_actions=None, gamma=.995, recovery_profile="baseline",
                        transitions=None, include_records=False, approach_profile="disabled"):
    """Offline calibration on existing physical trajectories, never a rollout.

    Witness commands are used only to measure control effort. At exact action
    bounds inverse-tanh uses 1e-12 clipping for that diagnostic; no targets or
    imitation dataset are produced. Actual Actor archives can supply raw actions.
    Native qualification is recomputed in time order, not backfilled over a
    successful suffix or supplied to earlier control intervals from the future.
    """
    from .contact_task import ContactScorer
    states, times = np.asarray(arrays["states"]), np.asarray(arrays["time_s"])
    if (len(states) != len(times) or len(states) < 1 or not np.isfinite(times).all()
            or not np.allclose(np.diff(times), spec.dt, atol=1e-10, rtol=0)):
        raise ValueError("Complete contiguous physical archive required")
    period = round(.005/spec.dt)
    start_tick = round(float(times[0])/spec.dt)
    if start_tick % period:
        raise ValueError("Archive must begin on a control boundary")
    n = len(states)-1
    count = math.ceil(n/period)
    if transitions is None:
        if not n:
            raise ValueError("Zero-physics archive requires explicit transition evidence")
        transitions = [dict(request_index=i, start_tick=start_tick+i*period,
            end_tick=start_tick+min((i+1)*period, n), terminated=i == count-1, truncated=False)
            for i in range(count)]
    else:
        if not transitions:
            raise ValueError("Missing archived decision transitions")
        count = len(transitions)
        last = start_tick
        for i, t in enumerate(transitions):
            if (t["request_index"] != i or t["start_tick"] != last
                    or type(t["start_tick"]) is not int or type(t["end_tick"]) is not int
                    or not 0 <= t["end_tick"]-t["start_tick"] <= period
                    or t["end_tick"] > start_tick+n
                    or (i < count-1 and (t["terminated"] or t["truncated"]))):
                raise ValueError("Incomplete or out-of-order archived decision evidence")
            last = t["end_tick"]
        if last != start_tick+n:
            raise ValueError("Archived transitions do not cover physical history")
    if raw_actions is None:
        from .flight import load_profile
        commands = np.asarray(arrays["ctbr_Tpqr"])
        if commands.shape != (count, 4):
            raise ValueError("Missing archived CTBR control history")
        hover = load_profile().hover_thrust_N
        normal = np.c_[commands[:, 1:]/2, 2*(commands[:, :1]/hover-1)]
        raw_actions = np.arctanh(np.clip(normal, -1+1e-12, 1-1e-12))
    else:
        raw_actions = np.asarray(raw_actions)
        if raw_actions.shape != (count, 4):
            raise ValueError("Raw Actor action history shape mismatch")
    ledger = FullTaskReward(recovery_limits, episode_id=episode_id, physics_dt_s=spec.dt,
                           recovery_profile=recovery_profile, approach_profile=approach_profile,
                           shaping_gamma=gamma)
    all_metrics = reward_metrics(states, spec, recovery_profile, approach_profile,
                                approach_parameters=getattr(ledger, "approach_parameters", None))
    events = {}
    signed, loaded, body = np.zeros(n, bool), np.zeros(n, bool), np.zeros(n, bool)
    for event in contacts:
        tick = event["tick"]
        if tick in events or not start_tick < tick <= start_tick+n:
            raise ValueError("Duplicate or out-of-window archived contact event")
        events[tick] = event["records"]
        i = tick-start_tick-1
        signed[i] = any(r["distance_m"] <= 0 for r in event["records"])
        loaded[i] = any(r["normal_force_N"] > 0 for r in event["records"])
        body[i] = any(r["normal_force_N"] > 0 and r["group"] == "body" for r in event["records"])
    scorer = ContactScorer(spec)
    rewards, records = [], []
    for request in range(count):
        transition = transitions[request]
        a, b = transition["start_tick"]-start_tick, transition["end_tick"]-start_tick
        for i in range(a+1, b+1):
            scorer.observe(events.get(start_tick+i, []), states[i-1], start_tick+i)
        terminal = transition["terminated"]
        if terminal:
            scorer.finish()
        record = ledger.step(request_index=request, start_tick=start_tick+a, end_tick=start_tick+b,
            raw_action=raw_actions[request], metrics={k:v[a:b+1] for k,v in all_metrics.items()},
            signed_contact=signed[a:b], loaded_contact=loaded[a:b], body_loaded_contact=body[a:b],
            native_result=scorer.result, terminated=terminal, truncated=transition["truncated"],
            complete_horizon=bool(terminal and outcome.get("completed", outcome.get("complete_horizon", False))),
            recovery_pass=bool(terminal and outcome["recovery"]["recovery"] == "PASS"),
            hard_failure=outcome.get("hard_failure") if terminal else None)
        rewards.append(record["reward"])
        if include_records:
            records.append(dict(request_index=request, start_tick=start_tick+a, end_tick=start_tick+b,
                                **record))
    if transitions[-1]["terminated"] and ((scorer.result["qualified"], scorer.result["reason"])
            != (outcome["contact"]["qualified"], outcome["contact"]["reason"])):
        raise ValueError("Native scorer category disagrees with saved outcome")
    result = dict(version=ledger.version, episode_id=episode_id, controls=count,
        total_reward=float(sum(rewards)), discounted_return=float(np.sum(np.power(gamma, np.arange(count))*rewards)),
        components=copy.deepcopy(ledger.totals), native_qualified=ledger.qualified_tick is not None,
        body_loaded_ever=ledger.body_loaded_seen, full_task_terminal=bool(ledger.totals["full_task_terminal"] > 0),
        source_scope="SAVED_PHYSICAL_TRAJECTORY_ONLY_NOT_POLICY_OR_HANDOVER_LABELS",
        new_physics_steps=0, new_native_rollouts=0, new_policy_inferences=0)
    if include_records:
        result["records"] = records
    return result
