"""One recurrent Actor controls a continuous detailed-native episode.

No reward function, PPO update, witness commands or recovery controller. Plant
construction/restore is explicit and external. Saved-array fixtures can exercise
the stream API but are never evidence of response to the Actor's commands.
"""
from __future__ import annotations

import copy
import json
import math
from pathlib import Path

import numpy as np
import torch

from simpleflight_lab.ppo import log_prob
from .contact_task import ContactScorer, PATCH_GROUPS
from .entry_feasibility import state_metrics
from .flight_suite import rotation_matrix
from .normal_entry import recovery_metrics
from .recurrent_full_task import (
    CONTROL_DT_S, HIDDEN, HORIZON_STEPS, RecurrentCursor, actor_input, decode_action,
)


def native_observation45(state, goal):
    """Original native float32 feature semantics; simulator-development only."""
    state, goal = np.asarray(state), np.asarray(goal)
    if (state.shape != (13,) or goal.shape != (3,) or not np.isfinite(state).all()
            or not np.isfinite(goal).all()
            or not np.isclose(np.linalg.norm(state[3:7]), 1., atol=1e-8, rtol=0)):
        raise ValueError("Complete registered COM state with unit wxyz required")
    return np.r_[np.tile(goal-state[:3], 10), state[7:10],
                 rotation_matrix(state[3:7]).T.ravel(), state[10:13]].astype(np.float32)


class RecurrentCommandStream:
    """One observation consumption per accepted command, with temporary Vnext.

    source/epoch identify local simulation evidence, not G0 runtime admission.
    Mid-episode memory must come from the same episode's complete input prefix.
    """
    def __init__(self, learner, goal, *, hover_thrust_N, source_id, epoch,
                 predecessor_ctbr, predecessor_apply_time_s, episode_start_time_s,
                 sample_actions, cursor=None):
        self.learner, self.goal = learner, np.asarray(goal).copy()
        self.device = learner.device
        self.hover, self.source_id, self.epoch = hover_thrust_N, source_id, epoch
        self.start_time, self.previous_time = episode_start_time_s, predecessor_apply_time_s
        self.sample_actions = bool(sample_actions)
        self.pending = None
        if not math.isfinite(self.start_time) or not math.isfinite(self.previous_time):
            raise ValueError("Finite source clock required")
        if cursor is None:
            cursor = RecurrentCursor(torch.zeros(1, HIDDEN, device=self.device),
                torch.zeros(1, HIDDEN, device=self.device),
                torch.tensor(np.asarray(predecessor_ctbr)[None], dtype=torch.float32, device=self.device),
                torch.empty(0, 1, 49, device=self.device), source_id, epoch, 0, 0)
        cursor.validate()
        if any(t.device != self.device for t in (cursor.actor_hidden, cursor.critic_hidden,
                cursor.history, cursor.previous_accepted_ctbr)):
            raise ValueError("Cursor device differs from command-stream learner")
        if cursor.source_id != source_id or cursor.epoch != epoch:
            raise ValueError("Cross-source/epoch recurrent memory rejected")
        if not torch.equal(cursor.previous_accepted_ctbr,
                           torch.tensor(np.asarray(predecessor_ctbr)[None], dtype=torch.float32, device=self.device)):
            raise ValueError("Cursor predecessor disagrees with physical boundary")
        if cursor.control_index:
            # Reconstruct under current weights; stale or unrelated memory fails.
            rebuilt = copy.deepcopy(cursor)
            learner.refresh_cursor(rebuilt)
            if (not torch.equal(rebuilt.actor_hidden, cursor.actor_hidden)
                    or not torch.equal(rebuilt.critic_hidden, cursor.critic_hidden)):
                raise ValueError("Recurrent prefix does not reproduce current hidden states")
        self.cursor = copy.deepcopy(cursor)

    def observation(self, state, time_s):
        return actor_input(torch.from_numpy(native_observation45(state, self.goal))[None].to(self.device),
            self.cursor.previous_accepted_ctbr, hover_thrust_N=self.hover,
            observation_time_s=float(time_s), command_apply_time_s=float(self.previous_time),
            source_id=self.source_id, epoch=self.epoch, input_kind="SIMULATOR_DEVELOPMENT")

    @torch.no_grad()
    def request(self, state, time_s):
        if self.pending is not None:
            raise RuntimeError("Previous command has not been accepted or rejected")
        expected = self.start_time+self.cursor.control_index*CONTROL_DT_S
        if not np.isclose(time_s, expected, atol=1e-10, rtol=0):
            raise ValueError("Control boundary needs complete same-episode history and clock")
        x = self.observation(state, time_s)
        start = torch.tensor([[self.cursor.control_index == 0]], device=self.device)
        valid = torch.ones_like(start)
        mean, ah = self.learner.actor(x[None], self.cursor.actor_hidden, start, valid)
        value, ch = self.learner.critic(x[None], self.cursor.critic_hidden, start, valid)
        raw = mean[0] + self.learner.actor.log_std.exp()*torch.randn_like(mean[0]) if self.sample_actions else mean[0]
        lp = log_prob(raw, mean[0], self.learner.actor.log_std)
        command = decode_action(raw, self.hover)[0].cpu().numpy().astype(np.float64)
        packet = dict(observation=x[0].cpu().numpy().copy(), raw_action=raw[0].cpu().numpy().copy(),
            mean_action=mean[0, 0].cpu().numpy().copy(), raw_log_prob=float(lp[0]),
            value_raw=float(self.learner.normalizer.denormalize(value)[0, 0, 0]),
            command=command, apply_time_s=float(time_s),
            actor_hidden_before=self.cursor.actor_hidden[0].cpu().numpy().copy(),
            critic_hidden_before=self.cursor.critic_hidden[0].cpu().numpy().copy(),
            actor_hidden_after=ah[0].cpu().numpy().copy(), critic_hidden_after=ch[0].cpu().numpy().copy())
        self.pending = (packet, x.detach().clone(), ah.detach().clone(), ch.detach().clone())
        return copy.deepcopy(packet)

    def accept(self, command, apply_time_s):
        if self.pending is None:
            raise RuntimeError("No Actor command is pending")
        packet, x, ah, ch = self.pending
        if (not np.array_equal(command, packet["command"])
                or float(apply_time_s) != packet["apply_time_s"]):
            raise ValueError("Command correction or apply-time substitution rejected")
        self.cursor.actor_hidden, self.cursor.critic_hidden = ah, ch
        self.cursor.history = torch.cat((self.cursor.history, x[None]), 0)
        self.cursor.previous_accepted_ctbr = torch.tensor(command[None], dtype=torch.float32, device=self.device)
        self.cursor.control_index += 1
        self.previous_time = float(apply_time_s)
        self.pending = None

    @torch.no_grad()
    def next_value(self, state, time_s):
        """Look ahead without consuming this observation in persistent memory."""
        x = self.observation(state, time_s)
        value, _ = self.learner.critic(x[None], self.cursor.critic_hidden,
            torch.zeros((1, 1), dtype=torch.bool, device=self.device),
            torch.ones((1, 1), dtype=torch.bool, device=self.device))
        return float(self.learner.normalizer.denormalize(value)[0, 0, 0])


class NativeFullTaskEpisode:
    """Stream Actor commands through every physics tick; no automatic reset."""
    def __init__(self, plant, stream, capture_integration, *, remaining_horizon_s,
                 recovery, envelope, evidence_kind="NATIVE_ACTOR_ENGINEERING"):
        self.plant, self.stream, self.capture_integration = plant, stream, capture_integration
        self.recovery, self.envelope, self.evidence_kind = recovery, envelope, evidence_kind
        self.period = round(plant.profile.policy_dt_s/plant.dt)
        if (not np.isclose(self.period*plant.dt, CONTROL_DT_S, atol=1e-12, rtol=0)
                or plant.tick % self.period or not math.isfinite(remaining_horizon_s)
                or remaining_horizon_s <= 0
                or remaining_horizon_s > HORIZON_STEPS*CONTROL_DT_S + 1e-10
                or not np.isclose(remaining_horizon_s/CONTROL_DT_S,
                                  round(remaining_horizon_s/CONTROL_DT_S), atol=1e-10, rtol=0)):
            raise ValueError("Whole control-boundary horizon required")
        expected_time = stream.start_time+stream.cursor.control_index*CONTROL_DT_S
        if not np.isclose(plant.data.time, expected_time, atol=1e-10, rtol=0):
            raise ValueError("Physical time and recurrent cursor disagree")
        self.end_time = float(plant.data.time)+remaining_horizon_s
        if stream.cursor.control_index:
            raise ValueError("Continue the same episode object across collector blocks; fresh mid-episode scorer prohibited")
        if plant.data.ncon:
            raise ValueError("Fresh task start requires contact-free admission; prior scorer restoration is not implemented")
        self.start_tick, self.start_time = plant.tick, float(plant.data.time)
        self.scorer = ContactScorer(plant.spec)
        self.touched = False
        self.hard_failure = None
        self.finished = False
        self.transitions, self.requests, self.contacts = [], [], []
        self.states, self.motors, self.targets, self.integration, self.times = [], [], [], [], []
        self.signed, self.loaded, self.designated = [False], [False], [False]
        self.missing_contact_evidence_ticks = []
        self._capture()

    def _capture(self):
        p = self.plant
        self.states.append(p.state().copy()); self.motors.append(p.motor_thrust_N.copy())
        self.targets.append(p.data.ctrl.copy()); self.integration.append(self.capture_integration().copy())
        self.times.append(float(p.data.time))

    def _failure(self):
        m = state_metrics(np.asarray(self.states[-1:]), self.plant.spec)
        if not m["inside_airspace"][0]:
            return "FLIGHT_VOLUME_EXIT"
        for item in (self.motors[-1], self.targets[-1]):
            if (not np.isfinite(item).all() or np.any(item < 0)
                    or np.any(item > self.plant.profile.max_rotor_thrust_N)):
                return "ACTUATOR_STATE_LIMIT"
        if not self.touched:
            for metric, key, reason in (("speed_norm_m_s", "max_com_speed_m_s", "PRECONTACT_SPEED_LIMIT"),
                ("body_rate_norm_rad_s", "max_body_rate_rad_s", "PRECONTACT_BODY_RATE_LIMIT"),
                ("tilt_deg", "max_tilt_deg", "PRECONTACT_TILT_LIMIT")):
                if m[metric][0] > self.envelope[key]:
                    return reason
        return None

    def collect(self, max_controls=None, *, external_truncation=False):
        if self.finished:
            raise RuntimeError("Episode finished; explicit new restore required")
        if max_controls is not None and (type(max_controls) is not int or max_controls < 1):
            raise ValueError("Positive collector block length required")
        if external_truncation and max_controls is None:
            raise ValueError("External truncation needs an explicit collector block length")
        p, count = self.plant, 0
        start_transition = len(self.transitions)
        while not self.finished and (max_controls is None or count < max_controls):
            self.hard_failure = self._failure()
            if self.hard_failure:
                self.finished = True
                break
            packet = self.stream.request(p.state(), p.data.time)
            saturated = bool(p.set_ctbr(packet["command"]))
            packet["allocated_motor_targets_N"] = p.data.ctrl.copy()
            packet["allocation_saturated"] = saturated
            packet["accepted"] = not saturated
            self.requests.append(packet)
            if saturated:
                self.hard_failure, self.finished = "ALLOCATION_SATURATION", True
                # A sampled rejected decision is still a terminal PPO transition.
                # Its attempted targets are logged, but memory/previous command
                # are not committed and there is no physical step.
                self.transitions.append(dict(request_index=len(self.requests)-1,
                    start_tick=p.tick, end_tick=p.tick, substeps=0,
                    value_raw=packet["value_raw"], next_value_raw=0.,
                    terminated=True, truncated=False,
                    episode_start=self.stream.cursor.control_index == 0,
                    on_policy_sampled_action=self.stream.sample_actions))
                break
            self.stream.accept(packet["command"], packet["apply_time_s"])
            before_tick = p.tick
            for _ in range(self.period):
                try:
                    rows = p.step_physics()
                except Exception:
                    self.hard_failure, self.finished = "NATIVE_STEP_EXCEPTION", True
                    self._capture()  # Also retain a bad/reset/nonmonotonic native clock.
                    self.missing_contact_evidence_ticks.append(p.tick)
                    raise
                self._capture()  # Raw physical state precedes all optional analysis.
                if p.tick != self.start_tick+len(self.states)-1 or not np.isclose(
                        p.data.time, self.start_time+(p.tick-self.start_tick)*p.dt, atol=1e-10, rtol=0):
                    raise ValueError("Native physics clock discontinuity")
                signed = any(r["distance_m"] <= 0 for r in rows)
                loaded = any(r["normal_force_N"] > 0 for r in rows)
                self.signed.append(signed); self.loaded.append(loaded)
                self.designated.append(any(r["normal_force_N"] > 0 and r["group"] in PATCH_GROUPS
                    and r["other_geom"] in p.spec.legal_targets for r in rows))
                if rows:
                    self.contacts.append(dict(tick=p.tick, elapsed_s=float(p.data.time-self.start_time),
                                              records=copy.deepcopy(rows)))
                self.scorer.observe(rows, p.pre_state, p.tick)
                self.touched = self.touched or signed or loaded
                self.hard_failure = self._failure()
                if self.hard_failure:
                    break
            deadline = p.data.time+1e-10 >= self.end_time
            terminated = bool(deadline or self.hard_failure)
            truncated = bool(external_truncation and not terminated and max_controls is not None and count+1 == max_controls)
            next_value = 0. if terminated else self.stream.next_value(p.state(), p.data.time)
            self.transitions.append(dict(request_index=len(self.requests)-1,
                start_tick=before_tick, end_tick=p.tick, substeps=p.tick-before_tick,
                value_raw=packet["value_raw"], next_value_raw=next_value,
                terminated=terminated, truncated=truncated,
                episode_start=self.stream.cursor.control_index == 1,
                on_policy_sampled_action=self.stream.sample_actions))
            self.finished = terminated or truncated
            count += 1
        return self.transitions[start_transition:]

    def persist_raw(self, directory):
        """Write raw arrays/contacts BEFORE scorer/recovery postprocessing."""
        directory = Path(directory); directory.mkdir(parents=True, exist_ok=True)
        arrays = dict(states=np.asarray(self.states), motor_thrust_N=np.asarray(self.motors),
            motor_targets_N=np.asarray(self.targets), integration_states=np.asarray(self.integration),
            time_s=np.asarray(self.times), elapsed_s=np.asarray(self.times)-self.start_time,
            signed_contact=np.asarray(self.signed), loaded_contact=np.asarray(self.loaded),
            designated_loaded_contact=np.asarray(self.designated))
        with (directory/"trajectory.npz").open("xb") as f:
            np.savez_compressed(f, **arrays)
        packet_arrays = {key: np.asarray([packet[key] for packet in self.requests]) for key in
            ("observation", "raw_action", "mean_action", "raw_log_prob", "value_raw", "command", "apply_time_s",
             "actor_hidden_before", "actor_hidden_after", "critic_hidden_before", "critic_hidden_after",
             "allocated_motor_targets_N", "allocation_saturated", "accepted")}
        with (directory/"actor-commands.npz").open("xb") as f:
            np.savez_compressed(f, **packet_arrays)
        for name, data in (("contacts.json", self.contacts), ("transitions.json", self.transitions)):
            with (directory/name).open("x") as f:
                json.dump(data, f, indent=2, allow_nan=False); f.write("\n")
        with (directory/"raw-status.json").open("x") as f:
            json.dump(dict(evidence_kind=self.evidence_kind, hard_failure=self.hard_failure,
                finished=self.finished, missing_contact_evidence_ticks=self.missing_contact_evidence_ticks,
                no_automatic_reset=True, no_teacher_or_pd_switch=True), f, indent=2)
            f.write("\n")
        return arrays

    def assess(self):
        if self.missing_contact_evidence_ticks:
            return dict(evidence_kind=self.evidence_kind, complete_horizon=False,
                hard_failure=self.hard_failure, contact="UNKNOWN_INCOMPLETE_INTERVAL_REPORT",
                recovery="NOT_EVALUATED", safe_full_task="NOT_EVALUATED", ppo_updates=0,
                physics_steps=self.plant.tick-self.start_tick, training_batch_eligible=False)
        contact = self.scorer.finish()
        metrics = state_metrics(np.asarray(self.states), self.plant.spec)
        if len(self.states) > 1:
            rec = recovery_metrics(dict(time_s=np.asarray(self.times), **metrics,
                signed_contact=np.asarray(self.signed), loaded_contact=np.asarray(self.loaded),
                designated_loaded_contact=np.asarray(self.designated)), self.recovery,
                native_first_contact="QUALIFIED" if contact["qualified"] else "REJECTED", expected_dt_s=self.plant.dt)
        else:
            rec = dict(recovery="NOT_EVALUATED", reason="NO_EXECUTED_PHYSICS")
        body_signed = sum(r["group"] == "body" and r["distance_m"] <= 0
                          for e in self.contacts for r in e["records"])
        body_loaded = sum(r["group"] == "body" and r["normal_force_N"] > 0
                          for e in self.contacts for r in e["records"])
        complete = bool(self.finished and self.hard_failure is None and self.times[-1]+1e-10 >= self.end_time)
        safe = complete and contact["qualified"] and rec["recovery"] == "PASS" and body_loaded == 0
        return dict(evidence_kind=self.evidence_kind, contact=contact, recovery=rec,
            complete_horizon=complete, hard_failure=self.hard_failure,
            physics_steps=self.plant.tick-self.start_tick, actor_requests=len(self.requests),
            accepted_commands=sum(r["accepted"] for r in self.requests),
            body_signed_points=int(body_signed), body_loaded_points=int(body_loaded),
            safe_full_task="PASS" if safe else "FAIL", reward="UNSELECTED_NOT_COMPUTED",
            ppo_updates=0, on_policy_sampled_actions=self.stream.sample_actions,
            training_batch_eligible=False, observation_kind="SIMULATOR_DEVELOPMENT_NOT_ESTIMATED_RUNTIME",
            structural_survival="UNKNOWN", runtime_handover_to_navigation="NOT_EVALUATED")
