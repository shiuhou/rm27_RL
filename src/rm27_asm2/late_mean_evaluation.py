"""Matched frozen-mean late-start evaluation; no learning or new task gates."""
from __future__ import annotations

import argparse
import copy
import json
import time
import traceback

import numpy as np
import torch

from .asset import ROOT, digest
from .full_task_pilot import OUT as PILOT, create_episode, once, read, atomic_json, verify_freeze, weights_hash
from .full_task_resets import SOURCE_IDS, FAMILY
from .recurrent_full_task import RecurrentPPO, Settings

OUT = PILOT / "late-mean-pair-v1"
DT = .0001
CAP = 14


def canonical_hash(value):
    import hashlib
    return hashlib.sha256(json.dumps(value, sort_keys=True, separators=(",", ":"), allow_nan=False).encode()).hexdigest()


def select_rows(bank):
    rows = [copy.deepcopy(r) for r in bank["rows"] if r["source_time_s"] == .595]
    if len(rows) != 7 or {r["source_id"] for r in rows} != set(SOURCE_IDS):
        raise ValueError("Require exactly the same seven .595s source identities")
    by_id = {r["source_id"]: r for r in rows}
    for row in rows:
        s = row["snapshot"]
        v = np.asarray(s["integration"], dtype=float)
        if (s["tick"] != 5950 or row["source_tick"] != 5950 or s["mask"] != 16383
                or s["dt"] != DT or v.shape != (46,) or not np.isfinite(v).all()
                or not np.isclose(s["remaining_horizon_s"], 2.405, atol=1e-12, rtol=0)
                or not np.isclose(row["recorded_time_s"], .595, atol=1e-10, rtol=0)
                or not np.isclose(row["predecessor_apply_time_s"], .590, atol=1e-10, rtol=0)
                or s["control_phase"] != "BOUNDARY_BEFORE_NEXT_CTBR_APPLY"
                or row["recurrent_initialization"] != "ZERO_AT_TRUE_RL_EPISODE_START"
                or row["rl_episode_semantics"] != "NEW_AUTHORITY_EPISODE_COLD_GRU_NOT_WITNESS_CONTINUATION"
                or row["source_family"] != FAMILY
                or row["split"] != "development_only"
                or not row["admission"]["recorded_contact_free"]):
            raise ValueError("Late-state clock/horizon/cold-GRU/admission identity mismatch")
        for actual, expected in ((v[1:14], s["state13"]), (v[14:18], s["actual_motors"]),
                                 (v[24:28], s["held_targets"])):
            if not np.array_equal(actual, expected):
                raise ValueError("Incomplete physical/motor state channels")
        if not np.isclose(v[0], .595, atol=1e-10, rtol=0):
            raise ValueError("Integration clock differs from declared reset")
    return [by_id[s] for s in SOURCE_IDS]


def touch_command_counts(start_tick, touch_tick, requests, transitions, dt=DT):
    if touch_tick is None:
        return dict(accepted_before_touch=None, completed_full_controls_before_touch=None,
                    commands_with_prior_motor_update=None, reset_to_touch_interval_s=None)
    if touch_tick <= start_tick:
        raise ValueError("First touch must follow a contact-free reset")
    accepted_ticks = [round(r["apply_time_s"]/dt) for r in requests if r["accepted"]]
    return dict(accepted_before_touch=sum(start_tick <= t < touch_tick for t in accepted_ticks),
        completed_full_controls_before_touch=sum(t["substeps"] == 50 and t["end_tick"] < touch_tick for t in transitions),
        commands_with_prior_motor_update=sum(start_tick <= t < touch_tick-1 for t in accepted_ticks),
        reset_to_touch_interval_s=[(touch_tick-start_tick-1)*dt, (touch_tick-start_tick)*dt],
        timing_scope="100us native interval, not exact continuous TOI; accepted beats differ from motor-force influence")


def earliest_veto(start_tick, end_tick, contacts, outcome, decision_tick, dt=DT):
    events = []
    for event in contacts:
        loaded = [r for r in event["records"] if r["group"] == "body" and r["normal_force_N"] > 0]
        if loaded:
            events.append(dict(tick=event["tick"], reason="BODY_LOADING", pairs=loaded))
            break
    contact = outcome["contact"]
    if not contact["qualified"] and contact["first_touch"] is not None:
        events.append(dict(tick=decision_tick, reason=contact["reason"], pairs=contact["first_touch"]["records"]))
    if outcome["hard_failure"] is not None:
        events.append(dict(tick=end_tick, reason=outcome["hard_failure"], pairs=[]))
    if outcome["complete_horizon"]:
        if contact["first_touch"] is None:
            events.append(dict(tick=end_tick, reason="NO_SIGNED_TOUCH_AT_DEADLINE", pairs=[]))
        if outcome["recovery"]["recovery"] != "PASS":
            events.append(dict(tick=end_tick, reason=outcome["recovery"]["reason"], pairs=[]))
    if not events:
        return None
    tick = min(e["tick"] for e in events)
    return dict(tick=tick, elapsed_s=(tick-start_tick)*dt,
        interval_s=[(tick-start_tick-1)*dt, (tick-start_tick)*dt] if tick > start_tick else [0., 0.],
        events=[e for e in events if e["tick"] == tick], within_tick_order="UNKNOWN")


def paired_summary(outcomes, source_ids=SOURCE_IDS):
    if set(outcomes) != set(source_ids) or any(set(outcomes[s]) != {"zero", "final"} for s in source_ids):
        raise ValueError("Complete predeclared seven matched pairs required")
    added, lost, common, neither = [], [], [], []
    for source in source_ids:
        a = outcomes[source]["zero"]["profile_clean_full_task"] == "PASS"
        b = outcomes[source]["final"]["profile_clean_full_task"] == "PASS"
        (common if a and b else lost if a else added if b else neither).append(source)
    counts = {}
    for arm in ("zero", "final"):
        rows = [outcomes[s][arm] for s in source_ids]
        counts[arm] = dict(evaluated=7, clean_full_task=sum(r["profile_clean_full_task"] == "PASS" for r in rows),
            qualified=sum(r["contact"]["qualified"] for r in rows),
            body_loaded=sum(r["body_loaded_points"] > 0 for r in rows),
            recovered=sum(r["recovery"]["recovery"] == "PASS" for r in rows))
    return dict(added=added, lost=lost, common=common, neither=neither, counts=counts,
        pairs=outcomes, independent_source_families=1, independent_heldout=0,
        normal_entry_capability="NOT_TESTED_BY_LATE_START_COMPARISON", automatic_training=False)


def freeze():
    verify_freeze()
    if not read(PILOT/"ledger.json")["closed"] or read(PILOT/"completed.json")["consumed"] != 98304:
        raise ValueError("Original pilot must remain closed")
    rows = select_rows(read(PILOT/"reset-bank.json"))
    checkpoints = {name: PILOT/"checkpoints"/f"checkpoint-{n:06d}.pt" for name,n in (("zero",0),("final",98304))}
    for arm, n in (("zero",0),("final",98304)):
        if digest(checkpoints[arm]) != read(PILOT/f"eval-{n:06d}.json")["checkpoint_sha256"]:
            raise ValueError("Checkpoint differs from original frozen evaluation identity")
    pins = dict(read(PILOT/"freeze.json")["source_pins"])
    for path in [*checkpoints.values(), PILOT/"ledger.json", PILOT/"completed.json",
                 ROOT/"src/rm27_asm2/late_mean_evaluation.py", ROOT/"tests/test_asm2_late_mean_evaluation.py"]:
        pins[str(path.relative_to(ROOT))] = digest(path)
    manifest = dict(study="N1-R9-pilot-late-mean-pair-v1", pilot_scientific_status="NO_GO_NOT_REOPENED",
        rows=rows, cases=[dict(case_id=source+"/"+arm, source_id=source, arm=arm,
            reset_sha256=canonical_hash(next(r for r in rows if r["source_id"] == source)),
            checkpoint=str(checkpoints[arm].relative_to(ROOT)), checkpoint_sha256=digest(checkpoints[arm]))
            for source in SOURCE_IDS for arm in ("zero","final")], source_pins=pins,
        profile="Original pilot safe_full_task exactly; qualified+recovery+whole-flight zero body load+complete remaining horizon",
        mean_actions="Raw Gaussian mean, then original tanh/CTBR decoder; no action sampling",
        cold_gru=True, remaining_horizon_s=2.405,
        authority="New RL episode, identical to pilot reset semantics; no witness burn-in", reward="NOT_COMPUTED",
        evaluator="Existing full_task_pilot.create_episode(sample=False) and NativeFullTaskEpisode.assess",
        budget=dict(new_native_rollouts=14, ppo_transitions=0, replacements=0, replay_rollouts=0),
        stop="Any provenance/restore/technical mismatch stops; policy failure is retained; no retries/replacements",
        command_beats="accepted apply_tick<first_signed_tick; separately apply_tick<first_signed_tick-1 for prior motor update",
        first_failure="First native rejection, ANY positive body loading, or hard stop; recovery failure only at deadline",
        source_families=1, heldout=0, interpretation="Late-state component competence only; no navigation/normal-entry claim")
    once(OUT/"manifest.json", manifest)


def validate_initial(branch, episode, row):
    cursor = episode.stream.cursor
    if (cursor.control_index != 0 or cursor.history.numel() or cursor.actor_hidden.any() or cursor.critic_hidden.any()
            or episode.stream.sample_actions or episode.start_tick != 5950
            or not np.isclose(episode.end_time, 3., atol=1e-10, rtol=0)):
        raise ValueError("Cold mean episode/timing mismatch")
    np.testing.assert_array_equal(branch.integration(), row["snapshot"]["integration"])
    np.testing.assert_array_equal(branch.plant.state(), row["snapshot"]["state13"])
    np.testing.assert_array_equal(branch.plant.motor_thrust_N, row["snapshot"]["actual_motors"])
    np.testing.assert_array_equal(branch.plant.data.ctrl, row["snapshot"]["held_targets"])
    np.testing.assert_array_equal(cursor.previous_accepted_ctbr.numpy()[0], np.asarray(row["snapshot"]["predecessor_ctbr"],np.float32))
    return dict(exact46D_restore=True, actual_motors_exact=True, held_targets_exact=True,
        cold_gru=True, input_history_tokens=0, predecessor_apply_time_s=episode.stream.previous_time,
        start_time_s=episode.start_time, end_time_s=episode.end_time, full_source_row=row,
        restored_integration=branch.integration().tolist())


def collect_save_assess(episode, folder):
    """Preserve raw before assessment, also on collection exceptions."""
    try:
        episode.collect()
    finally:
        episode.persist_raw(folder)
    return episode.assess()


def run():
    torch.set_num_threads(1)
    manifest = read(OUT/"manifest.json")
    authorization = read(OUT/"authorization.json")
    if (authorization.get("approved_native_rollouts") != 14
            or authorization.get("manifest_sha256") != digest(OUT/"manifest.json")
            or read(OUT/"preflight.json")["status"] != "PASS"):
        raise ValueError("Explicit 14-case approval and passed preflight required")
    for path,h in manifest["source_pins"].items():
        if digest(ROOT/path) != h: raise ValueError("Frozen source/checkpoint mismatch: "+path)
    verify_freeze()
    rows = {r["source_id"]:r for r in select_rows(dict(rows=manifest["rows"]))}
    once(OUT/"execution-started.json", dict(started_unix_s=time.time(), manifest_sha256=digest(OUT/"manifest.json")))
    ledger = dict(cap=14, charged=[], completed=[], closed=False, ppo_transitions=0, replay_rollouts=0)
    once(OUT/"ledger.json", ledger)
    from .entry_feasibility import NativeBranch
    outcomes = {s:{} for s in SOURCE_IDS}
    active_case = None
    try:
        branch = NativeBranch()
        once(OUT/"native-model.json", branch.plant.metadata)
        for case in manifest["cases"]:
            active_case = case["case_id"]
            if len(ledger["charged"]) >= CAP or active_case in ledger["charged"]:
                raise RuntimeError("Evaluation budget exhausted or duplicate case")
            ledger["charged"].append(active_case); atomic_json(OUT/"ledger.json", ledger)
            row = rows[case["source_id"]]
            if canonical_hash(row) != case["reset_sha256"] or digest(ROOT/case["checkpoint"]) != case["checkpoint_sha256"]:
                raise ValueError("Paired source/weights changed")
            saved = torch.load(ROOT/case["checkpoint"], map_location="cpu", weights_only=True)
            if (saved["freeze_sha256"] != digest(PILOT/"freeze.json")
                    or saved["consumed"] != (0 if case["arm"] == "zero" else 98304)):
                raise ValueError("Checkpoint training/freeze identity mismatch")
            learner = RecurrentPPO(Settings(**saved["learner"]["settings"]))
            learner.restore(saved["learner"])  # Its unrelated active cursor is deliberately discarded.
            learner.actor.eval(); learner.critic.eval()
            before = (weights_hash(learner.actor), weights_hash(learner.critic))
            episode, _ = create_episode(branch, learner, row, sample=False, episode_id=active_case)
            episode.evidence_kind = "NATIVE_FROZEN_MEAN_LATE_START_MATCHED_DEVELOPMENT"
            folder = OUT/"cases"/case["source_id"]/case["arm"]
            once(folder/"initial-state.json", validate_initial(branch, episode, row))
            outcome = collect_save_assess(episode, folder)
            if episode.missing_contact_evidence_ticks: raise ValueError("Incomplete native contact evidence")
            for packet in episode.requests:
                np.testing.assert_array_equal(packet["raw_action"], packet["mean_action"])
            if before != (weights_hash(learner.actor), weights_hash(learner.critic)):
                raise ValueError("Evaluation changed frozen weights")
            outcome.update(profile_clean_full_task=outcome["safe_full_task"], checkpoint=case["checkpoint"],
                checkpoint_sha256=case["checkpoint_sha256"], reset_id=row["reset_id"],
                reset_sha256=case["reset_sha256"], ppo_updates=0,
                checkpoint_training_updates=saved["learner"]["tensor_updates"],
                reward="NOT_COMPUTED_FROZEN_EVALUATION", zero_gru_at_reset=True,
                first_failure=earliest_veto(episode.start_tick, branch.plant.tick, episode.contacts,
                    outcome, episode.scorer.last_tick),
                touch_control=touch_command_counts(episode.start_tick,
                    None if outcome["contact"]["first_touch"] is None else outcome["contact"]["first_touch"]["tick"],
                    episode.requests, episode.transitions))
            once(folder/"outcome.json", outcome)
            outcomes[case["source_id"]][case["arm"]] = outcome
            ledger["completed"].append(active_case); atomic_json(OUT/"ledger.json", ledger)
            print("LATE_PAIR", active_case, outcome["profile_clean_full_task"], outcome["contact"]["reason"], flush=True)
    except Exception as exc:
        ledger["closed"] = True; ledger["stop"] = "TECHNICAL_OR_PROVENANCE_MISMATCH_NO_REPLACEMENT"
        atomic_json(OUT/"ledger.json", ledger)
        once(OUT/"technical-stop.json", dict(case_id=active_case,error=repr(exc),traceback=traceback.format_exc()))
        raise
    result = paired_summary(outcomes)
    once(OUT/"paired-results.json", result)
    ledger["closed"] = True; atomic_json(OUT/"ledger.json", ledger)
    once(OUT/"completed.json", dict(status="COMPLETE", charged=len(ledger["charged"]),
        completed=len(ledger["completed"]), ppo_transitions=0, replay_rollouts=0,
        counts=result["counts"], added=result["added"],lost=result["lost"],common=result["common"],neither=result["neither"]))


def main():
    parser = argparse.ArgumentParser(); parser.add_argument("mode", choices=("freeze","run")); args = parser.parse_args()
    freeze() if args.mode == "freeze" else run()


if __name__ == "__main__": main()
