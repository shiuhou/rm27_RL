"""Read-only reward comparison on closed native archives; never create a plant.

No recorded command becomes a training label. Local windows are retrospective
diagnostics, not validation splits or evidence of a learned controller.
"""
from __future__ import annotations

import argparse
import json
from pathlib import Path

import numpy as np

from .asset import ROOT, digest
from .contact_task import load_contact_spec
from .full_task_resets import SOURCE_IDS
from .full_task_reward import FullTaskReward, score_saved_records, CONTINUOUS_PARAMETERS, WEIGHTS


BASE = ROOT / ".agents/runs/n1-r9-normal-entry"


def compare_archives():
    pins = {}

    def pin(path):
        pins[str(path.relative_to(ROOT))] = digest(path)
        return path

    def read(path):
        return json.loads(pin(path).read_text())

    recovery = read(ROOT / "configs/rm27_asm2_normal_entry.json")["recovery"]
    spec = load_contact_spec()
    cases = []
    for source in SOURCE_IDS:
        folder = (BASE / "derived-entry/low-normal-speed-v1/candidate" if source == "nominal" else
                  BASE / "derived-entry/entry-neighbors-v1" / source / "native")
        cases.append((source + "/planned", folder))
        cases.append((source + "/planned-late", folder))
        for arm in ("zero", "final"):
            cases.append((source + "/" + arm, BASE / "full-task-pilot-v1/late-mean-pair-v1/cases" / source / arm))
    cases.extend([
        ("body-loaded-planned", BASE / "derived-entry/recovery-pd-witness/episode"),
        ("untrained-normal-entry", BASE / "native-actor-episode-v1/episode"),
    ])
    results = {}
    for case_id, folder in cases:
        with np.load(pin(folder / "trajectory.npz"), allow_pickle=False) as data:
            arrays = dict(data)
        contacts = read(folder / "contacts.json")
        outcome = read(folder / "outcome.json" if (folder / "outcome.json").exists() else folder.parent / "outcome.json")
        if case_id.endswith('/planned-late'):
            # A view of the SAME saved physical source at the late Actor reset.
            # No physics, invented motor state, or policy history is generated.
            index = 5950
            count = len(arrays['states'])
            arrays = {k:v[index:].copy() if len(v)==count else
                v[index//50:].copy() if k=='ctbr_Tpqr' else v for k,v in arrays.items()}
            contacts = [e for e in contacts if e['tick'] > index]
        actions, transitions = None, None
        if (folder / "actor-commands.npz").exists():
            with np.load(pin(folder / "actor-commands.npz"), allow_pickle=False) as data:
                actions = data["raw_action"]
            transitions = read(folder / "transitions.json")
        profiles = {}
        for profile in ("baseline", "reflex_continuous_v1"):
            result = score_saved_records(arrays, contacts, outcome, spec=spec, recovery_limits=recovery,
                episode_id=case_id, raw_actions=actions, transitions=transitions,
                recovery_profile=profile, include_records=True)
            records = result.pop("records")
            result["retrospective_windows"] = {
                f"{a:.3f}-{b:.3f}": sum(r["components"]["stabilization_excess"] for r in records
                    if r["start_tick"] >= round(a/spec.dt) and r["end_tick"] <= round(b/spec.dt))
                for a, b in ((.610, .690), (.700, .800))}
            result["zero_physics_decisions"] = sum(r["start_tick"] == r["end_tick"] for r in records)
            # Per-control series permit independent return reconstruction, including refusals.
            result["per_decision"] = [dict(request_index=r["request_index"], start_tick=r["start_tick"],
                end_tick=r["end_tick"], reward=r["reward"], components=r["components"]) for r in records]
            profiles[profile] = result
        a, b = profiles.values()
        for key in WEIGHTS:
            if key != "stabilization_excess" and a["components"][key] != b["components"][key]:
                raise ValueError("Unexpected second reward change: " + case_id + "/" + key)
        signed_ticks = [e['tick'] for e in contacts if any(r['distance_m'] <= 0 for r in e['records'])]
        loaded_ticks = [e['tick'] for e in contacts if any(r['normal_force_N'] > 0 for r in e['records'])]
        def runs(ticks):
            return sum(i==0 or tick != ticks[i-1]+1 for i,tick in enumerate(ticks))
        results[case_id] = dict(profiles=profiles, outcome=summarize_outcome(outcome),
            signed_runs=runs(signed_ticks), loaded_runs=runs(loaded_ticks),
            reset_time_s=float(arrays['time_s'][0]), archive_end_time_s=float(arrays['time_s'][-1]),
            source_family="single-synthetic-normal-entry-family", independent_family=False,
            kind="PLANNED_PHYSICAL_REFERENCE_NOT_ACTOR" if "planned" in case_id else "ARCHIVED_ACTOR")

    old_path = BASE / "full-task-pilot-v1/reward-diagnostics.json"
    old = read(old_path)["results"]
    names = {s+"/planned": "low-normal-nominal" if s == "nominal" else s for s in SOURCE_IDS}
    names["body-loaded-planned"] = "qualified-but-body-loaded"
    parity = {}
    for key, old_key in names.items():
        new = results[key]["profiles"]["baseline"]
        parity[key] = max(abs(new["total_reward"]-old[old_key]["total_reward"]),
            abs(new["discounted_return"]-old[old_key]["discounted_return"]),
            *(abs(new["components"][k]-old[old_key]["components"][k]) for k in WEIGHTS))
    if max(parity.values()) > 1e-9:
        raise ValueError("Historical baseline reward reproduction failed")

    synthetic = synthetic_ordering(recovery)
    ordering = {}
    for profile in ("baseline", "reflex_continuous_v1"):
        positives = [results[s+"/planned"]["profiles"][profile] for s in SOURCE_IDS]
        negatives = [results[key]['profiles'][profile] for key in ('body-loaded-planned','untrained-normal-entry')]
        negatives += [value for key,value in synthetic[profile].items() if key != 'instant-qualified-dwell']
        ordering[profile] = {key: dict(normal_clean_min=min(r[key] for r in positives),
            negative_max=max(r[key] for r in negatives),
            clean_above_negatives=min(r[key] for r in positives) > max(r[key] for r in negatives))
            for key in ("total_reward", "discounted_return")}
        ordering[profile]['late_pairs'] = {source:{metric:dict(
            planned=results[source+'/planned-late']['profiles'][profile][metric],
            cp0=results[source+'/zero']['profiles'][profile][metric],
            final=results[source+'/final']['profiles'][profile][metric],
            clean_above_both=results[source+'/planned-late']['profiles'][profile][metric] > max(
                results[source+'/zero']['profiles'][profile][metric], results[source+'/final']['profiles'][profile][metric]))
            for metric in ('total_reward','discounted_return')} for source in SOURCE_IDS}
        if not all(ordering[profile][key]["clean_above_negatives"] for key in ('total_reward','discounted_return')):
            raise ValueError("Known clean references no longer outrank retained negative controls")

    normal = {}
    for frames in (0, 32768, 65536, 98304):
        evaluation = read(BASE / "full-task-pilot-v1" / f"eval-{frames:06d}.json")
        normal[str(frames)] = {source:summarize_outcome(row) for source,row in evaluation["cases"].items()}
    return dict(schema="rm27.full_task_recovery_offline/1", status="PASS",
        scope="SAVED_DATA_AND_SYNTHETIC_REWARD_ONLY_NOT_POLICY_IMPROVEMENT",
        profiles=["baseline", "reflex_continuous_v1"], parameters=CONTINUOUS_PARAMETERS,
        gamma=.995, physical_archives=len(set(folder for _,folder in cases)), scored_archive_views=len(cases), results=results,
        historical_baseline_max_abs_errors=parity, ordering=ordering, synthetic=synthetic,
        historical_normal_entry_outcomes=normal, source_sha256=pins,
        new_ppo_transitions=0, new_physics_steps=0, new_native_rollouts=0, new_policy_inferences=0,
        independent_families=1, heldout_families=0, official_impact="NOT_EVALUATED",
        universal_return_ranking="FAIL_COUNTEREXAMPLE: instant-qualified synthetic dwell can outrank later clean completion; different touch time, zero-tilt qualification not physically validated. Present in baseline too.",
        limitations=["Seven related sources are one synthetic family, not seven independent families.",
            "Planned+PD controls are physical references, never Actor results or imitation targets.",
            "Windows were chosen retrospectively; complete returns are also reported.",
            "No command intervention or new dynamics; offline ordering does not establish control guidance.",
            "The retained body-load latch removes recovery shaping after the first loading.",
            "Synthetic dwell/abort states are counterexamples for reward semantics, not physically validated flight."])


def summarize_outcome(outcome):
    first = outcome["contact"].get("first_touch")
    return dict(qualified=outcome["contact"]["qualified"], contact_reason=outcome["contact"]["reason"],
        first_touch_tick=None if first is None else first["tick"],
        recovery=outcome["recovery"]["recovery"], recovery_reason=outcome["recovery"].get("reason"),
        body_loaded_points=outcome.get("body_loaded_points"), hard_failure=outcome.get("hard_failure"),
        clean_full_task=outcome.get("profile_clean_full_task", outcome.get("safe_full_task", "REFERENCE_ONLY")),
        earliest_veto=outcome.get("earliest_veto", outcome.get("earliest_failure")),
        official_impact="NOT_EVALUATED")


def synthetic_ordering(recovery):
    """Explicit reward counterexamples; do not infer feasibility from these rows."""
    contact_tilt_deg = np.degrees(np.arccos(load_contact_spec().target_normal[2]))
    result = {}
    for profile in ("baseline", "reflex_continuous_v1"):
        result[profile] = {}
        for name in ("no-contact-timeout", "pad-dwell-matched-touch-time", "instant-qualified-dwell", "immediate-abort"):
            ledger = FullTaskReward(recovery, episode_id=name, recovery_profile=profile)
            rewards = []
            count = 1 if name == "immediate-abort" else 600
            for i in range(count):
                metrics = dict(tilt_deg=np.zeros(51), body_rate_norm_rad_s=np.zeros(51),
                    speed_norm_m_s=np.zeros(51), inside_airspace=np.ones(51, bool),
                    world_vertical_velocity_m_s=np.zeros(51), world_horizontal_speed_m_s=np.zeros(51))
                qtick = 6001 if name == 'pad-dwell-matched-touch-time' else 1
                dwell = name in ('pad-dwell-matched-touch-time','instant-qualified-dwell') and (i+1)*50 >= qtick
                if name == 'pad-dwell-matched-touch-time' and dwell:
                    # Same board-relative orientation as the physical contact;
                    # this is still a synthetic stationary suffix, not dynamics.
                    metrics['tilt_deg'][:] = contact_tilt_deg
                native = dict(qualified=True, reason="QUALIFIED", first_touch=dict(tick=qtick),
                              first_loaded=dict(tick=qtick)) if dwell else None
                record = ledger.step(request_index=i, start_tick=i*50, end_tick=(i+1)*50,
                    raw_action=np.zeros(4), metrics=metrics, signed_contact=np.full(50,dwell),
                    loaded_contact=np.full(50,dwell), body_loaded_contact=np.zeros(50,bool),
                    native_result=native, terminated=i==count-1, complete_horizon=i==599,
                    hard_failure="FLIGHT_VOLUME_EXIT" if name=="immediate-abort" else None)
                rewards.append(record["reward"])
            result[profile][name] = dict(kind="SYNTHETIC_REWARD_NOT_PHYSICS",
                total_reward=float(sum(rewards)), discounted_return=float(np.power(.995,np.arange(count))@rewards),
                components=ledger.totals)
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", required=True, type=Path)
    args = parser.parse_args()
    if args.output.exists():
        raise FileExistsError("Offline receipts are write-once")
    result = compare_archives()
    args.output.parent.mkdir(parents=True, exist_ok=True)
    with args.output.open("x") as f:
        json.dump(result, f, indent=2, allow_nan=False); f.write("\n")
    print(json.dumps(dict(status=result["status"], archives=result["physical_archives"],
        baseline_max_error=max(result["historical_baseline_max_abs_errors"].values()), ordering=result["ordering"])))


if __name__ == "__main__":
    main()
