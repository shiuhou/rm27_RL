"""Saved-data reward audit for the registered approach candidate; no simulator."""
import argparse
import json
from pathlib import Path

import numpy as np

from .asset import ROOT, digest
from .contact_task import load_contact_spec
from .full_task_approach import PROFILE, PARAMETERS, approach_metrics
from .full_task_resets import SOURCE_IDS
from .full_task_reward import WEIGHTS, score_saved_records
from .full_task_recovery_diagnostics import summarize_outcome


BASE = ROOT / ".agents/runs/n1-r9-normal-entry"


def compare_archives(profile=PROFILE):
    pins, results = {}, {}
    if profile == "balanced_potential_v2":
        from .full_task_approach_v2 import approach_metrics as metric_function, get_parameters
        parameters = get_parameters()
    elif profile == PROFILE:
        metric_function, parameters = approach_metrics, PARAMETERS
    else:
        raise ValueError("Unknown registered approach diagnostic profile")

    def pin(path):
        pins[str(path.relative_to(ROOT))] = digest(path)
        return path

    def read(path):
        return json.loads(pin(path).read_text())

    spec = load_contact_spec()
    recovery = read(ROOT/"configs/rm27_asm2_normal_entry.json")["recovery"]
    cases = []
    for source in SOURCE_IDS:
        witness = BASE/("derived-entry/low-normal-speed-v1/candidate" if source == "nominal"
                        else f"derived-entry/entry-neighbors-v1/{source}/native")
        cases += [(source+"/planned", witness, False), (source+"/planned-late", witness, True)]
        for arm in ("baseline", "candidate"):
            for suite in ("normal", "late"):
                folder = BASE/f"full-task-recovery-v1/{arm}/evaluation/098304/{suite}/{source}"
                cases.append((source+f"/previous-{arm}-{suite}", folder, False))
    cases.append(("body-loaded-planned", BASE/"derived-entry/recovery-pd-witness/episode", False))
    for suite in ("normal", "late"):
        cases.append(("nominal/cp0-"+suite,
            BASE/f"full-task-recovery-v1/baseline/evaluation/000000/{suite}/nominal", False))

    for key, folder, late in cases:
        with np.load(pin(folder/"trajectory.npz"), allow_pickle=False) as data:
            arrays = dict(data)
        contacts = read(folder/"contacts.json")
        outcome = read(folder/"outcome.json" if (folder/"outcome.json").exists() else folder.parent/"outcome.json")
        actions, transitions = None, None
        if (folder/"actor-commands.npz").exists():
            with np.load(pin(folder/"actor-commands.npz"), allow_pickle=False) as data:
                actions = data["raw_action"]
            transitions = read(folder/"transitions.json")
        if late:
            size, offset = len(arrays["states"]), 5950
            arrays = {k: v[offset:].copy() if len(v) == size else v[offset//50:].copy()
                      if k == "ctbr_Tpqr" else v for k, v in arrays.items()}
            contacts = [e for e in contacts if e["tick"] > offset]
        profiles = {}
        for selected in ("disabled", profile):
            profiles[selected] = score_saved_records(arrays, contacts, outcome, spec=spec,
                recovery_limits=recovery, episode_id=key, raw_actions=actions, transitions=transitions,
                approach_profile=selected, include_records=True)
        old, new = profiles.values()
        for term in WEIGHTS:
            if old["components"][term] != new["components"][term]:
                raise ValueError("Another reward component changed: "+key+"/"+term)
        phi0 = float(metric_function(arrays["states"][:1], spec)["approach_potential"][0])
        residual = new["discounted_return"]-old["discounted_return"]+parameters["amplitude"]*phi0
        if abs(residual) > 1e-10:
            raise ValueError("Complete-episode discounted telescoping failed: "+key)
        a, b = old.pop("records"), new.pop("records")
        series = []
        for before, after in zip(a, b):
            series.append(dict(start_tick=after["start_tick"], end_tick=after["end_tick"],
                baseline_reward=before["reward"], candidate_reward=after["reward"],
                approach_potential_reward=after["components"]["approach_potential"]))
        results[key] = dict(profiles=profiles, initial_potential=phi0, telescoping_residual=residual,
            nonzero_shaping_decisions=sum(abs(r["approach_potential_reward"]) > 1e-12 for r in series),
            shaping_range=[min(r["approach_potential_reward"] for r in series),
                           max(r["approach_potential_reward"] for r in series)],
            per_decision=series, outcome=summarize_outcome(outcome),
            source_family="single-synthetic-normal-entry-family",
            evidence_kind="PLANNED_PHYSICAL_REFERENCE_NOT_ACTOR" if "planned" in key else "ARCHIVED_ACTOR")
    ordering = {}
    for source in SOURCE_IDS:
        for suite in ("normal", "late"):
            positive = results[source+("/planned" if suite == "normal" else "/planned-late")]
            for arm in ("baseline", "candidate"):
                negative = results[source+f"/previous-{arm}-{suite}"]
                if abs(positive["initial_potential"]-negative["initial_potential"]) > 1e-12:
                    raise ValueError("Saved paired starts have different potential")
                difference = {selected:positive["profiles"][selected]["discounted_return"]
                    -negative["profiles"][selected]["discounted_return"] for selected in ("disabled", profile)}
                ordering[f"{source}/{suite}/{arm}"] = difference
    return dict(schema="rm27.approach_potential_offline/1", status="PASS", parameters=parameters,
        physical_archives=len({p for _, p, _ in cases}), scored_archive_views=len(cases), results=results,
        paired_discounted_clean_minus_failed=ordering,
        max_telescoping_residual=max(abs(r["telescoping_residual"]) for r in results.values()),
        source_sha256=pins, new_environment_transitions=0, new_physics_steps=0, new_native_rollouts=0,
        new_policy_inferences=0, policy_improvement="NOT_EVALUATED",
        limitations=["All views belong to one correlated synthetic source family; no independent holdout.",
            "Witness commands measure effort only; never demonstration labels or policy input.",
            "Discounted completed return rankings are preserved, not improved, by construction.",
            "Representative patch points cannot certify footprint/body clearance or physical reachability.",
            "No evidence yet that finite-budget PPO learns better; sparse postcontact recovery is unchanged."])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--profile", choices=(PROFILE,"balanced_potential_v2"), default=PROFILE)
    args = parser.parse_args()
    path = args.output.resolve()
    path.relative_to(ROOT)
    if path.exists():
        raise FileExistsError("Do not overwrite prior diagnostic receipt")
    result = compare_archives(args.profile)
    path.parent.mkdir(exist_ok=True, parents=True)
    with path.open("x") as stream:
        json.dump(result, stream, indent=2, allow_nan=False)
        stream.write("\n")
    print(json.dumps({k:v for k, v in result.items() if k not in
        {"results", "source_sha256", "paired_discounted_clean_minus_failed"}}, indent=2))


if __name__ == "__main__":
    main()
