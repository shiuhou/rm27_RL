"""Select periodic R-M2 actors in native MuJoCo and replay matched archive cases."""
import argparse
import csv
import importlib.util
import json
from collections import Counter, defaultdict
from pathlib import Path

import torch

from .asset import ROOT, digest
from .flight import load_profile
from .recurrent_full_task import RecurrentActor

MATCHED = ROOT / ".agents/runs/recovery-local-20261130/rm2-matched-evaluation"


def load_script(path):
    spec = importlib.util.spec_from_file_location(path.stem, path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def select(settings, output):
    runner = load_script(MATCHED / "runner.py")
    summaries = {}
    ranking = {}
    for path in sorted(output.glob("actor_*.pt")):
        step = int(path.stem.split("_")[1])
        result = runner._live_candidate(ROOT, output / "evaluations", path, output_label=path.stem)
        counts = result["classifications"]
        gates = result["by_gate"]
        if result["cases"] != 81 or counts["INVALID"] or counts["SURVIVAL_UNKNOWN"]:
            raise ValueError(f"Incomplete matched gate for {path}")
        summaries[path.stem] = result
        metrics = {"total_pass": counts["PASS"], "earliest": -step,
                   "faessler_pass": gates["live_faessler_r15"]["classifications"]["PASS"],
                   "rm1_pass": gates["live_rm1_0.375m"]["classifications"]["PASS"]}
        ranking[path.stem] = tuple(metrics[key] for key in settings["selection"])
    expected = set(range(settings["checkpoint_every"], settings["updates"] + 1,
                         settings["checkpoint_every"])) | {settings["updates"]}
    if expected != {int(label.split("_")[1]) for label in summaries}:
        raise RuntimeError("Missing periodic candidate")
    ordered = sorted(ranking, key=ranking.get, reverse=True)
    winner = ordered[0]
    audit_labels = [winner]
    if settings.get("audit_runner_up_if_tied") and len(ordered) > 1:
        second = ordered[1]
        if summaries[second]["classifications"]["PASS"] == summaries[winner]["classifications"]["PASS"]:
            audit_labels.append(second)
    receipt = {"winner": summaries[winner], "label": winner, "summaries": summaries,
               "selection": settings["selection"], "audit_labels": audit_labels}
    (output / "selection.json").write_text(json.dumps(receipt, indent=2) + "\n")


def write_csv(path, rows):
    with path.open("w", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=sorted(set().union(*(r.keys() for r in rows))))
        writer.writeheader()
        writer.writerows(rows)


def audit(settings, audit_dir, cold, selection, label):
    candidate = ROOT / selection["candidate_path"]
    if digest(candidate) != selection["candidate_sha256"]:
        raise ValueError("Selected checkpoint digest mismatch")
    audit_dir.mkdir(exist_ok=True)
    script = load_script(MATCHED / "rm2-exp03b-regression-audit/audit.py")
    profile = load_profile()
    support = script.support_vertices(ROOT)
    actor = RecurrentActor()
    actor.load_state_dict(torch.load(candidate, map_location="cpu", weights_only=True)["actor"])
    actor.eval()
    cases = script.flight_suite_cases(ROOT, profile, support)
    for suite in script.archive_cases(ROOT, cold):
        cases.extend(case for case in suite if "initial_state" in case)
    rows = [script.rollout(ROOT, case, label, actor, profile, support, audit_dir) for case in cases]
    cache = {}
    for source in script.nested_contact_sources(cold):
        for case in source["rows"]:
            rows.append(script.nested_contact_rollout(ROOT, source, case, label, actor, profile,
                                                      support, audit_dir, cache))
    write_csv(audit_dir / "candidate_scores.csv", rows)
    prior = ROOT / settings["historical_scores"]
    with prior.open(newline="") as stream:
        historical = list(csv.DictReader(stream))
    suite_keys = {(r["suite"], r["case_id"]) for r in rows}
    policies = sorted({r["policy"] for r in historical})
    if len(rows) != 913 or len(suite_keys) != len(rows) or len(policies) != settings.get("reference_policy_count", 5):
        raise ValueError("Unexpected audit denominators")
    transitions = []
    by_suite = defaultdict(Counter)
    for policy in policies:
        reference = [r for r in historical if r["policy"] == policy]
        by_key = {(r["suite"], r["case_id"]): r for r in reference}
        if set(by_key) != suite_keys or len(reference) != len(rows):
            raise ValueError(f"Unmatched cases for {policy}")
        for row in rows:
            key = row["suite"], row["case_id"]
            old = by_key[key]
            for column in ("source_trace_sha256", "source_xml_sha256"):
                if (old.get(column) or "") != (row.get(column) or ""):
                    raise ValueError(f"Source mismatch {key} {column}")
            before, after = old["classification"], row["classification"]
            transitions.append(dict(suite=key[0], case_id=key[1], reference=policy,
                                    reference_class=before, candidate_class=after))
            by_suite[key[0], policy][f"{before}->{after}"] += 1
    write_csv(audit_dir / "comparisons.csv", transitions)
    write_csv(audit_dir / "scores.csv", historical + rows)
    counts = {policy: dict(Counter(r["classification"] for r in historical + rows
                                   if r["policy"] == policy)) for policy in policies + [label]}
    summary = dict(candidate_sha256=digest(candidate), reference_scores_sha256=digest(prior),
                   cases_per_policy=len(rows), counts=counts, allocation_veto=False,
                   per_suite={s: {p: by_suite[s, p] for p in policies} for s, _ in sorted(suite_keys)})
    (audit_dir / "summary.json").write_text(json.dumps(summary, indent=2) + "\n")


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("config", type=Path)
    parser.add_argument("stage", choices=("select", "audit"))
    parser.add_argument("--cold-root", type=Path)
    args = parser.parse_args()
    config = json.loads(args.config.read_text())
    output = args.config.resolve().parent
    if args.stage == "select":
        select(config, output)
    else:
        if not args.cold_root or not args.cold_root.is_dir():
            parser.error("audit requires a readable --cold-root")
        result = json.loads((output / "selection.json").read_text())
        for name in result.get("audit_labels", [result["label"]]):
            primary = name == result["label"]
            folder = "regression-audit" if primary else f"regression-audit-{name}"
            label = config["experiment_id"] + "-v2" + ("" if primary else "-" + name)
            audit(config, output / folder, args.cold_root, result["summaries"][name], label)


if __name__ == "__main__":
    main()
