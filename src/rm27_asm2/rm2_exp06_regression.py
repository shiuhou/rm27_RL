"""913-case matched replay and five-policy comparison for ``rm2-exp06``."""

from __future__ import annotations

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


AUDIT = ROOT / ".agents/runs/recovery-local-20261130/rm2-matched-evaluation/rm2-exp03b-regression-audit/audit.py"
PRIOR_SCORES = AUDIT.parent / "scores.csv"
EXP04_SCORES = ROOT / ".agents/runs/recovery-local-20261130/rm2_training/rm2-exp04/regression-audit/scores.csv"
EXP05_SCORES = ROOT / ".agents/runs/recovery-local-20261130/rm2_training/rm2-exp05/regression-audit/scores.csv"
FAESSLER_REFERENCE = ROOT / ".agents/runs/recovery-local-20261130/collision-overturn-study/faessler-upper-bound/summary.json"
POLICIES = ("adopted_v1", "rm2-exp03b-v2", "rm2-exp04-v2", "rm2-exp05-v2", "rm2-exp06-v2")


def _audit_module():
    spec = importlib.util.spec_from_file_location("rm2_exp05_regression_audit", AUDIT)
    if spec is None or spec.loader is None:
        raise RuntimeError("Cannot load the registered Step-A replay audit")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def _load_previous() -> dict[tuple[str, str, str], dict]:
    rows = list(csv.DictReader(PRIOR_SCORES.open(newline="")))
    rows += [
        row for row in csv.DictReader(EXP04_SCORES.open(newline=""))
        if row["policy"] == "rm2-exp04-v2"
    ]
    rows += [
        row for row in csv.DictReader(EXP05_SCORES.open(newline=""))
        if row["policy"] == "rm2-exp05-v2"
    ]
    return {(row["suite"], row["case_id"], row["policy"]): row for row in rows}


def run(candidate: Path, cold_root: Path, output: Path) -> dict:
    audit = _audit_module()
    output.mkdir(parents=True, exist_ok=True)
    profile = load_profile()
    support = audit.support_vertices(ROOT)
    checkpoint = torch.load(candidate, map_location="cpu", weights_only=True)
    if checkpoint.get("interface_version") != "rm27.recovery_interface/2":
        raise ValueError("Selected checkpoint is not an R-M2 v2 actor")
    actor = RecurrentActor(initial_std=0.16)
    actor.load_state_dict(checkpoint["actor"])
    actor.eval()
    incident, large = audit.archive_cases(ROOT, cold_root)
    cases = audit.flight_suite_cases(ROOT, profile, support)
    cases += [row for row in incident if "initial_state" in row]
    cases += [row for row in large if "initial_state" in row]
    winner_rows = [audit.rollout(ROOT, case, "rm2-exp06-v2", actor, profile, support, output)
                   for case in cases]
    nested_cache = {}
    for source in audit.nested_contact_sources(cold_root):
        for source_row in source["rows"]:
            winner_rows.append(audit.nested_contact_rollout(
                ROOT, source, source_row, "rm2-exp06-v2", actor, profile, support,
                output, nested_cache,
            ))
    _write_csv(output / "winner_scores.csv", winner_rows)
    previous = _load_previous()
    winner_index = {(row["suite"], row["case_id"]): row for row in winner_rows}
    merged = []
    comparisons = []
    for key, winner_row in sorted(winner_index.items()):
        suite, case_id = key
        rows = {policy: previous[(suite, case_id, policy)] for policy in POLICIES[:-1]}
        merged.extend([rows[policy] for policy in POLICIES[:-1]] + [winner_row])
        entry = {"suite": suite, "case_id": case_id}
        for policy in POLICIES[:-1]:
            entry[policy] = rows[policy]["classification"]
        entry["rm2_exp06_v2"] = winner_row["classification"]
        for policy in POLICIES[:-1]:
            entry[f"{policy}_vs_exp06"] = _comparison(
                rows[policy]["classification"], winner_row["classification"]
            )
        comparisons.append(entry)
    _write_csv(output / "scores.csv", merged)
    _write_csv(output / "comparisons.csv", comparisons)
    reference = json.loads(FAESSLER_REFERENCE.read_text())
    summary = {
        "experiment_id": "rm2-exp06",
        "candidate_path": str(candidate.relative_to(ROOT)),
        "candidate_sha256": digest(candidate),
        "prior_exp03b_best_survival_sha256": "05704f45468b2c08ce3758efda88786b10dffc09924ca40b7797841463f8262b",
        "exp04_winner_sha256": "eb591d23567099978f4b043cc6259bba99259459898c8f8eaa70178e1cd17e31",
        "adopted_v1_sha256": "da3456c8159c53e2998bffe08b8844eb55bf00bf235f1643ee12dbe28e2d591b",
        "cases_per_policy": len(winner_rows), "merged_rows": len(merged),
        "allocation_veto": False,
        "classification_set": list(audit.CLASSIFICATIONS),
        "policy_classifications": {
            policy: _counts(
                [row for row in merged if row["policy"] == policy]
            ) for policy in POLICIES[:-1]
        } | {"rm2-exp06-v2": _counts(winner_rows)},
        "winner_classifications": _counts(winner_rows),
        "by_suite": _by_suite(winner_rows),
        "comparison_counts": {
            policy: dict(Counter(entry[f"{policy}_vs_exp06"] for entry in comparisons))
            for policy in POLICIES[:-1]
        },
        "comparison_by_suite": {
            suite: {
                policy: dict(Counter(
                    entry[f"{policy}_vs_exp06"]
                    for entry in comparisons if entry["suite"] == suite
                ))
                for policy in POLICIES[:-1]
            }
            for suite in sorted({entry["suite"] for entry in comparisons})
        },
        "faessler_reference_r15": {
            "source": str(FAESSLER_REFERENCE.relative_to(ROOT)),
            "source_sha256": digest(FAESSLER_REFERENCE),
            "pass": reference["groups"]["r15"]["classifications"]["PASS"],
            "cases": reference["groups"]["r15"]["cases"],
        },
        "step_a_source_scores_sha256": digest(PRIOR_SCORES),
        "exp04_source_scores_sha256": digest(EXP04_SCORES),
        "exp05_source_scores_sha256": digest(EXP05_SCORES),
    }
    (output / "summary.json").write_text(json.dumps(summary, indent=2) + "\n")
    (output / "report.md").write_text(_report(summary))
    return summary


def _write_csv(path: Path, rows: list[dict]) -> None:
    with path.open("w", newline="") as handle:
        fields = sorted({key for row in rows for key in row})
        writer = csv.DictWriter(handle, fieldnames=fields)
        writer.writeheader()
        writer.writerows(rows)


def _counts(rows: list[dict]) -> dict:
    return {name: sum(row["classification"] == name for row in rows)
            for name in ("PASS", "FAIL", "SURVIVAL_UNKNOWN", "INVALID")}


def _by_suite(rows: list[dict]) -> dict:
    grouped = defaultdict(list)
    for row in rows:
        grouped[row["suite"]].append(row)
    return {suite: {"cases": len(items), "classifications": _counts(items)}
            for suite, items in sorted(grouped.items())}


def _comparison(reference: str, candidate: str) -> str:
    if reference == "PASS" and candidate == "FAIL":
        return "reference PASS -> exp06 FAIL"
    if reference == "FAIL" and candidate == "PASS":
        return "reference FAIL -> exp06 PASS"
    return "UNCHANGED_OR_OTHER"


def _report(summary: dict) -> str:
    lines = [
        "# rm2-exp06 matched Step-A regression audit", "",
        f"Selected checkpoint `{summary['candidate_path']}` has SHA-256 `{summary['candidate_sha256']}`.",
        "The replay uses the same MuJoCo 142 g ASM2 filterexact plant, CAD support, physical clipping, and `allocation_veto=False` as the prior audits.", "",
        f"Evaluated {summary['cases_per_policy']} cases per policy and merged {summary['merged_rows']} policy rows.", "",
        "| Policy | PASS | FAIL | SURVIVAL_UNKNOWN | INVALID |", "|---|---:|---:|---:|---:|",
    ]
    for policy, counts in summary["policy_classifications"].items():
        lines.append(f"| {policy} | {counts['PASS']} | {counts['FAIL']} | {counts['SURVIVAL_UNKNOWN']} | {counts['INVALID']} |")
    lines.extend(["", "| Comparison | PASS -> FAIL | FAIL -> PASS | Other |", "|---|---:|---:|---:|"])
    for policy, counts in summary["comparison_counts"].items():
        lines.append(
            f"| {policy} -> exp06 | {counts.get('reference PASS -> exp06 FAIL', 0)} | "
            f"{counts.get('reference FAIL -> exp06 PASS', 0)} | {counts.get('UNCHANGED_OR_OTHER', 0)} |"
        )
    lines.extend([
        "", "## Per-suite comparison", "",
        "Each suite keeps its own denominator. Counts below are `reference PASS -> exp06 FAIL`, `reference FAIL -> exp06 PASS`, and unchanged or other outcomes.", "",
        "| Suite | Reference | Cases | PASS -> FAIL | FAIL -> PASS | Other |",
        "|---|---|---:|---:|---:|---:|",
    ])
    for suite, policy_results in summary["comparison_by_suite"].items():
        cases = summary["by_suite"][suite]["cases"]
        for policy, counts in policy_results.items():
            lines.append(
                f"| {suite} | {policy} | {cases} | "
                f"{counts.get('reference PASS -> exp06 FAIL', 0)} | "
                f"{counts.get('reference FAIL -> exp06 PASS', 0)} | "
                f"{counts.get('UNCHANGED_OR_OTHER', 0)} |"
            )
    lines.extend([
        "", f"The deterministic ±15 Faessler reference is {summary['faessler_reference_r15']['pass']}/{summary['faessler_reference_r15']['cases']}.",
        "", "Raw selected-policy traces and receipts are under `traces/` and `receipts/`.", "",
    ])
    return "\n".join(lines)


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--candidate", type=Path, required=True)
    parser.add_argument("--cold-root", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    print(json.dumps(run(args.candidate.resolve(), args.cold_root.resolve(), args.output.resolve()), indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
