"""Matched Step-A regression replay for the selected ``rm2-exp04`` actor."""

from __future__ import annotations

import argparse
import csv
import importlib.util
import json
from pathlib import Path

import torch

from .asset import ROOT, digest
from .flight import load_profile
from .recurrent_full_task import RecurrentActor


AUDIT = ROOT / ".agents/runs/recovery-local-20261130/rm2-matched-evaluation/rm2-exp03b-regression-audit/audit.py"
PRIOR_SCORES = AUDIT.parent / "scores.csv"
FAESSLER_REFERENCE = ROOT / ".agents/runs/recovery-local-20261130/collision-overturn-study/faessler-upper-bound/summary.json"


def _audit_module():
    spec = importlib.util.spec_from_file_location("rm2_exp04_regression_audit", AUDIT)
    if spec is None or spec.loader is None:
        raise RuntimeError("Cannot load the registered Step-A replay audit")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def run(candidate: Path, cold_root: Path, output: Path) -> dict:
    audit = _audit_module()
    output.mkdir(parents=True, exist_ok=True)
    profile = load_profile()
    support = audit.support_vertices(ROOT)
    checkpoint = torch.load(candidate, map_location="cpu", weights_only=True)
    if checkpoint.get("interface_version") != "rm27.recovery_interface/2":
        raise ValueError("Selected checkpoint is not an R-M2 v2 actor")
    actor = RecurrentActor(initial_std=0.18)
    actor.load_state_dict(checkpoint["actor"])
    actor.eval()
    incident, large = audit.archive_cases(ROOT, cold_root)
    cases = audit.flight_suite_cases(ROOT, profile, support)
    cases += [row for row in incident if "initial_state" in row]
    cases += [row for row in large if "initial_state" in row]
    winner_rows = []
    for case in cases:
        winner_rows.append(audit.rollout(
            ROOT, case, "rm2-exp04-v2", actor, profile, support, output
        ))
    nested_cache = {}
    for source in audit.nested_contact_sources(cold_root):
        for source_row in source["rows"]:
            winner_rows.append(audit.nested_contact_rollout(
                ROOT, source, source_row, "rm2-exp04-v2", actor, profile, support,
                output, nested_cache,
            ))
    with (output / "winner_scores.csv").open("w", newline="") as handle:
        fields = sorted({key for row in winner_rows for key in row})
        writer = csv.DictWriter(handle, fieldnames=fields)
        writer.writeheader()
        writer.writerows(winner_rows)
    previous = list(csv.DictReader(PRIOR_SCORES.open(newline="")))
    previous_index = {(row["suite"], row["case_id"], row["policy"]): row for row in previous}
    winner_index = {(row["suite"], row["case_id"]): row for row in winner_rows}
    merged = []
    comparisons = []
    for key, winner_row in sorted(winner_index.items()):
        suite, case_id = key
        v1 = previous_index[(suite, case_id, "adopted_v1")]
        v2 = previous_index[(suite, case_id, "rm2-exp03b-v2")]
        merged.extend((v1, v2, winner_row))
        comparisons.append({
            "suite": suite, "case_id": case_id,
            "adopted_v1": v1["classification"],
            "rm2_exp03b_v2": v2["classification"],
            "rm2_exp04_v2": winner_row["classification"],
            "adopted_vs_exp04": _comparison(v1["classification"], winner_row["classification"]),
            "exp03b_vs_exp04": _comparison(v2["classification"], winner_row["classification"]),
        })
    with (output / "scores.csv").open("w", newline="") as handle:
        fields = sorted({key for row in merged for key in row})
        writer = csv.DictWriter(handle, fieldnames=fields)
        writer.writeheader()
        writer.writerows(merged)
    with (output / "comparisons.csv").open("w", newline="") as handle:
        fields = list(comparisons[0])
        writer = csv.DictWriter(handle, fieldnames=fields)
        writer.writeheader()
        writer.writerows(comparisons)
    reference = json.loads(FAESSLER_REFERENCE.read_text())
    summary = {
        "experiment_id": "rm2-exp04",
        "candidate_path": str(candidate.relative_to(ROOT)),
        "candidate_sha256": digest(candidate),
        "prior_exp03b_best_survival_sha256": "05704f45468b2c08ce3758efda88786b10dffc09924ca40b7797841463f8262b",
        "adopted_v1_sha256": "da3456c8159c53e2998bffe08b8844eb55bf00bf235f1643ee12dbe28e2d591b",
        "cases_per_policy": len(winner_rows), "merged_rows": len(merged),
        "allocation_veto": False, "classification_set": list(audit.CLASSIFICATIONS),
        "winner_classifications": {name: sum(row["classification"] == name for row in winner_rows) for name in audit.CLASSIFICATIONS},
        "faessler_reference_r15": {
            "source": str(FAESSLER_REFERENCE.relative_to(ROOT)),
            "source_sha256": digest(FAESSLER_REFERENCE),
            "pass": reference["groups"]["r15"]["classifications"]["PASS"],
            "cases": reference["groups"]["r15"]["cases"],
        },
        "step_a_source_scores_sha256": digest(PRIOR_SCORES),
    }
    (output / "summary.json").write_text(json.dumps(summary, indent=2) + "\n")
    (output / "report.md").write_text(_report(summary, comparisons))
    return summary


def _comparison(reference: str, candidate: str) -> str:
    if reference == "PASS" and candidate == "FAIL":
        return "reference PASS -> exp04 FAIL"
    if reference == "FAIL" and candidate == "PASS":
        return "reference FAIL -> exp04 PASS"
    return "UNCHANGED_OR_OTHER"


def _report(summary: dict, comparisons: list[dict]) -> str:
    from collections import Counter
    adopted = Counter(row["adopted_vs_exp04"] for row in comparisons)
    exp03b = Counter(row["exp03b_vs_exp04"] for row in comparisons)
    return "\n".join([
        "# rm2-exp04 matched Step-A regression audit", "",
        f"Selected checkpoint `{summary['candidate_path']}` has SHA-256 `{summary['candidate_sha256']}`.",
        "The replay uses the same MuJoCo 142 g ASM2 filterexact plant, CAD support, physical clipping, and `allocation_veto=False` as Step A.", "",
        f"Evaluated {summary['cases_per_policy']} cases for the selected actor and merged three-policy scores contain {summary['merged_rows']} rows.", "",
        "| Comparison | PASS -> FAIL | FAIL -> PASS | Other |", "|---|---:|---:|---:|",
        f"| adopted v1 -> exp04 | {adopted['reference PASS -> exp04 FAIL']} | {adopted['reference FAIL -> exp04 PASS']} | {adopted['UNCHANGED_OR_OTHER']} |",
        f"| exp03b v2 -> exp04 | {exp03b['reference PASS -> exp04 FAIL']} | {exp03b['reference FAIL -> exp04 PASS']} | {exp03b['UNCHANGED_OR_OTHER']} |",
        "", f"The deterministic ±15 Faessler reference is {summary['faessler_reference_r15']['pass']}/{summary['faessler_reference_r15']['cases']}.",
        "", "Raw selected-policy traces and receipts are under `traces/` and `receipts/`.", "",
    ])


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
