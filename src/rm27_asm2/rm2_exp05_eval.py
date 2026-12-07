"""Live MuJoCo selector for the registered ``rm2-exp05`` checkpoints."""

from __future__ import annotations

import argparse
import json
from pathlib import Path
import importlib.util

from .asset import ROOT, digest


EVALUATOR = ROOT / ".agents/runs/recovery-local-20261130/rm2-matched-evaluation/runner.py"
FAESSLER_REFERENCE = ROOT / ".agents/runs/recovery-local-20261130/collision-overturn-study/faessler-upper-bound/summary.json"


def _runner():
    spec = importlib.util.spec_from_file_location("rm2_exp05_matched_runner", EVALUATOR)
    if spec is None or spec.loader is None:
        raise RuntimeError("Cannot load the registered live MuJoCo runner")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def evaluate(candidates: list[tuple[str, Path]], output: Path) -> dict:
    output.mkdir(parents=True, exist_ok=True)
    runner = _runner()
    summaries = {}
    for label, candidate in candidates:
        if not candidate.is_file():
            raise FileNotFoundError(candidate)
        summaries[label] = runner._live_candidate(
            ROOT, output, candidate, include_baselines=True, output_label=label
        )

    def rank(item):
        result = item[1]
        faessler = result["by_gate"]["live_faessler_r15"]["classifications"]
        return (
            faessler["PASS"], result["classifications"]["PASS"],
            -result["classifications"]["SURVIVAL_UNKNOWN"],
            -result["classifications"]["INVALID"],
        )

    winner_label, winner = max(summaries.items(), key=rank)
    reference = json.loads(FAESSLER_REFERENCE.read_text())
    result = {
        "experiment_id": "rm2-exp05",
        "architecture_candidate": True,
        "candidate_summaries": summaries,
        "winner_label": winner_label,
        "winner": winner,
        "selection_key": "max(faessler_pass, total_pass, -survival_unknown, -invalid)",
        "faessler_reference": {
            "source": str(FAESSLER_REFERENCE.relative_to(ROOT)),
            "source_sha256": digest(FAESSLER_REFERENCE),
            "pass": reference["groups"]["r15"]["classifications"]["PASS"],
            "cases": reference["groups"]["r15"]["cases"],
        },
        "allocation_veto": False,
    }
    (output / "selection.json").write_text(json.dumps(result, indent=2) + "\n")
    lines = [
        "# rm2-exp05 periodic live MuJoCo gate", "",
        "All rows use the registered filterexact 142 g ASM2 plant, CAD support, physical rotor clipping, and `allocation_veto=False`.", "",
        "| Checkpoint | Faessler ±15 PASS | Synthetic PASS | R-M1 PASS | Total PASS | SURVIVAL_UNKNOWN | INVALID |",
        "|---|---:|---:|---:|---:|---:|---:|",
    ]
    for label, summary in summaries.items():
        gates = summary["by_gate"]
        f = gates["live_faessler_r15"]["classifications"]
        s = gates["live_synthetic_grid"]["classifications"]
        r = gates["live_rm1_0.375m"]["classifications"]
        c = summary["classifications"]
        lines.append(
            f"| {label} | {f['PASS']}/45 | {s['PASS']}/24 | {r['PASS']}/12 | "
            f"{c['PASS']}/81 | {c['SURVIVAL_UNKNOWN']} | {c['INVALID']} |"
        )
    lines.extend([
        "",
        f"Winner is `{winner_label}` by Faessler PASS first, then total PASS. The deterministic ±15 reference is {result['faessler_reference']['pass']}/{result['faessler_reference']['cases']}.",
        "",
    ])
    (output / "report.md").write_text("\n".join(lines))
    return result


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--candidate", action="append", required=True,
                        help="label=path to an actor-only v2 checkpoint")
    args = parser.parse_args()
    candidates = []
    for specification in args.candidate:
        if "=" not in specification:
            raise ValueError("--candidate must be label=path")
        label, path = specification.split("=", 1)
        candidates.append((label, Path(path).resolve()))
    print(json.dumps(evaluate(candidates, args.output), indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
