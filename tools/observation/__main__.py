"""Read saved RM27 experiment records and optionally publish a W&B report."""
from __future__ import annotations

import argparse
import csv
import json
from pathlib import Path
import sys
import tempfile
import time

from .data import build_snapshot
from .diagnostics import check_repository, index_repository, run_suite
from .sync import Publisher, canonical, destination, exclusive_writer, probe_api, probe_destination, write_json


ROOT = Path(__file__).resolve().parents[2]
RUNS = ROOT / ".agents/runs"
OUTPUT = RUNS / "rm27-observer"
STUDIES = RUNS / "n1-r9-normal-entry"
CURRENT = STUDIES / "full-task-approach-v2"
HISTORY = STUDIES / "full-task-recovery-v1"
WATCH_SECONDS = 30
WANDB_CONFIG = ROOT / "configs/rm27_wandb.json"


def parser():
    result = argparse.ArgumentParser(description=__doc__)
    commands = result.add_subparsers(dest="command", required=True)
    for name in ("snapshot", "sync", "check"):
        command = commands.add_parser(name)
        command.add_argument("--study-root", type=Path, action="append", help="saved study directory, repeatable")
        if name != "check":
            command.add_argument("--output", type=Path, default=OUTPUT)
        if name == "sync":
            command.add_argument("--watch", action="store_true", help=f"read updates every {WATCH_SECONDS} seconds")
            command.add_argument("--offline", action="store_true", help="write local W&B SDK bundles without publishing")
            command.add_argument("--config", type=Path, default=WANDB_CONFIG)
    probe = commands.add_parser("probe-wandb", help="check W&B API access")
    probe.add_argument("--config", type=Path, default=WANDB_CONFIG)
    probe.add_argument("--project", action="store_true", help="check the configured project with local credentials")
    index = commands.add_parser("index")
    index.add_argument("--root", type=Path, action="append", help="evidence root, repeatable")
    index.add_argument("--output", type=Path, default=OUTPUT)
    tests = commands.add_parser("test")
    tests.add_argument("--suite", choices=("tools", "cpu", "archive", "cuda"), default="tools")
    tests.add_argument("--python", default=sys.executable)
    tests.add_argument("--list", action="store_true")
    return result


def isolated_output(directory, sources):
    directory = directory.resolve()
    if directory.is_relative_to(RUNS) and not directory.is_relative_to(OUTPUT):
        raise ValueError("Choose the observer output directory or a directory outside .agents/runs")
    if any(directory.is_relative_to(root.resolve()) for root in sources):
        raise ValueError("Output may not be placed in a selected study directory")
    if any(directory.is_relative_to(ROOT / name) for name in ("src", "tests", "configs", "upstream", "assets", "artifacts", ".git")):
        raise ValueError("Choose an independent output directory")
    return directory


def snapshots(roots, output):
    data = []
    for root in roots:
        snapshot = build_snapshot(root, ROOT)
        study = snapshot["study"]
        if study:
            path = output / "snapshots" / (study["sha256"] + ".json")
            write_json(path, snapshot)
        else:
            path = None
        data.append((snapshot, path))
    return data


def snapshot_summary(records):
    return [{"study": data["study"]["id"] if data["study"] else None,
             "snapshot": str(path) if path else None,
             "arms": {key: {"status": arm["status"], "budget": arm["budget"]}
                      for key, arm in data["arms"].items()},
             "cases": len(data["cases"]), "replay_clips": len(data["replay"]["clips"]),
             "diagnostics": data["diagnostics"]} for data, path in records]


def write_index(output, report):
    write_json(output / "index.json", report)
    rows = report["artifacts"]
    columns = sorted({key for row in rows for key in row}) or ["path", "kind", "logical_bytes"]
    path = output / "index.csv"
    with tempfile.NamedTemporaryFile(mode="w", newline="", encoding="utf-8", dir=output, delete=False) as stream:
        temporary = Path(stream.name)
        try:
            writer = csv.DictWriter(stream, fieldnames=columns)
            writer.writeheader()
            writer.writerows({k: canonical(v) if isinstance(v, (dict, list)) else v for k, v in row.items()} for row in rows)
            stream.close()
            temporary.replace(path)
        finally:
            temporary.unlink(missing_ok=True)


def sync_records(args, roots, output):
    cfg = destination(args.config)
    status_path = output / ("offline-status.json" if args.offline else "online-status.json")
    failures = 0
    last_uploaded = None
    while True:
        records = snapshots(roots, output)
        summary = snapshot_summary(records)
        if not args.offline:
            probe = probe_destination(cfg)
            if probe.get("reason") == "NO_CONFIGURED_AUTH":
                access = probe_api(cfg)
                probe["api_access"] = access
                if access["reason"] == "WANDB_API_HTTP_403_HTML":
                    probe["reason"] = access["reason"]
            if probe["status"] != "PASS":
                status = probe | {"source": summary}
                write_json(status_path, status)
                retryable = probe["reason"] == "SERVICE_UNAVAILABLE" or probe.get("http_status", 0) in (408, 429) or probe.get("http_status", 0) >= 500
                if not args.watch or not retryable:
                    return status
                failures += 1
                time.sleep(min(WATCH_SECONDS * failures, 120))
                continue
        valid = [data for data, _ in records if data["study"] and
                 not any(issue["level"] == "error" for issue in data["diagnostics"])]
        if not valid:
            status = {"status": "BLOCKED", "reason": "NO_VALID_STUDY_SNAPSHOT", "source": summary}
            write_json(status_path, status)
            if not args.watch:
                return status
            time.sleep(WATCH_SECONDS)
            continue
        fingerprint = [(data["study"]["sha256"], data["last_data_update"]) for data in valid]
        done = len(valid) == len(roots) and all(data["arms"] and all(
            arm["status"] == "COMPLETED" for arm in data["arms"].values()) for data in valid)
        if args.watch and fingerprint == last_uploaded and not done:
            time.sleep(WATCH_SECONDS)
            continue
        publisher = None
        try:
            publisher = Publisher(cfg, output, offline=args.offline)
            for data in valid:
                publisher.publish(data)
            finishing, publisher = publisher, None
            finishing.finish()
            status = {"status": "PASS" if len(valid) == len(roots) else "BLOCKED",
                      "mode": "offline" if args.offline else "online", "source": summary,
                      "reports": finishing.report_links}
            if status["status"] == "PASS":
                last_uploaded = fingerprint
            failures = 0
        except KeyboardInterrupt:
            if publisher:
                publisher.finish(success=False)
            raise
        except ImportError as exc:
            if publisher:
                publisher.finish(success=False)
            status = {"status": "BLOCKED", "reason": "MISSING_OBSERVER_DEPENDENCY", "dependency": exc.name, "source": summary}
        except (OSError, ValueError, RuntimeError) as exc:
            if publisher:
                try:
                    publisher.finish(success=False)
                except RuntimeError:
                    pass
            status = {"status": "BLOCKED", "reason": "SYNC_INTERRUPTED", "error_type": type(exc).__name__, "source": summary}
        except Exception as exc:
            # SDK transport exceptions can contain authentication details.
            if publisher:
                try:
                    publisher.finish(success=False)
                except RuntimeError:
                    pass
            status = {"status": "BLOCKED", "reason": "WAND_B_SDK_ERROR", "error_type": type(exc).__name__, "source": summary}
        write_json(status_path, status)
        if not args.watch or (done and status["status"] == "PASS") or status.get("reason") == "MISSING_OBSERVER_DEPENDENCY":
            return status
        if status["status"] != "PASS":
            failures += 1
        print(json.dumps({"status": status["status"], "reports": status.get("reports"),
                          "consecutive_sync_errors": failures, "receipt": str(status_path)}), file=sys.stderr, flush=True)
        time.sleep(min(WATCH_SECONDS * max(1, failures), 120))


def main(argv=None):
    args = parser().parse_args(argv)
    try:
        if args.command == "test":
            result = run_suite(ROOT, args.suite, args.python, list_only=args.list)
        elif args.command == "check":
            result = check_repository(ROOT, args.study_root or [CURRENT])
        elif args.command == "probe-wandb":
            cfg = destination(args.config)
            result = probe_destination(cfg) if args.project else probe_api(cfg)
        elif args.command == "index":
            output = isolated_output(args.output, [Path(path) for path in args.root or [] if Path(path).resolve() != RUNS])
            with exclusive_writer(output, "index"):
                report = index_repository(ROOT, args.root)
                write_index(output, report)
            result = {"status": report["status"], "index_json": str(output / "index.json"),
                      "index_csv": str(output / "index.csv"), "totals": report["totals"],
                      "studies": len(report["studies"]), "warnings": report["warnings"]}
        else:
            roots = list(dict.fromkeys(path.resolve() for path in (args.study_root or [CURRENT, HISTORY])))
            output = isolated_output(args.output, roots)
            if args.command == "snapshot":
                records = snapshots(roots, output)
                result = {"status": "PASS" if all(data["study"] and not any(d["level"] == "error" for d in data["diagnostics"]) for data, _ in records) else "BLOCKED",
                          "source": snapshot_summary(records)}
            else:
                with exclusive_writer(output):
                    result = sync_records(args, roots, output)
    except KeyboardInterrupt:
        return 130
    except (OSError, ValueError, RuntimeError) as exc:
        result = {"status": "BLOCKED", "reason": str(exc)}
    print(json.dumps(result, ensure_ascii=False, indent=2, allow_nan=False))
    return {"PASS": 0, "NOT_RUN": 0, "FAIL": 1, "BLOCKED": 2}.get(result["status"], 1)


if __name__ == "__main__":
    raise SystemExit(main())
