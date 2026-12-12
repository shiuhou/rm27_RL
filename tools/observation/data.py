"""Read saved Native paired-study records without importing execution code.

This module never opens checkpoints or trajectories and never evaluates a scorer.
Hashes in evaluation records are checked against other saved identities, not
against the current source tree or deserialized checkpoint contents.
"""
from __future__ import annotations

from collections import Counter, defaultdict
from datetime import datetime, timezone
import hashlib
import json
import math
import os
from pathlib import Path
import re


SCHEMA = "rm27.observation.snapshot/1"
MAX_JSON_BYTES = 16 * 1024 * 1024
MAX_JSONL_BYTES = 32 * 1024 * 1024
MAX_JSONL_ROWS = 100_000
_SHA256 = re.compile(r"^[0-9a-f]{64}$")


def _utc(timestamp):
    return datetime.fromtimestamp(timestamp, timezone.utc).isoformat()


def _integer(value):
    return value if type(value) is int and value >= 0 else None


def _number(value):
    return value if type(value) in (int, float) and math.isfinite(value) else None


def _boolean(value):
    return value if type(value) is bool else None


def _pass(value):
    return True if value == "PASS" else False if value == "FAIL" else None


def _dict(value):
    return value if isinstance(value, dict) else {}


def _strict_object(pairs):
    result = {}
    for key, value in pairs:
        if key in result:
            raise ValueError("duplicate JSON key: " + key)
        result[key] = value
    return result


def _invalid_constant(value):
    raise ValueError("non-finite JSON number: " + value)


def _finite_float(value):
    number = float(value)
    if not math.isfinite(number):
        raise ValueError("non-finite JSON number: " + value)
    return number


def _category(value, *, none="UNKNOWN"):
    return value if isinstance(value, str) else none if value is None else "UNKNOWN"


def _decode(text):
    return json.loads(text, object_pairs_hook=_strict_object,
                      parse_constant=_invalid_constant, parse_float=_finite_float)


class _Reader:
    def __init__(self, project_root):
        self.project_root = project_root
        self.diagnostics = []
        self.files = {}
        self.states = {}

    def path(self, path):
        return str(Path(path).resolve())

    def issue(self, level, code, path, message):
        self.diagnostics.append(dict(level=level, code=code,
                                     path=self.path(path), message=message))

    def text(self, path, limit):
        path = Path(path)
        key = self.path(path)
        try:
            with path.open("rb") as stream:
                # A bounded read also protects a browser poll from a bad path
                # pointing at an unexpectedly large evidence file.
                raw = stream.read(limit + 1)
                stat = os.fstat(stream.fileno())
            if len(raw) > limit:
                self.states[key] = "TOO_LARGE"
                self.issue("error", "READ_LIMIT", path,
                           f"Record exceeds the {limit}-byte read limit; not truncated into evidence.")
                return None
            current = path.stat()
            if len(raw) != stat.st_size or (stat.st_ino, stat.st_size, stat.st_mtime_ns) != (
                    current.st_ino, current.st_size, current.st_mtime_ns):
                self.states[key] = "CHANGING"
                self.issue("warning", "CHANGING_RECORD", path,
                           "Record changed while being read; retry on the next refresh.")
                return None
            self.files[key] = dict(size_bytes=len(raw), modified_at=_utc(stat.st_mtime),
                                   modified_unix_s=stat.st_mtime,
                                   sha256=hashlib.sha256(raw).hexdigest())
            self.states[key] = "READ"
            return raw.decode("utf-8")
        except FileNotFoundError:
            self.states[key] = "MISSING"
        except (OSError, UnicodeError) as exc:
            self.states[key] = "ERROR"
            self.issue("error", "READ_ERROR", path, str(exc))
        return None

    def json(self, path, *, required=False):
        text = self.text(path, MAX_JSON_BYTES)
        if text is None:
            if required and self.states.get(self.path(path)) == "MISSING":
                self.issue("warning", "MISSING_RECORD", path, "Required saved record is absent.")
            return None
        try:
            value = _decode(text)
            if not isinstance(value, dict):
                raise ValueError("expected a JSON object")
            self.states[self.path(path)] = "VALID"
            return value
        except (ValueError, TypeError) as exc:
            self.states[self.path(path)] = "INVALID"
            self.issue("warning", "INCOMPLETE_OR_INVALID_JSON", path,
                       "Saved JSON is incomplete or invalid; values remain unknown: " + str(exc))
            return None

    def jsonl(self, path):
        text = self.text(path, MAX_JSONL_BYTES)
        if text is None:
            return None
        lines = text.splitlines(keepends=True)
        if len(lines) > MAX_JSONL_ROWS:
            self.issue("error", "ROW_LIMIT", path, "Too many JSONL rows; no truncated aggregate is reported.")
            return None
        rows = []
        for index, line in enumerate(lines, 1):
            if not line.endswith(("\n", "\r")):
                self.issue("warning", "PARTIAL_JSONL_TAIL", path,
                           f"Line {index} has no completed line terminator and is pending.")
                break
            if not line.strip():
                continue
            try:
                row = _decode(line)
                if not isinstance(row, dict):
                    raise ValueError("expected a JSON object")
            except (ValueError, TypeError) as exc:
                self.issue("error", "MALFORMED_JSONL_LINE", path,
                           f"Complete line {index} is invalid: {exc}; aggregate unavailable.")
                return None
            rows.append(row)
        return rows

    def latest(self, folder):
        prefix = str(folder.resolve()) + "/"
        times = [record["modified_unix_s"] for path, record in self.files.items()
                 if path.startswith(prefix)]
        return _utc(max(times)) if times else None


def _stage(consumed, sampling, *, episode_end=False):
    frames = _integer(sampling.get("stage_frames"))
    weights = sampling.get("stage_time_weights")
    if consumed is None or not frames or not isinstance(weights, list) or not weights:
        return None
    index = min(max(0, consumed - int(episode_end)) // frames, len(weights) - 1)
    return dict(number=index + 1, start_consumed=index * frames,
                end_consumed=(index + 1) * frames,
                source_time_weights=weights[index],
                basis="episode_end_consumed" if episode_end else "next_reset_sampling_from_saved_consumed_budget",
                active_episode_sampling_stage=None)


def _count_known(values):
    values = list(values)
    # Partial missing metrics must never turn into a lower success count.
    return sum(values) if all(type(value) is bool for value in values) else None


def _training(reader, folder, ledger, sampling):
    path = folder / "episodes.jsonl"
    rows = reader.jsonl(path)
    groups = defaultdict(list)
    seen = set()
    previous_consumed = -1
    valid = rows is not None
    for row in rows or []:
        episode_id = row.get("episode_id")
        consumed = _integer(row.get("consumed"))
        source_time = _number(row.get("source_time_s"))
        if (not isinstance(episode_id, str) or episode_id in seen
                or consumed is None or consumed <= previous_consumed
                or source_time is None or source_time < 0):
            reader.issue("error", "TRAINING_EPISODE_IDENTITY", path,
                         "Missing/duplicate episode identity or invalid end budget/reset time; aggregate unavailable.")
            valid = False
            break
        seen.add(episode_id)
        previous_consumed = consumed
        stage = _stage(consumed, sampling, episode_end=True)
        groups[(stage["number"] if stage else None, source_time)].append(row)
    summary = []
    if valid:
        for (stage, source_time), records in sorted(groups.items(), key=lambda item: (item[0][0] or 0, item[0][1])):
            summary.append(dict(stage=stage, source_time_s=source_time, episodes=len(records),
                stage_basis="episode_end_consumed", reset_sampling_stage=None,
                stage_label=f"Stage {stage} at episode end; reset sampling stage unknown" if stage else "Unknown stage",
                qualified=_count_known(None if not isinstance(row.get("contact_reason"), str)
                                       else row["contact_reason"] == "QUALIFIED" for row in records),
                recovery=_count_known(_pass(row.get("recovery")) for row in records),
                clean_full_task=_count_known(_pass(row.get("safe_full_task")) for row in records),
                body_loaded=_count_known(None if _integer(row.get("body_loaded_points")) is None
                                         else row["body_loaded_points"] > 0 for row in records),
                contact_reasons=dict(Counter(_category(row.get("contact_reason")) for row in records)),
                hard_failures=dict(Counter(_category(row.get("hard_failure", "UNKNOWN"), none="NONE") for row in records)),
                recovery_reasons=dict(Counter(_category(row.get("recovery")) for row in records))))
    tail = reader.json(folder / "final-open-training-episode" / "status.json")
    end = max((row["consumed"] for row in rows), default=0) if valid else None
    consumed = _integer(ledger.get("consumed"))
    remaining = consumed - end if consumed is not None and end is not None and consumed >= end else None
    pending = dict(pending=_boolean((tail or {}).get("pending")),
                   reason=(tail or {}).get("reason"),
                   decisions_after_last_completed=remaining,
                   status="SAVED_PENDING" if tail and tail.get("pending") is True
                   else "UNKNOWN" if remaining is None
                   else "UNFINISHED_OR_UNPERSISTED" if remaining else "NO_UNACCOUNTED_DECISIONS")
    return dict(completed_episodes=len(rows) if valid else None,
                groups=summary, stage_basis="episode_end_consumed",
                aggregation_status="COMPLETE_LOG_ROWS" if valid else "UNKNOWN",
                pending_tail=pending)


def _learning(reader, folder):
    path = folder / "learning.jsonl"
    rows = reader.jsonl(path)
    if rows is None:
        return None
    seen = set()
    previous = -1
    for row in rows:
        frame = _integer(row.get("frames"))
        if frame is None or frame in seen or frame <= previous:
            reader.issue("error", "LEARNING_POINT_IDENTITY", path,
                         "Missing or repeated decision frame; learning series unavailable.")
            return None
        seen.add(frame)
        previous = frame
    # Preserve elapsed_s as recorded: it may restart at a process resume.
    return rows


def _case(reader, path, outcome, *, study_sha, arm, frame, suite, source, reset,
          checkpoint_hash, origin):
    expected_time = reset.get("source_time_s")
    if (outcome.get("checkpoint_frames") != frame
            or outcome.get("checkpoint_sha256") != checkpoint_hash
            or not isinstance(checkpoint_hash, str) or not _SHA256.fullmatch(checkpoint_hash)
            or outcome.get("suite") != suite or outcome.get("source_id") != source
            or outcome.get("source_time_s") != expected_time
            or outcome.get("reset_id") != reset.get("reset_id")
            or outcome.get("on_policy_sampled_actions") is not False
            or outcome.get("training_batch_eligible") is not False
            or outcome.get("evidence_kind") != "NATIVE_FROZEN_CHECKPOINT_DEVELOPMENT"):
        reader.issue("error", "EVALUATION_CASE_IDENTITY", path,
                     f"Saved {suite}/{source} does not match its checkpoint, reset, or fixed-evaluation identity.")
        return None
    contact = _dict(outcome.get("contact"))
    recovery = _dict(outcome.get("recovery"))
    first_touch = _dict(contact.get("first_touch"))
    first_failure = _dict(outcome.get("first_failure"))
    recontact = _dict(outcome.get("recontact"))
    loaded = _integer(outcome.get("body_loaded_points"))
    qualified = _boolean(contact.get("qualified"))
    recovered = _pass(recovery.get("recovery"))
    case_id = f"{study_sha}/{arm}/{frame}/{suite}/{source}"
    return dict(id=case_id, case_id=case_id, arm=arm, checkpoint=frame, suite=suite,
        source_id=source, source_time_s=expected_time, reset_id=reset.get("reset_id"),
        evaluation_kind="fixed_development", heldout=False,
        checkpoint_sha256=checkpoint_hash, checkpoint_identity="RECORDED_NOT_REHASHED",
        path=reader.path(path), record_origin=origin, identity_status="SAVED_IDENTITIES_MATCH",
        qualified=qualified, contact_reason=contact.get("reason"),
        scorer_sha256=contact.get("contract_sha256"),
        first_touch_time_s=_number(first_touch.get("interval_end_s")),
        first_touch_tick=_integer(first_touch.get("tick")),
        first_touch_groups=first_touch.get("groups"),
        recovery=recovery.get("recovery"), recovered=recovered,
        recovery_reason=recovery.get("reason"),
        qualified_then_recovered=(qualified and recovered) if qualified is not None and recovered is not None else None,
        trailing_clear_stable_s=_number(recovery.get("trailing_clear_stable_s")),
        clean_full_task=_pass(outcome.get("safe_full_task")),
        safe_full_task=outcome.get("safe_full_task"),
        complete_horizon=_boolean(outcome.get("complete_horizon")),
        body_loaded_points=loaded, body_loaded=(loaded > 0) if loaded is not None else None,
        body_signed_points=_integer(outcome.get("body_signed_points")),
        hard_failure=outcome.get("hard_failure"),
        has_hard_failure=(outcome["hard_failure"] is not None) if "hard_failure" in outcome else None,
        first_failure=first_failure or None,
        first_failure_elapsed_s=_number(first_failure.get("elapsed_s")),
        signed_recontact=_boolean(recontact.get("signed_recontact")),
        loaded_recontact=_boolean(recontact.get("loaded_recontact")),
        touch_control=outcome.get("touch_control"),
        physics_steps=_integer(outcome.get("physics_steps")),
        actor_requests=_integer(outcome.get("actor_requests")),
        official_impact_score=outcome.get("official_impact_score", "NOT_EVALUATED"),
        replay=None, replay_sha256=None, replay_label=None)


def _evaluations(reader, folder, *, project_root, study_sha, arm, specification, bank):
    sources = specification.get("evaluation_sources")
    frames = specification.get("checkpoints")
    times = specification.get("evaluation_source_times_s")
    if not (isinstance(sources, list) and 0 < len(sources) <= 1024
            and all(isinstance(x, str) and Path(x).name == x and x not in (".", "..") for x in sources)
            and len(set(sources)) == len(sources) and isinstance(frames, list)
            and 0 < len(frames) <= 64
            and all(_integer(x) is not None for x in frames) and len(set(frames)) == len(frames)
            and times == [0.0, 0.595]):
        reader.issue("error", "UNSUPPORTED_EVALUATION_MANIFEST", folder,
                     "Expected an explicit paired normal/late Native development manifest.")
        return [], []
    resets = {}
    bank_rows = bank.get("rows")
    if not isinstance(bank_rows, list):
        reader.issue("error", "INCOMPLETE_RESET_BANK", folder / "reset-bank.json", "Expected saved reset rows.")
        return [], []
    for row in bank_rows:
        if isinstance(row, dict) and row.get("source_id") in sources and row.get("source_time_s") in times:
            key = ("normal" if row["source_time_s"] == 0 else "late", row["source_id"])
            if key in resets:
                reader.issue("error", "DUPLICATE_RESET", folder / "reset-bank.json", "Evaluation reset identity is ambiguous.")
                return [], []
            resets[key] = row
    if len(resets) != 2 * len(sources):
        reader.issue("error", "INCOMPLETE_RESET_BANK", folder / "reset-bank.json", "Fixed evaluation reset identities are incomplete.")
        return [], []
    all_cases, summaries = [], []
    for frame in frames:
        report_path = folder / f"eval-{frame:06d}.json"
        report = reader.json(report_path)
        expected_checkpoint = folder / "checkpoints" / f"checkpoint-{frame:06d}.pt"
        report_valid = True
        if report is not None:
            report_valid = (report.get("frames") == frame
                and report.get("episodes") == len(resets)
                and isinstance(report.get("checkpoint"), str)
                and (project_root / report["checkpoint"]).resolve() == expected_checkpoint.resolve()
                and isinstance(report.get("checkpoint_sha256"), str)
                and bool(_SHA256.fullmatch(report["checkpoint_sha256"]))
                and isinstance(report.get("cases"), dict)
                and set(report["cases"]) == {f"{suite}/{source}" for suite, source in resets}
                and report.get("heldout") is False
                and report.get("independent_source_families") == 1)
            if not report_valid:
                reader.issue("error", "EVALUATION_REPORT_IDENTITY", report_path,
                             "Report frame/checkpoint/case-set/development identity mismatch; excluded from summaries.")
        frame_cases = []
        frame_had_error = not report_valid
        frame_unreadable = False
        if report_valid:
            hashes = set()
            for (suite, source), reset in resets.items():
                path = folder / "evaluation" / f"{frame:06d}" / suite / source / "outcome.json"
                outcome = report["cases"][f"{suite}/{source}"] if report else reader.json(path)
                if outcome is None:
                    if reader.states.get(reader.path(path)) not in ("MISSING", "VALID"):
                        frame_unreadable = True
                    continue
                if not isinstance(outcome, dict):
                    reader.issue("error", "EVALUATION_CASE_FORMAT", path, "Expected an outcome object.")
                    frame_had_error = True
                    continue
                checkpoint_hash = report["checkpoint_sha256"] if report else outcome.get("checkpoint_sha256")
                case = _case(reader, report_path if report else path, outcome,
                    study_sha=study_sha, arm=arm, frame=frame, suite=suite, source=source,
                    reset=reset, checkpoint_hash=checkpoint_hash,
                    origin="evaluation_report" if report else "saved_outcome")
                if case:
                    case["outcome_path"] = reader.path(path)
                    hashes.add(case["checkpoint_sha256"])
                    frame_cases.append(case)
                else:
                    frame_had_error = True
            if len(hashes) > 1:
                reader.issue("error", "CHECKPOINT_HASH_CONFLICT", folder / "evaluation" / f"{frame:06d}",
                             "Saved outcomes at one checkpoint name different weights; all excluded.")
                frame_cases = []
                frame_had_error = True
        all_cases.extend(frame_cases)
        for suite in ("normal", "late"):
            rows = [case for case in frame_cases if case["suite"] == suite]
            report_unreadable = reader.states.get(reader.path(report_path)) not in ("MISSING", "VALID")
            summary_status = ("PARTIAL_INVALID" if rows else "IDENTITY_ERROR") if frame_had_error else (
                "COMPLETE" if len(rows) == len(sources) else
                "PARTIAL_UNREADABLE" if rows and frame_unreadable else "PARTIAL" if rows else
                "UNKNOWN" if report_unreadable or frame_unreadable else "NOT_RECORDED")
            summary = dict(arm=arm, checkpoint=frame, suite=suite,
                evaluation_kind="fixed_development", heldout=False, expected=len(sources),
                evaluated=len(rows) if rows or summary_status == "NOT_RECORDED" else None,
                report_complete=report is not None and report_valid and not frame_had_error and len(frame_cases) == len(resets),
                status=summary_status,
                contact_reasons=dict(Counter(_category(case["contact_reason"]) for case in rows)),
                recovery_reasons=dict(Counter(_category(case["recovery_reason"]) for case in rows)),
                hard_failures=dict(Counter(_category(case["hard_failure"], none="NONE")
                                          if case["has_hard_failure"] is not None else "UNKNOWN" for case in rows)))
            for target, field in (("qualified", "qualified"), ("recovery", "recovered"),
                    ("qualified_then_recovered", "qualified_then_recovered"),
                    ("clean_full_task", "clean_full_task"), ("body_loaded", "body_loaded"),
                    ("hard_failure", "has_hard_failure"), ("signed_recontact", "signed_recontact"),
                    ("loaded_recontact", "loaded_recontact")):
                summary[target] = _count_known(case[field] for case in rows) if rows else None
            summaries.append(summary)
    return all_cases, summaries


def _replay(reader, root, study_sha, cases):
    path = root / "postprocess" / "representative-replay.html"
    receipt_path = root / "postprocess" / "receipt.json"
    receipt = reader.json(receipt_path)
    result = dict(path=None, sha256=None, clips=[], status="NOT_RECORDED")
    if not receipt or not path.is_file():
        return result
    pins = _dict(receipt.get("input_sha256"))
    expected_study = str((root / "study.json").resolve())
    study_links = [value for key, value in pins.items()
                   if str((reader.project_root / key).resolve()) == expected_study]
    if study_links != [study_sha]:
        reader.issue("error", "REPLAY_STUDY_IDENTITY", receipt_path, "Replay receipt does not name this frozen study.")
        result["status"] = "IDENTITY_ERROR"
        return result
    text = reader.text(path, MAX_JSON_BYTES)
    expected_hash = _dict(receipt.get("output_sha256")).get(path.name)
    if text is None or reader.files.get(reader.path(path), {}).get("sha256") != expected_hash:
        reader.issue("error", "REPLAY_CONTENT_IDENTITY", path, "Replay bytes do not match the saved output receipt.")
        result["status"] = "IDENTITY_ERROR"
        return result
    lookup = {case["id"]: case for case in cases}
    clips = receipt.get("clips")
    if not isinstance(clips, list):
        reader.issue("error", "REPLAY_CLIP_FORMAT", receipt_path, "Expected a saved clip list.")
        result["status"] = "IDENTITY_ERROR"
        return result
    for index, clip in enumerate(clips):
        match = re.fullmatch(r"([^/]+) / ([0-9,]+) / (normal|late) ([^/]+)", str(_dict(clip).get("id", "")))
        if not match:
            reader.issue("warning", "UNMAPPED_REPLAY_CLIP", receipt_path, f"Clip {index} has an unknown label format.")
            continue
        arm, frame, suite, source = match.groups()
        case_id = f"{study_sha}/{arm}/{int(frame.replace(',', ''))}/{suite}/{source}"
        if case_id not in lookup:
            reader.issue("warning", "UNMAPPED_REPLAY_CLIP", receipt_path, f"Clip {index} lacks a validated matching evaluation case.")
            continue
        result["clips"].append(dict(index=index, case_id=case_id, label=clip["id"],
            displayed_samples=clip.get("displayed_samples"), recorded_samples=clip.get("recorded_samples")))
        lookup[case_id]["replay"] = dict(path=reader.path(path), index=index)
        lookup[case_id]["replay_sha256"] = expected_hash
        lookup[case_id]["replay_label"] = clip["id"]
    result.update(path=reader.path(path), sha256=expected_hash, status="AVAILABLE")
    return result


def build_snapshot(study_root: Path, project_root: Path) -> dict:
    """Build a JSON-serializable view; all source access is bounded and read-only.

    Absent counters are ``None``. Completed outcomes are separate from charged
    budget and open tails. ``ACTIVE_SAVED_PROGRESS`` does not assert process
    liveness. Evaluation checkpoint hashes are recorded, not rehashed here.
    """
    root, project = Path(study_root).resolve(), Path(project_root).resolve()
    reader = _Reader(project)
    result = dict(schema=SCHEMA, generated_at=datetime.now(timezone.utc).isoformat(),
        study=None, arms={}, cases=[], evaluation_summaries=[], comparison=None,
        replay=dict(path=None, sha256=None, clips=[], status="NOT_RECORDED"), diagnostics=reader.diagnostics)
    study_path = root / "study.json"
    saved = reader.json(study_path, required=True)
    if saved is None:
        return result
    specification = _dict(saved.get("specification"))
    runs = _dict(saved.get("runs"))
    study_sha = reader.files[reader.path(study_path)]["sha256"]
    if not specification.get("study_id") or not runs:
        reader.issue("error", "STUDY_IDENTITY", study_path, "Missing study ID or frozen arm definitions.")
        return result
    profiles = {arm: {key: record.get(key, "disabled" if key == "approach_profile" else None)
                      for key in ("recovery_profile", "approach_profile")}
                for arm, record in runs.items() if isinstance(record, dict)}
    result["study"] = dict(id=specification["study_id"], sha256=study_sha, path=str(root),
        format=saved.get("format"), reward_profiles=profiles,
        pinned_sources_count=len(_dict(saved.get("source_pins"))),
        source_pins=_dict(saved.get("source_pins")),
        source_pin_semantics="RECORDED_FREEZE_NOT_CURRENT_TREE_VALIDATION",
        checkpoints=specification.get("checkpoints"),
        independent_source_families=_dict(specification.get("reset_semantics")).get("source_families"),
        heldout=False, evaluation_action_semantics=specification.get("evaluation_action_semantics"),
        checkpoint_selection=specification.get("checkpoint_selection"))
    for arm, record in runs.items():
        if (not isinstance(record, dict) or not isinstance(arm, str)
                or Path(arm).name != arm or arm in (".", "..")
                or not isinstance(record.get("output"), str)):
            reader.issue("error", "ARM_IDENTITY", study_path, "Invalid frozen arm name or output location.")
            continue
        folder = root / arm
        if (project / record["output"]).resolve() != folder.resolve():
            reader.issue("error", "ARM_OUTPUT_IDENTITY", study_path, f"Arm {arm} points outside its study directory.")
            continue
        freeze = reader.json(folder / "freeze.json", required=True)
        identity_ok = (freeze is not None and freeze.get("study_sha256") == study_sha
                       and freeze.get("run_configuration") == record
                       and freeze.get("source_pins") == saved.get("source_pins"))
        if not identity_ok:
            reader.issue("error", "ARM_FREEZE_IDENTITY", folder / "freeze.json",
                         "Arm freeze is missing or differs from the saved study; its metrics are unavailable.")
            result["arms"][arm] = dict(status="IDENTITY_ERROR", identity_status="MISMATCH",
                last_data_update=reader.latest(folder), ledger=None, budget=None,
                current_stage=None, learning=None, training=None)
            continue
        bank_path = folder / "reset-bank.json"
        bank = reader.json(bank_path, required=True) or {}
        bank_key = specification.get("reset_bank")
        bank_expected_sha = _dict(saved.get("source_pins")).get(bank_key) if isinstance(bank_key, str) else None
        bank_identity_ok = (bank_expected_sha is not None and
            reader.files.get(reader.path(bank_path), {}).get("sha256") == bank_expected_sha)
        if not bank_identity_ok:
            reader.issue("error", "RESET_BANK_IDENTITY", bank_path,
                         "Arm reset bank does not match its frozen source hash; reset/stage-dependent data is unavailable.")
            bank = {}
        sampling = _dict(bank.get("sampling"))
        ledger = reader.json(folder / "ledger.json")
        complete = reader.json(folder / "completed.json")
        started = reader.json(folder / "training-started.json")
        ledger_data = ledger or {}
        counters = {key: _integer(ledger_data.get(key)) for key in
                    ("consumed", "trained", "abandoned", "native_evaluations", "cap", "eval_cap")}
        ledger_ok = ledger is not None and all(value is not None for value in counters.values())
        if ledger is not None and (not ledger_ok or counters["cap"] != record.get("cap")
                or counters["eval_cap"] != record.get("eval_cap")
                or counters["consumed"] > counters["cap"]
                or counters["native_evaluations"] > counters["eval_cap"]
                or counters["trained"] + counters["abandoned"] > counters["consumed"]
                or type(ledger.get("closed")) is not bool):
            reader.issue("error", "LEDGER_IDENTITY", folder / "ledger.json", "Saved ledger counters/caps are inconsistent.")
            ledger_ok = False
        if not ledger_ok:
            counters = {key: None for key in counters}
        learning = _learning(reader, folder)
        training = _training(reader, folder, ledger_data if ledger_ok else {}, sampling)
        evaluation_diagnostic_start = len(reader.diagnostics)
        cases, summaries = _evaluations(reader, folder, project_root=project, study_sha=study_sha,
            arm=arm, specification=specification, bank=bank) if bank_identity_ok else ([], [])
        evaluation_had_errors = (not bank_identity_ok or any(item["level"] == "error"
            for item in reader.diagnostics[evaluation_diagnostic_start:])
            or any(summary["status"] in {"UNKNOWN", "PARTIAL_UNREADABLE"} for summary in summaries))
        result["cases"].extend(cases)
        result["evaluation_summaries"].extend(summaries)
        status = "UNKNOWN"
        if ledger_ok:
            if complete and complete.get("status") == "FINISHED" and ledger.get("closed") is True:
                same = all(complete.get(key) == ledger[key] for key in ("consumed", "trained", "abandoned"))
                same = same and complete.get("new_native_evaluations") == ledger["native_evaluations"]
                if same and ledger["consumed"] == ledger["cap"]:
                    status = "COMPLETED"
                else:
                    reader.issue("error", "COMPLETION_LEDGER_MISMATCH", folder / "completed.json", "Completion receipt and ledger disagree.")
            elif ledger.get("closed"):
                status = "CLOSED_WITHOUT_COMPLETION"
            elif started:
                expected_freeze = reader.files.get(reader.path(folder / "freeze.json"), {}).get("sha256")
                if started.get("freeze_sha256") == expected_freeze:
                    status = "ACTIVE_SAVED_PROGRESS"
                else:
                    reader.issue("error", "STARTED_FREEZE_IDENTITY", folder / "training-started.json", "Started record names another freeze.")
            else:
                status = "OPEN_LEDGER"
        elif reader.states.get(reader.path(folder / "ledger.json")) == "MISSING":
            status = "NOT_STARTED"
        result["arms"][arm] = dict(status=status, identity_status="SAVED_FREEZE_MATCH",
            last_data_update=reader.latest(folder), ledger=ledger if ledger_ok else None,
            budget=dict(training_cap=record.get("cap"), evaluation_cap=record.get("eval_cap"),
                consumed=counters["consumed"], trained=counters["trained"], abandoned=counters["abandoned"],
                evaluations_charged=counters["native_evaluations"],
                evaluations_completed=None if evaluation_had_errors else len(cases)),
            current_stage=_stage(counters["consumed"], sampling), learning=learning,
            training=training)
    comparison_path = root / "comparison.json"
    comparison = reader.json(comparison_path)
    if comparison:
        if comparison.get("study_sha256") == study_sha:
            result["comparison"] = comparison
        else:
            reader.issue("error", "COMPARISON_STUDY_IDENTITY", comparison_path, "Comparison belongs to a different study.")
    result["replay"] = _replay(reader, root, study_sha, result["cases"])
    result["last_data_update"] = reader.latest(root)
    return result
