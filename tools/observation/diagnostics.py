"""Read-only repository checks, saved-evidence inventory and explicit test suites.

This module uses only the standard library. It never imports research modules,
loads a checkpoint, starts Docker, repairs an environment or steps a simulator.
"""
from __future__ import annotations

import ast
from collections import Counter
import hashlib
import importlib.metadata
import json
import os
from pathlib import Path
import re
import shutil
import subprocess
import sys
from urllib.parse import unquote, urlsplit


SCHEMA = "rm27.observation.diagnostics/1"
SKIP_DIRS = {".git", ".venv", "venv", "env", "native-env", "runtime-site",
             "site-packages", "__pycache__", "node_modules", "cache", ".cache",
             ".pytest_cache", "wandb", "cpu-mujoco"}
METADATA_LIMIT = 4 * 1024 * 1024
CPU_TESTS = ["test_asm2_recurrent_full_task.RecurrentTests"]
ARCHIVE_TESTS = ["test_asm2_full_task_records.FullTaskRecordsTests"]
CUDA_TESTS = ["test_asm2_recurrent_full_task.CudaRecurrentTests"]
ARCHIVE_BASE = ".agents/runs/n1-r9-normal-entry/derived-entry"


def _status(checks):
    values = {row["status"] for row in checks}
    return "FAIL" if "FAIL" in values else "BLOCKED" if "BLOCKED" in values else "PASS"


def _relative(path, root):
    try:
        return str(path.relative_to(root))
    except ValueError:
        return str(path)


def _safe_file(root, path):
    """Reject escapes and symlinks, including a symlinked parent directory."""
    candidate = Path(os.path.abspath(path if path.is_absolute() else root / path))
    if not candidate.is_relative_to(root):
        return None
    cursor = candidate
    while cursor != root:
        if cursor.is_symlink():
            return None
        cursor = cursor.parent
    return candidate


def _json(path):
    if path.stat().st_size > METADATA_LIMIT:
        raise ValueError("metadata exceeds the 4 MiB read limit")
    with path.open(encoding="utf-8") as stream:
        value = json.load(stream)
    if not isinstance(value, dict):
        raise ValueError("expected a JSON object")
    return value


def _hash(path):
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(block)
    return digest.hexdigest()


def _walk(root):
    if not root.is_dir() or root.is_symlink():
        return
    for current, dirs, files in os.walk(root, followlinks=False):
        base = Path(current)
        dirs[:] = sorted(name for name in dirs if name not in SKIP_DIRS
                         and not (base / name).is_symlink()
                         and not (base / name / "pyvenv.cfg").exists())
        for name in sorted(files):
            path = base / name
            if not path.is_symlink() and path.is_file():
                yield path


def _source_files(root):
    """Only maintained source/docs; archives and upstream code are excluded."""
    files = {p for p in root.iterdir() if p.is_file() and not p.is_symlink()}
    for name in ("src", "simpleflight_lab", "tools", "tests", "docker", "configs", ".agents/docs"):
        files.update(_walk(root / name))
    return sorted(p for p in files if p.suffix in {".py", ".sh", ".md"})


def _syntax_checks(root, files):
    checks = []
    python_errors, shell_errors = [], []
    python_count = shell_count = 0
    bash = shutil.which("bash")
    for path in files:
        try:
            if path.suffix == ".py":
                python_count += 1
                ast.parse(path.read_text(encoding="utf-8"), filename=str(path))
            elif path.suffix == ".sh" and bash:
                shell_count += 1
                result = subprocess.run([bash, "-n", str(path)], capture_output=True,
                                        text=True, timeout=5, check=False)
                if result.returncode:
                    shell_errors.append({"path": _relative(path, root), "error": result.stderr.strip()})
        except (OSError, UnicodeError, SyntaxError, subprocess.TimeoutExpired) as exc:
            target = python_errors if path.suffix == ".py" else shell_errors
            target.append({"path": _relative(path, root), "error": str(exc)})
    checks.append(dict(name="python_syntax", status="FAIL" if python_errors else "PASS",
                       files=python_count, errors=python_errors, method="ast.parse; no imports or bytecode"))
    checks.append(dict(name="shell_syntax", status=("BLOCKED" if not bash else "FAIL" if shell_errors else "PASS"),
                       files=shell_count, errors=shell_errors, method="bash -n; no scripts executed"))
    return checks


def _doc_links(root, files):
    missing, skipped = [], 0
    checked = 0
    # Inline Markdown links only. Archive availability is reported separately.
    pattern = re.compile(r"\[[^\]\n]+\]\((<[^>]+>|[^\s)]+)(?:\s+[^)]*)?\)")
    for path in files:
        if path.suffix != ".md":
            continue
        try:
            text = re.sub(r"```.*?```", "", path.read_text(encoding="utf-8"), flags=re.S)
        except (OSError, UnicodeError) as exc:
            missing.append(dict(document=_relative(path, root), error=str(exc)))
            continue
        for match in pattern.finditer(text):
            target = match.group(1).strip("<>")
            parsed = urlsplit(target)
            if parsed.scheme or parsed.netloc or not parsed.path or parsed.path.startswith("/"):
                skipped += 1
                continue
            linked = Path(os.path.abspath(path.parent / unquote(parsed.path)))
            rel = _relative(linked, root)
            if (not linked.is_relative_to(root)
                    or rel.startswith((".agents/runs/", ".agents/plans/", "upstream/", "assets/"))):
                skipped += 1
                continue
            checked += 1
            if _safe_file(root, linked) is None or not linked.exists():
                missing.append(dict(document=_relative(path, root), target=target))
    return dict(name="local_document_links", status="FAIL" if missing else "PASS",
                checked=checked, skipped_external_or_local_archives=skipped, missing=missing,
                scope="Inline maintained-file links only; anchors and historical archives are not checked")


def _pins(root, study_path, study):
    pins = study.get("source_pins")
    if not isinstance(pins, dict) or not pins:
        return dict(name="study_pins", study=str(study_path), status="BLOCKED",
                    detail="No declared source_pins map", declared=0, verified=0, missing=[], mismatched=[], invalid=[])
    missing, mismatched, invalid, unverified = [], [], [], []
    verified = 0
    for relative, expected in sorted(pins.items()):
        if not isinstance(relative, str) or not isinstance(expected, str) or not re.fullmatch(r"[a-fA-F0-9]{64}", expected):
            invalid.append(str(relative))
            continue
        path = _safe_file(root, Path(relative))
        if path is None:
            invalid.append(relative)
        elif not path.is_file():
            missing.append(relative)
        elif path.suffix in {".pt", ".pth", ".ckpt"}:
            # A doctor must not load or silently hash multi-GB model checkpoints.
            unverified.append(relative + " (checkpoint pin requires an explicit artifact audit)")
        elif _hash(path).lower() != expected.lower():
            mismatched.append(relative)
        else:
            verified += 1
    return dict(name="study_pins", study=_relative(study_path, root),
                status="FAIL" if mismatched or invalid else "BLOCKED" if missing or unverified else "PASS",
                declared=len(pins), verified=verified, missing=missing, mismatched=mismatched,
                invalid=invalid, unverified=unverified)


def check_repository(project_root: Path, study_roots: list[Path]) -> dict:
    root = Path(project_root).resolve()
    result = dict(schema=SCHEMA, project_root=str(root), checks=[], protected_paths=[], dependencies={})
    if not root.is_dir():
        return result | dict(status="BLOCKED", checks=[dict(name="repository", status="BLOCKED", detail="Repository does not exist")])
    optional = {}
    for name in ("wandb", "wandb-workspaces", "numpy"):
        try:
            optional[name] = dict(status="AVAILABLE", version=importlib.metadata.version(name))
        except importlib.metadata.PackageNotFoundError:
            optional[name] = dict(status="MISSING", version=None)
    result["dependencies"] = dict(observer=dict(python=sys.version.split()[0], optional=optional), research=[])
    files = _source_files(root)
    result["checks"].extend(_syntax_checks(root, files))
    result["checks"].append(_doc_links(root, files))
    protected = set()
    for selected in study_roots:
        path = _safe_file(root, Path(selected))
        if path is not None and path.is_dir():
            path = path / "study.json"
        try:
            if path is None or _safe_file(root, path) is None:
                raise ValueError("Study path escapes project or traverses a symlink")
            study = _json(path)
            pin_check = _pins(root, path, study)
            result["checks"].append(pin_check)
            protected.update(study.get("source_pins", {}).keys())
            spec = study.get("specification", {})
            result["dependencies"]["research"].append(dict(study=_relative(path, root),
                declared_runtime=spec.get("runtime", {}), validation="METADATA_ONLY_NOT_EXECUTED"))
            required = [spec[key] for key in ("initialization", "reset_bank") if isinstance(spec.get(key), str)]
            missing = [value for value in required if (p := _safe_file(root, Path(value))) is None or not p.is_file()]
            result["checks"].append(dict(name="study_local_inputs", study=_relative(path, root),
                                         status="BLOCKED" if missing else "PASS", missing=missing))
        except FileNotFoundError:
            result["checks"].append(dict(name="study_manifest", study=str(selected), status="BLOCKED", detail="study.json missing"))
        except (OSError, ValueError, TypeError, UnicodeError) as exc:
            result["checks"].append(dict(name="study_manifest", study=str(selected), status="FAIL", detail=str(exc)))
    result["protected_paths"] = sorted(protected)
    result["status"] = _status(result["checks"])
    result["capabilities"] = {"wandb_sync": "AVAILABLE" if optional["wandb"]["status"] == "AVAILABLE" else "BLOCKED",
                              "wandb_report": "AVAILABLE" if optional["wandb-workspaces"]["status"] == "AVAILABLE" else "BLOCKED"}
    return result


def _identity(metadata):
    keys = ("schema", "format", "study_id", "evidence_kind", "controller", "controller_kind",
            "source_kind", "source_id", "source_time_s", "suite", "reset_id", "checkpoint",
            "checkpoint_sha256", "checkpoint_frames", "frames", "on_policy_sampled_actions",
            "policy_sha256", "heldout", "independent_source_families")
    identity = {key: metadata[key] for key in keys if key in metadata and isinstance(metadata[key], (str, int, float, bool, type(None)))}
    evidence = str(metadata.get("evidence_kind", ""))
    explicit = metadata.get("controller_kind", metadata.get("controller"))
    if isinstance(explicit, str):
        controller = explicit
    elif "ACTOR" in evidence.upper() or evidence == "NATIVE_FULL_TASK_PPO_TRAINING" or ("checkpoint_sha256" in metadata and (
            "checkpoint_frames" in metadata or ("checkpoint" in metadata and "frames" in metadata))):
        controller = "ACTOR"
    elif any(word in evidence.upper() for word in ("WITNESS", "PLANNED", "OPTIMIZED_CONTROL")):
        controller = "PLANNED_OR_WITNESS"
    else:
        controller = "UNKNOWN"
    return identity, controller


def index_repository(project_root: Path, roots: list[Path] | None = None) -> dict:
    root = Path(project_root).resolve()
    selected = roots if roots is not None else [root / ".agents/runs", root / "artifacts"]
    result = dict(schema="rm27.observation.index/1", project_root=str(root), roots=[], studies=[], artifacts=[], warnings=[],
                  totals=dict(files=0, logical_bytes=0), byte_accounting="Logical st_size; not allocated disk bytes or reclaimable space",
                  binary_content="NOT_READ_OR_HASHED", excluded_directory_names=sorted(SKIP_DIRS), symlinks="EXCLUDED")
    seen, counts, sizes = set(), Counter(), Counter()
    inventory_complete = True
    metadata_cache = {}
    checkpoint_receipts, study_outputs = {}, []

    def read_metadata(path):
        # A large/old-format receipt must still appear in the capacity index.
        # Cache only the small identity projection, not thousands of full cases.
        if path in metadata_cache:
            return metadata_cache[path]
        try:
            if path.stat().st_size > METADATA_LIMIT:
                value, status = {}, "NOT_READ_SIZE_LIMIT"
            else:
                value = _json(path)
                status = "READ"
            identity, controller = _identity(value)
            if isinstance(identity.get("checkpoint"), str) and isinstance(identity.get("checkpoint_sha256"), str):
                checkpoint = _safe_file(root, Path(identity["checkpoint"]))
                if checkpoint is not None:
                    checkpoint_receipts.setdefault(checkpoint, []).append((path, identity, controller))
            result_value = identity, controller, status
        except (OSError, ValueError, TypeError, UnicodeError) as exc:
            result_value = {}, "UNKNOWN", "UNREADABLE_METADATA"
            result["warnings"].append(dict(path=_relative(path, root), reason=str(exc),
                                           code="UNREADABLE_METADATA"))
        if result_value[2] == "NOT_READ_SIZE_LIMIT":
            result["warnings"].append(dict(path=_relative(path, root), code="NOT_READ_SIZE_LIMIT",
                reason="Metadata exceeds 4 MiB; file size retained, identity not parsed"))
        metadata_cache[path] = result_value
        return result_value

    for selected_root in selected:
        directory = _safe_file(root, Path(selected_root))
        if directory is None or not directory.is_dir():
            result["warnings"].append(dict(path=str(selected_root), reason="MISSING_OUTSIDE_PROJECT_OR_SYMLINK"))
            inventory_complete = False
            continue
        result["roots"].append(_relative(directory, root))
        for path in _walk(directory):
            if path in seen:
                continue
            seen.add(path)
            try:
                size = path.stat().st_size
                result["totals"]["files"] += 1
                result["totals"]["logical_bytes"] += size
                counts[path.suffix or "[no extension]"] += 1
                sizes[path.suffix or "[no extension]"] += size
                metadata = {}
                kind = None
                identity, controller, metadata_status = {}, "UNKNOWN", "NO_IDENTITY_RECEIPT"
                evidence_path = None
                if path.name == "study.json":
                    kind = "study"
                    identity, controller, metadata_status = read_metadata(path)
                    evidence_path = path
                    if metadata_status == "READ":
                        metadata = _json(path)
                        spec = metadata.get("specification", {})
                        result["studies"].append(dict(path=_relative(path, root), study_id=spec.get("study_id", metadata.get("study_id", "UNKNOWN")),
                            arms=list(metadata.get("runs", {})), declared_source_pins=len(metadata.get("source_pins", {})),
                            runtime=spec.get("runtime", {}), metadata_sha256=_hash(path)))
                        for arm, run in metadata.get("runs", {}).items():
                            output = _safe_file(root, Path(run["output"])) if isinstance(run, dict) and isinstance(run.get("output"), str) else None
                            if output is not None:
                                study_outputs.append((output, spec.get("study_id", "UNKNOWN"), arm, path))
                elif path.suffix in {".pt", ".pth", ".ckpt"}:
                    kind = "checkpoint"
                elif path.suffix == ".npz":
                    kind = "saved_arrays"
                elif path.suffix in {".html", ".mp4", ".webm"}:
                    kind = "saved_media"
                elif path.name in {"outcome.json", "manifest.json", "receipt.json", "comparison.json"} or (path.name.startswith("eval-") and path.suffix == ".json"):
                    kind = "saved_metadata"
                    identity, controller, metadata_status = read_metadata(path)
                    evidence_path = path
                if kind is None:
                    continue
                if evidence_path is None and path.suffix not in {".pt", ".pth", ".ckpt"}:
                    sidecar = path.parent / "outcome.json"
                    if _safe_file(root, sidecar) is not None and sidecar.is_file():
                        identity, controller, metadata_status = read_metadata(sidecar)
                        evidence_path = sidecar
                result["artifacts"].append(dict(path=_relative(path, root), kind=kind, logical_bytes=size,
                    controller_kind=controller, identity=identity, metadata_status=metadata_status,
                    identity_source=None if evidence_path is None else _relative(evidence_path, root)))
            except (OSError, ValueError, TypeError, UnicodeError) as exc:
                result["warnings"].append(dict(path=_relative(path, root), reason=str(exc)))
                inventory_complete = False
    result["by_extension"] = {key: dict(files=counts[key], logical_bytes=sizes[key]) for key in sorted(counts)}
    for row in result["artifacts"]:
        path = root / row["path"]
        if row["kind"] == "checkpoint" and path in checkpoint_receipts:
            receipts = checkpoint_receipts[path]
            hashes = {identity["checkpoint_sha256"] for _, identity, _ in receipts}
            if len(hashes) == 1:
                source, identity, controller = receipts[0]
                row.update(identity=identity, controller_kind=controller, metadata_status="READ",
                           identity_source=_relative(source, root), checkpoint_hash_status="RECORDED_NOT_RECOMPUTED")
            else:
                row["metadata_status"] = "CONFLICTING_CHECKPOINT_RECEIPTS"
                result["warnings"].append(dict(path=row["path"], code="CONFLICTING_CHECKPOINT_RECEIPTS",
                                               reason="Saved receipts name different hashes for this checkpoint path"))
        for output, study_id, arm, manifest in study_outputs:
            if path.is_relative_to(output):
                row.update(study_id=study_id, arm=arm, study_identity_source=_relative(manifest, root))
                break
        row["source_kind"] = row["identity"].get("source_kind", row["identity"].get("evidence_kind", "UNKNOWN"))
    result["identity_coverage"] = dict(Counter(row["metadata_status"] for row in result["artifacts"]))
    result["status"] = "PASS" if inventory_complete else "BLOCKED"
    result["status_scope"] = "File inventory only; unknown or unreadable identities remain explicit in metadata_status and warnings"
    return result


def _archive_inputs(root):
    required = ["configs/rm27_asm2_normal_entry.json", "configs/rm27_asm2_contact.json",
                "configs/rm27_asm2_collision.json", ARCHIVE_BASE + "/entry-neighbors-v1/manifest.json"]
    folders = [ARCHIVE_BASE + "/low-normal-speed-v1/candidate", ARCHIVE_BASE + "/recovery-pd-witness/episode"]
    folders += [ARCHIVE_BASE + "/entry-neighbors-v1/" + case + "/native" for case in
                ("distance_minus", "distance_plus", "height_minus", "height_plus", "speed_minus", "speed_plus")]
    required += [folder + "/" + name for folder in folders for name in ("trajectory.npz", "contacts.json", "outcome.json")]
    # Match load_contact_spec/load_inputs prerequisites without importing either.
    for config in ("configs/rm27_asm2_contact.json", "configs/rm27_asm2_collision.json"):
        path = _safe_file(root, Path(config))
        if path is None or not path.is_file():
            continue
        data = _json(path)
        for value in data.values():
            if isinstance(value, dict) and isinstance(value.get("path"), str):
                required.append(value["path"])
        if config.endswith("collision.json"):
            required.extend(data[key] for key in ("candidate_usd", "field_usd") if key in data)
            asset_root = data.get("asset_root", "")
            required.extend(str(Path(asset_root) / name) for name in data.get("pins", {}))
    return sorted(set(required))


TEST_SCRIPT = r'''
import importlib.abc, json, sys, unittest
class NoSimulator(importlib.abc.MetaPathFinder):
    def find_spec(self, fullname, path=None, target=None):
        if fullname.split('.')[0] in {'mujoco','omni','isaacsim','isaacgym','isaaclab','pxr'}:
            raise RuntimeError('Simulation imports forbidden in observation tests: '+fullname)
sys.meta_path.insert(0, NoSimulator())
root, names = sys.argv[1], json.loads(sys.argv[2])
sys.path[:0] = [root+'/tests', root+'/src', root]
suite = unittest.defaultTestLoader.loadTestsFromNames(names)
result = unittest.TextTestRunner(verbosity=2).run(suite)
print('OBSERVATION_TEST_RESULT '+json.dumps({'tests': result.testsRun, 'skipped': len(result.skipped)}))
sys.exit(0 if result.wasSuccessful() and result.testsRun > len(result.skipped) else 1)
'''


def run_suite(project_root: Path, suite: str, python: str, list_only: bool = False) -> dict:
    root = Path(project_root).resolve()
    if suite not in {"tools", "cpu", "archive", "cuda"}:
        raise ValueError("Choose tools, cpu, archive or cuda; broad discovery is not supported")
    if suite == "tools":
        names = [p.stem for p in sorted((root / "tests").glob("test_observation_*.py")) if not p.is_symlink()]
    else:
        names = list({"cpu": CPU_TESTS, "archive": ARCHIVE_TESTS, "cuda": CUDA_TESTS}[suite])
    preconditions = []
    for name in names:
        path = _safe_file(root, root / "tests" / (name.split(".")[0] + ".py"))
        preconditions.append(dict(name=name, status="PASS" if path is not None and path.is_file() else "BLOCKED"))
    if not names:
        preconditions.append(dict(name="test_selection", status="BLOCKED", detail="No observation tests found"))
    if suite == "archive":
        try:
            required = _archive_inputs(root)
            missing = [name for name in required if (p := _safe_file(root, Path(name))) is None or not p.is_file()]
            preconditions.append(dict(name="archive_inputs", status="BLOCKED" if missing else "PASS", missing=missing))
        except (OSError, ValueError, TypeError) as exc:
            preconditions.append(dict(name="archive_inputs", status="BLOCKED", detail=str(exc)))
    if suite == "cuda":
        preconditions.append(dict(name="cuda_opt_in", status="PASS" if os.environ.get("RM27_CUDA_TENSOR_TEST") == "1" else "BLOCKED",
                                  detail="Requires RM27_CUDA_TENSOR_TEST=1 and a separately provisioned CUDA Python; no Docker is launched"))
    command = [str(python), "-B", "-c", TEST_SCRIPT, str(root), json.dumps(names)]
    result = dict(schema=SCHEMA, suite=suite, tests=names, preconditions=preconditions,
                  command=command, status="NOT_RUN", returncode=None, output="")
    if list_only:
        result["ready"] = _status(preconditions)
        return result
    if _status(preconditions) != "PASS":
        return result | dict(status="BLOCKED")
    env = dict(os.environ, PYTHONDONTWRITEBYTECODE="1", OMP_NUM_THREADS="1", OPENBLAS_NUM_THREADS="1")
    env["PYTHONPATH"] = os.pathsep.join((str(root / "src"), str(root)))
    if suite != "cuda":
        env.pop("RM27_CUDA_TENSOR_TEST", None)
        env["CUDA_VISIBLE_DEVICES"] = ""
    dependencies = ["numpy", "torch"] if suite in {"cpu", "cuda"} else ["numpy"] if suite == "archive" else []
    try:
        probe_code = "import importlib.util,json; print(json.dumps([n for n in " + repr(dependencies) + " if importlib.util.find_spec(n) is None]))"
        probe = subprocess.run([str(python), "-B", "-c", probe_code], cwd=root, env=env,
                               capture_output=True, text=True, timeout=15, check=False)
        if probe.returncode or json.loads(probe.stdout):
            return result | dict(status="BLOCKED", output="Chosen interpreter lacks suite dependencies: " + probe.stdout.strip() + probe.stderr.strip())
        if suite == "cuda":
            probe = subprocess.run([str(python), "-B", "-c", "import torch; raise SystemExit(0 if torch.cuda.is_available() else 1)"],
                                   cwd=root, env=env, capture_output=True, text=True, timeout=15, check=False)
            if probe.returncode:
                return result | dict(status="BLOCKED", output="CUDA unavailable in chosen interpreter")
        completed = subprocess.run(command, cwd=root, env=env, capture_output=True, text=True, timeout=60, check=False)
        output = completed.stdout + completed.stderr
        status = "PASS" if completed.returncode == 0 else "FAIL"
        if completed.returncode and ("ModuleNotFoundError:" in output or "FileNotFoundError:" in output):
            status = "BLOCKED"
        return result | dict(status=status, returncode=completed.returncode, output=output)
    except (OSError, subprocess.TimeoutExpired, ValueError) as exc:
        return result | dict(status="BLOCKED", output=str(exc))
