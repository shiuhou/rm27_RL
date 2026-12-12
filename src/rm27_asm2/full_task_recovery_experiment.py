"""Registered paired reward studies using the existing native recurrent pilot.

Preparation/preflight/compare are CPU and saved-data only. ``run`` is the sole
environment launch path and requires a new authorization bound to this freeze.
"""
from __future__ import annotations

import argparse
from dataclasses import asdict
import fcntl
import json
from pathlib import Path
import platform

import numpy as np
import torch

from .asset import ROOT, digest
from . import full_task_pilot as pilot
from .full_task_resets import SOURCE_IDS, verify_source_pins
from .full_task_reward import CONTINUOUS_PARAMETERS, WEIGHTS
from .full_task_approach import PROFILE as APPROACH_PROFILE, PARAMETERS as APPROACH_PARAMETERS
from .recurrent_full_task import HIDDEN, RecurrentCursor, RecurrentPPO, Settings

CONFIG = ROOT / "configs/rm27_asm2_full_task_recovery.json"
IMPLEMENTATION = (
    "src/rm27_asm2/full_task_reward.py", "src/rm27_asm2/full_task_pilot.py",
    "src/rm27_asm2/full_task_recovery_experiment.py", "src/rm27_asm2/recurrent_full_task.py",
    "src/rm27_asm2/native_full_task.py",
)
NATIVE_LIBRARY = ".agents/runs/n1-r9-normal-entry/native-actor-episode-v1/runtime-site/mujoco/libmujoco.so.3.12.0"


def approach_registration(profile):
    """Resolve one registered profile without loading v2 scales for old studies."""
    paths = ["src/rm27_asm2/full_task_approach.py", "src/rm27_asm2/full_task_approach_diagnostics.py"]
    if profile == APPROACH_PROFILE:
        return APPROACH_PARAMETERS, paths
    if profile == "balanced_potential_v2":
        from .full_task_approach_v2 import get_parameters
        return get_parameters(), paths + ["src/rm27_asm2/full_task_approach_v2.py",
            "configs/rm27_asm2_approach_scales_v2.json"]
    raise ValueError("Unregistered approach profile: " + str(profile))


def verify_runtime(spec):
    """Import/version/binary checks only; no MuJoCo model or physics call."""
    import mujoco
    actual = dict(python=platform.python_version(),numpy=np.__version__,
        torch=torch.__version__,mujoco=mujoco.__version__)
    if any(actual[k] != spec["runtime"][k] for k in actual):
        raise ValueError("Execution runtime differs from the tested pinned runtime: "+str(actual))
    loaded = Path(mujoco.__file__).resolve().parent/"libmujoco.so.3.12.0"
    if digest(loaded) != digest(ROOT/NATIVE_LIBRARY):
        raise ValueError("Imported MuJoCo binary differs from pinned native library")
    return actual | dict(mujoco_binary_sha256=digest(loaded),
        image_identity="Launcher pins image; imported versions and binary checked here")


def load_configuration(path=CONFIG):
    spec = pilot.read(path)
    approach = spec.get("schema") == "rm27.full_task_approach_comparison/1"
    profile = spec.get("arms", {}).get("candidate", {}).get("approach_profile")
    parameters = approach_registration(profile)[0] if approach else None
    arms = ({"baseline": {"recovery_profile": "baseline", "approach_profile": "disabled"},
             "candidate": {"recovery_profile": "baseline", "approach_profile": profile}}
            if approach else {"baseline": {"recovery_profile": "baseline"},
                             "candidate": {"recovery_profile": "reflex_continuous_v1"}})
    if (spec.get("schema") not in {"rm27.full_task_recovery_comparison/1", "rm27.full_task_approach_comparison/1"}
            or spec.get("arms") != arms or spec.get("transitions_per_arm") != 98304
            or spec.get("checkpoints") != [0, 32768, 65536, 98304]
            or spec.get("native_evaluations_per_arm") != 56
            or spec.get("evaluation_source_times_s") != [0., .595]
            or spec.get("evaluation_sources") != list(SOURCE_IDS)
            or spec.get("seed") != 42724 or spec.get("ppo") != asdict(Settings())
            or spec.get("replay_rollouts") != 0 or spec.get("device") not in {"cpu", "cuda"}
            or (approach and spec.get("approach_candidate") != parameters)
            or (not approach and (spec.get("recovery_candidate", {}).get("parameters") != CONTINUOUS_PARAMETERS
                or spec.get("recovery_candidate", {}).get("coefficient_per_control") != WEIGHTS["stabilization_excess"]))):
        raise ValueError("Unregistered reward study configuration")
    return spec


def run_configuration(spec, arm, *, output=None, device=None):
    if arm not in spec["arms"]:
        raise ValueError("Unknown paired arm")
    root = ROOT/spec["output"] if output is None else Path(output)
    return pilot.RunConfiguration(output=root/arm, cap=spec["transitions_per_arm"],
        eval_cap=spec["native_evaluations_per_arm"], cadence=spec["checkpoints"][1],
        seed=spec["seed"], initial=ROOT/spec["initialization"],
        recovery_profile=spec["arms"][arm]["recovery_profile"],
        approach_profile=spec["arms"][arm].get("approach_profile", "disabled"),
        evaluation_times=tuple(spec["evaluation_source_times_s"]), reuse_initial_nominal=False,
        device=spec["device"] if device is None else device).validate()


def verify_study(output):
    output = Path(output)
    study = pilot.read(output/"study.json")
    for path, expected in study["source_pins"].items():
        if digest(ROOT/path) != expected:
            raise ValueError("Recovery study frozen source changed: "+path)
    for arm, record in study["runs"].items():
        folder = output/arm
        frozen = pilot.read(folder/"freeze.json")
        if (frozen["study_sha256"] != digest(output/"study.json")
                or frozen["run_configuration"] != record
                or frozen["source_pins"] != study["source_pins"]):
            raise ValueError("Paired arm freeze identity mismatch")
        bank = pilot.read(folder/"reset-bank.json")
        if bank != pilot.read(ROOT/study["specification"]["reset_bank"]):
            raise ValueError("Arm reset distribution differs from pinned shared bank")
        verify_source_pins(bank)
    return study


def prepare(config=CONFIG, *, output=None, device=None):
    spec = load_configuration(config)
    output = ROOT/spec["output"] if output is None else Path(output).resolve()
    output.relative_to(ROOT)  # This implementation writes only this RL workspace.
    if (output/"study.json").exists() or any((output/a/"freeze.json").exists() for a in spec["arms"]):
        raise FileExistsError("Frozen study already exists; no overwrite or historical relaunch")
    bank = pilot.read(ROOT/spec["reset_bank"]); verify_source_pins(bank)
    historical_freeze=pilot.read(pilot.OUT/"freeze.json")
    if historical_freeze["source_pins"].get(spec["reset_bank"]) != digest(ROOT/spec["reset_bank"]):
        raise ValueError("Reset bank rows/weights differ from the original frozen curriculum")
    if (spec["reset_semantics"]["stage_time_weights"] != bank["sampling"]["stage_time_weights"]
            or spec["reset_semantics"]["source_weights"] != bank["sampling"]["source_weights"]):
        raise ValueError("Disclosed reset sampling differs from the authoritative frozen bank")
    if not pilot.read(pilot.OUT/"ledger.json")["closed"]:
        raise ValueError("Historical pilot must stay closed")
    original = pilot.read(pilot.OUT/"experiment.json")
    if digest(ROOT/spec["initialization"]) != original["initialization"]["sha256"]:
        raise ValueError("Initial Actor/Critic differ from the frozen pilot")
    pins = dict(pilot.read(pilot.OUT/"baseline.json")["protected_sha256"])
    for path, expected in pins.items():
        if digest(ROOT/path) != expected:
            raise ValueError("Protected baseline changed: "+path)
    pins.update(bank["source_pins"])
    for path in ("src/rm27_asm2/contact_native.py","src/rm27_asm2/flight_suite.py"):
        if digest(ROOT/path) != historical_freeze["source_pins"][path]:
            raise ValueError("Original native physics implementation changed: "+path)
        pins[path]=historical_freeze["source_pins"][path]
    paths = [*IMPLEMENTATION, "src/rm27_asm2/full_task_resets.py", "src/rm27_asm2/late_mean_evaluation.py",
        "simpleflight_lab/ppo.py", "configs/rm27_asm2_normal_entry.json",
        "configs/rm27_asm2_terminal_pilot.json", "configs/rm27_asm2_handover.json",
        spec["initialization"], spec["reset_bank"], str(Path(config).resolve().relative_to(ROOT)),
        NATIVE_LIBRARY, "src/rm27_asm2/full_task_recovery_diagnostics.py", "run_asm2_full_task_recovery.sh",
        "tests/test_asm2_full_task_reward.py", "tests/test_asm2_full_task_pilot.py",
        "tests/test_asm2_full_task_recovery_experiment.py", "tests/test_asm2_recurrent_full_task.py",
        "tests/test_asm2_native_full_task.py", "tests/test_asm2_full_task_learning_candidate.py"]
    approach = "approach_candidate" in spec
    if approach:
        from .contact_task import load_contact_spec, PATCH_GROUPS
        contact = load_contact_spec()
        approach_parameters, approach_paths = approach_registration(spec["arms"]["candidate"]["approach_profile"])
        paths += approach_paths
        paths += [str((contact.source/"mujoco"/e["mesh"]).relative_to(ROOT)) for e in contact.entries.values()
                  if e["group"] in PATCH_GROUPS]
    pins.update({p:digest(ROOT/p) for p in paths})
    runs = {arm:pilot.configuration_record(run_configuration(spec, arm, output=output, device=device))
            for arm in spec["arms"]}
    left, right = ({k:v for k,v in runs[a].items() if k != "output"} for a in ("baseline","candidate"))
    differences = sorted(key for key in left.keys() | right.keys() if left.get(key) != right.get(key))
    if differences != (["approach_profile"] if approach else ["recovery_profile"]):
        raise ValueError("More than one learning variable differs")
    study = dict(format="rm27.full_task_recovery_freeze/1", specification=spec,
        runs=runs, source_pins=pins, only_learning_difference=differences,
        reward_weights=WEIGHTS, recovery_parameters=CONTINUOUS_PARAMETERS,
        authorization="NOT_AUTHORIZED", planned_transitions=196608, planned_native_evaluations=112,
        replay_rollouts=0, new_environment_transitions=0, new_physics_steps=0,
        archived_throughput=dict(decisions=98304, elapsed_s=7436.886970385909,
            reference="full-task-pilot-v1/learning.jsonl final row", cpu_hours_per_arm=2.065801936218308,
            cuda_speedup="UNKNOWN_NOT_BENCHMARKED"))
    if approach:
        study["format"] = "rm27.full_task_approach_freeze/1"
        study.pop("recovery_parameters")
        study["approach_parameters"] = approach_parameters
    pilot.once(output/"study.json", study)
    for arm, record in runs.items():
        pilot.once(output/arm/"reset-bank.json", bank)
        pilot.once(output/arm/"freeze.json", dict(study_sha256=digest(output/"study.json"),
            run_configuration=record, source_pins=pins))
    return study


def preflight(output, test_receipt):
    """Verify passed zero-environment tests and exact initialization restoration."""
    output = Path(output)
    study = verify_study(output)
    tests = pilot.read(test_receipt)
    if tests.get("status") != "PASS":
        raise ValueError("CPU/tensor/offline validation receipt must pass")
    required = list(IMPLEMENTATION)
    if "approach_candidate" in study["specification"]:
        required += approach_registration(study["specification"]["arms"]["candidate"]["approach_profile"])[1]
    for path in required:
        if tests.get("implementation_sha256", {}).get(path) != digest(ROOT/path):
            raise ValueError("Validation receipt does not cover current implementation: "+path)
    for key in ("new_environment_transitions", "new_physics_steps", "new_native_rollouts"):
        if tests.get(key) != 0:
            raise ValueError("Preflight requires explicit zero-environment accounting")
    requested = {r["device"] for r in study["runs"].values()}
    validated={d.split(":")[0] for d in tests.get("validated_devices", ["cpu"])}
    if not requested.issubset(validated):
        raise ValueError("Selected execution device was not validated")
    runtime=verify_runtime(study["specification"])
    torch.set_num_threads(1)
    rng = torch.get_rng_state()
    try:
        torch.manual_seed(study["specification"]["seed"])
        learner = RecurrentPPO()
        with np.load(ROOT/study["specification"]["initialization"], allow_pickle=False) as data:
            for name in ("actor", "critic"):
                module = getattr(learner, name)
                module.load_state_dict({k:torch.from_numpy(data[name+"."+k]) for k in module.state_dict()})
                for key, value in module.state_dict().items():
                    np.testing.assert_array_equal(value.numpy(), data[name+"."+key])
        row = pilot.read(ROOT/study["specification"]["reset_bank"])["rows"][0]
        cursor = RecurrentCursor(torch.zeros(1,HIDDEN), torch.zeros(1,HIDDEN),
            torch.tensor([row["snapshot"]["predecessor_ctbr"]], dtype=torch.float32),
            torch.empty(0,1,49), row["reset_id"], "preflight-no-environment",0,0)
        saved = learner.snapshot(cursor)
        restored = RecurrentPPO(); restored_cursor = restored.restore(saved)
        if (pilot.weights_hash(learner.actor) != pilot.weights_hash(restored.actor)
                or pilot.weights_hash(learner.critic) != pilot.weights_hash(restored.critic)
                or restored.actor_opt.state or restored.critic_opt.state
                or restored_cursor.control_index != 0):
            raise ValueError("Full zero-dose learner restore mismatch")
    finally:
        torch.set_rng_state(rng)
    result = dict(status="PASS", readiness="TRAINING_READY_PENDING_NEW_AUTHORIZATION",
        study_sha256=digest(output/"study.json"), validation_receipt=str(Path(test_receipt).resolve().relative_to(ROOT)),
        validation_sha256=digest(test_receipt), full_initial_actor_critic_restore=True,
        fresh_optimizer_and_value_normalizer=True, cold_gru=True,
        actual_environment_execution="NOT_RUN", new_environment_transitions=0,
        new_physics_steps=0, new_native_rollouts=0)
    result["runtime"]=runtime
    pilot.once(output/"preflight.json", result)
    for arm in study["runs"]:
        pilot.once(output/arm/"preflight.json", result)
    return result


def require_authorization(output, study):
    output = Path(output)
    authorization = pilot.read(output/"authorization.json")
    expected = dict(status="APPROVED", study_sha256=digest(output/"study.json"),
        approved_training_transitions_total=196608, approved_training_transitions_per_arm=98304,
        approved_native_evaluations_total=112, approved_native_evaluations_per_arm=56,
        replay_rollouts=0)
    if (any(authorization.get(k) != v for k,v in expected.items())
            or not isinstance(authorization.get("approval_reference"), str)
            or not authorization["approval_reference"].strip()):
        raise ValueError("New explicit196608/112 authorization bound to this study is required")
    preflight = pilot.read(output/"preflight.json")
    if preflight.get("status") != "PASS" or preflight.get("study_sha256") != expected["study_sha256"]:
        raise ValueError("Current study preflight has not passed")
    receipt = ROOT/preflight["validation_receipt"]
    if digest(receipt) != preflight["validation_sha256"]:
        raise ValueError("Validated test receipt changed")
    return authorization


def run(output, arm, *, resume=False):
    output = Path(output)
    study = verify_study(output)
    authorization = require_authorization(output, study)
    verify_runtime(study["specification"])
    if arm not in study["runs"]:
        raise ValueError("Unknown paired arm")
    record = study["runs"][arm]
    cfg = pilot.RunConfiguration(**(record | dict(output=ROOT/record["output"],
        initial=ROOT/record["initial"], evaluation_times=tuple(record["evaluation_times"])))).validate()
    # A process-scoped advisory lock releases automatically even on process death.
    with (output/"execution.lock").open("a+") as lock:
        fcntl.flock(lock.fileno(), fcntl.LOCK_EX | fcntl.LOCK_NB)
        auth_path = cfg.output/"authorization.json"
        arm_auth = dict(freeze_sha256=digest(cfg.output/"freeze.json"),
            study_authorization_sha256=digest(output/"authorization.json"),
            approval_reference=authorization["approval_reference"])
        if auth_path.exists():
            if pilot.read(auth_path) != arm_auth:
                raise ValueError("Existing arm authorization mismatch")
        else:
            pilot.once(auth_path, arm_auth)
        pilot.run(resume=resume, configuration=cfg)


def suite_counts(cases, suite):
    rows = [cases[suite+"/"+source] for source in SOURCE_IDS]
    return dict(evaluated=len(rows), qualified=sum(r["contact"]["qualified"] for r in rows),
        qualified_then_recovered=sum(r["contact"]["qualified"] and r["recovery"]["recovery"] == "PASS" for r in rows),
        clean_full_task=sum(r["safe_full_task"] == "PASS" for r in rows),
        body_loaded=sum(r["body_loaded_points"] > 0 for r in rows),
        signed_recontact=sum(r["recontact"]["signed_recontact"] for r in rows),
        loaded_recontact=sum(r["recontact"]["loaded_recontact"] for r in rows),
        hard_failure=sum(r["hard_failure"] is not None for r in rows))


def compare(output):
    """Read complete fixed-checkpoint evaluations, never launch a replacement."""
    output = Path(output); study = verify_study(output)
    reports = {}
    training_counts = {}
    for arm in study["runs"]:
        ledger = pilot.read(output/arm/"ledger.json")
        if not ledger["closed"] or ledger["consumed"] != 98304:
            raise ValueError("Both bounded arms must be closed before comparison")
        training_counts[arm]={k:ledger[k] for k in ("consumed","trained","abandoned","native_evaluations")}
        record=study["runs"][arm]
        cfg=pilot.RunConfiguration(**(record | dict(output=ROOT/record["output"],initial=ROOT/record["initial"],
            evaluation_times=tuple(record["evaluation_times"])))).validate()
        bank=pilot.read(output/arm/"reset-bank.json")
        reports[arm] = {str(frame):pilot.validate_evaluation_report(pilot.read(output/arm/f"eval-{frame:06d}.json"),
            output/arm/"checkpoints"/f"checkpoint-{frame:06d}.pt",bank,frame,cfg)
            for frame in study["specification"]["checkpoints"]}
    counts, pairs = {}, {}
    for frame in study["specification"]["checkpoints"]:
        key = str(frame); counts[key] = {}; pairs[key] = {}
        for suite in ("normal", "late"):
            counts[key][suite] = {arm:suite_counts(reports[arm][key]["cases"],suite) for arm in reports}
            comparison = dict(added=[], lost=[], common=[], neither=[])
            for source in SOURCE_IDS:
                case = suite+"/"+source
                a,b = [reports[arm][key]["cases"][case]["safe_full_task"] == "PASS" for arm in ("baseline","candidate")]
                comparison["common" if a and b else "lost" if a else "added" if b else "neither"].append(source)
            pairs[key][suite] = comparison
    final = counts["98304"]; earlier = counts["65536"]["normal"]
    a,b = final["normal"]["baseline"],final["normal"]["candidate"]
    la,lb = final["late"]["baseline"],final["late"]["candidate"]
    go = (reports["candidate"]["98304"]["limited_development_gate"]
        and b["clean_full_task"] > a["clean_full_task"]
        and earlier["candidate"]["clean_full_task"] > earlier["baseline"]["clean_full_task"]
        and lb["qualified"] >= la["qualified"] and lb["qualified_then_recovered"] >= la["qualified_then_recovered"]
        and b["qualified"] >= a["qualified"] and b["qualified_then_recovered"] >= a["qualified_then_recovered"]
        and lb["body_loaded"] <= la["body_loaded"] and b["body_loaded"] <= a["body_loaded"]
        and lb["hard_failure"] <= la["hard_failure"] and b["hard_failure"] <= a["hard_failure"])
    matched=all(c["trained"]==98304 and c["abandoned"]==0 for c in training_counts.values())
    result = dict(study_sha256=digest(output/"study.json"), counts=counts, paired_clean_full_tasks=pairs,
        training_counts=training_counts,matched_complete_training=matched,
        decision=("GO_LIMITED_DEVELOPMENT" if go else "NO_GO_RETAIN_BASELINE") if matched
            else "INCONCLUSIVE_INTERRUPTED_TRAINING_NOT_A_MATCHED_UPDATE_BUDGET",
        source_families=1, independent_heldout=0, generalization="NOT_ESTABLISHED",
        official_impact_score="NOT_EVALUATED", automatic_extension=False,
        new_environment_transitions=0, new_physics_steps=0, new_native_rollouts=0)
    pilot.once(output/"comparison.json",result)
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("mode", choices=("prepare","preflight","run","compare"))
    parser.add_argument("--config", type=Path, default=CONFIG)
    parser.add_argument("--output", type=Path)
    parser.add_argument("--device", choices=("cpu","cuda"))
    parser.add_argument("--arm", choices=("baseline","candidate"))
    parser.add_argument("--test-receipt", type=Path)
    parser.add_argument("--resume", action="store_true")
    args = parser.parse_args()
    spec = load_configuration(args.config)
    output = ROOT/spec["output"] if args.output is None else args.output.resolve()
    if args.mode == "prepare":
        result = prepare(args.config, output=output, device=args.device)
    elif args.mode == "preflight":
        if args.test_receipt is None: parser.error("preflight requires --test-receipt")
        result = preflight(output,args.test_receipt)
    elif args.mode == "run":
        if args.arm is None: parser.error("run requires --arm")
        if args.device is not None: parser.error("Device is frozen at prepare; no runtime override")
        run(output,args.arm,resume=args.resume); return
    else:
        result = compare(output)
    print(json.dumps(result, indent=2, allow_nan=False))


if __name__ == "__main__": main()
