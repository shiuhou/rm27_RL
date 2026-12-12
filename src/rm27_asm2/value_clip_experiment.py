"""Bounded native experiment reusing the frozen collector, scorer and ledger.

Only the candidate's Critic clipping coordinates differ. A first-rollout exact
comparison with archived CPU training precedes any optimizer update. Evaluation
uses the existing inference-only loader; variant/config identity lives in the
checkpoint's frozen experiment hash. No archived study is resumed or rewritten.
"""
from __future__ import annotations

import argparse
import copy
import fcntl
import json
from pathlib import Path
import signal
import time
import traceback

import numpy as np
import torch

from .asset import ROOT, digest
from . import full_task_pilot as pilot
from .full_task_resets import FixedStageSampler, verify_source_pins
from .full_task_reward import consume_transition
from .recurrent_value_clip import CollectionValueClipPPO, VARIANT

CONFIG = ROOT / "configs/rm27_asm2_value_clip.json"


def configuration(path=CONFIG):
    spec = pilot.read(path)
    if (spec["variant"] != VARIANT or spec["max_decisions"] != 98304
            or spec["pilot_decisions"] != 2048 or spec["device"] != "cpu"
            or spec["evaluation_checkpoints"] != [0, 2048, 32768, 65536, 98304]):
        raise ValueError("Unregistered candidate configuration")
    cfg = pilot.RunConfiguration(output=ROOT/spec["output"], cap=spec["max_decisions"],
        eval_cap=spec["evaluation_cap"], seed=spec["seed"], device=spec["device"],
        evaluation_times=tuple(spec["evaluation_times"]), reuse_initial_nominal=False)
    return spec, cfg.validate()


def prepare(path=CONFIG):
    spec, cfg = configuration(path)
    output = cfg.output
    output.mkdir(parents=True, exist_ok=True)
    if (output/"freeze.json").exists():
        raise FileExistsError("Candidate already frozen")
    historical = ROOT/spec["historical_baseline"]
    frozen = pilot.read(historical/"freeze.json")
    # Check the actual protected source bytes; do not regenerate old manifests.
    for name, expected in frozen["source_pins"].items():
        if digest(ROOT/name) != expected:
            raise ValueError("Archived comparison source changed: " + name)
    bank = pilot.read(historical/"reset-bank.json")
    verify_source_pins(bank)
    pilot.once(output/"reset-bank.json", bank)
    pins = dict(frozen["source_pins"])
    comparison = historical/"training-episodes/train-000000"
    for p in (path, Path(__file__), ROOT/"src/rm27_asm2/recurrent_value_clip.py",
              ROOT/"tests/test_asm2_value_clip.py", ROOT/"run_asm2_value_clip.sh",
              output/"reset-bank.json", comparison/"actor-commands.npz",
              comparison/"transitions.json", comparison/"rewards.json"):
        pins[str(p.relative_to(ROOT))] = digest(p)
    pilot.once(output/"freeze.json", dict(specification=spec, source_pins=pins,
        run_configuration=pilot.configuration_record(cfg),
        baseline_freeze_sha256=digest(historical/"freeze.json")))
    print("VALUE_CLIP_PREPARED", output, flush=True)


def first_rollout_matches(packets, transitions, rewards, baseline):
    """Archived first episode has at least 64 decisions before its first update."""
    folder = baseline/"training-episodes/train-000000"
    with np.load(folder/"actor-commands.npz", allow_pickle=False) as stored:
        for key in ("observation", "raw_action", "mean_action", "raw_log_prob",
                    "value_raw", "command", "allocated_motor_targets_N"):
            np.testing.assert_array_equal(np.asarray([p[key] for p in packets]), stored[key][:len(packets)],
                                          err_msg="First-rollout mismatch: "+key)
    previous = pilot.read(folder/"transitions.json")[:len(transitions)]
    if len(previous) != len(transitions):
        raise ValueError("Archived first rollout is incomplete")
    for actual, expected in zip(transitions, previous):
        if actual != expected:
            raise ValueError("Initial transition differs from archived CPU baseline")
    np.testing.assert_array_equal(rewards,
        [r["reward"] for r in pilot.read(folder/"rewards.json")[:len(packets)]])
    return dict(status="PASS", decisions=len(packets), exact=True,
        compared="observations, actions, CTBR, allocated motors, values, logp, transitions and rewards",
        baseline=str(baseline.relative_to(ROOT)))


def verify_checkpoint_identity(state, output):
    if state["freeze_sha256"] != digest(output/"freeze.json"):
        raise ValueError("Checkpoint belongs to another variant/configuration")


def validate_resume(state, progress, ledger, output, spec):
    """A comparison cannot silently discard samples or bypass a cost stop."""
    verify_checkpoint_identity(state, output)
    if (state["consumed"] != ledger.data["consumed"]
            or state["trained"] != state["consumed"] or state["abandoned"]
            or progress["frames"] != state["consumed"]):
        raise ValueError("Uncommitted samples: continuation requires a new explicit research decision")
    if state["consumed"] and pilot.read(output/"initial-rollout-comparison.json")["status"] != "PASS":
        raise ValueError("Initial comparison has not passed")
    if progress["training_wall_seconds"] >= spec["max_training_seconds"]:
        raise ValueError("Training time budget exhausted")
    if state["consumed"] >= spec["pilot_decisions"]:
        if not pilot.read(output/"pilot-decision.json")["expand"]:
            raise ValueError("Pilot expansion declined; ordinary resume is not an extension")


def run(path=CONFIG, *, resume=False):
    spec, cfg = configuration(path)
    output = cfg.output
    frozen = pilot.read(output/"freeze.json")
    if frozen["specification"] != spec:
        raise ValueError("Candidate config changed after freeze")
    for name, expected in frozen["source_pins"].items():
        if digest(ROOT/name) != expected:
            raise ValueError("Frozen source changed: "+name)
    from .full_task_recovery_experiment import verify_runtime
    verify_runtime(dict(runtime=pilot.read(ROOT/spec["historical_baseline"]/"freeze.json")
                        .get("specification", {}).get("runtime", {
                            "python": "3.10.15", "numpy": "1.26.4",
                            "torch": "2.5.1+cu124", "mujoco": "3.12.0"})))
    torch.set_num_threads(1)
    torch.manual_seed(cfg.seed)
    learner = CollectionValueClipPPO(device=cfg.device)
    bank = pilot.read(output/"reset-bank.json")
    verify_source_pins(bank)
    sampler = FixedStageSampler(bank, seed=cfg.seed)
    ledger = pilot.Ledger(output/"ledger.json", create=not resume, cap=cfg.cap, eval_cap=cfg.eval_cap)
    episode_index = 0
    prior_elapsed = 0.
    if resume:
        if ledger.data["closed"]:
            raise ValueError("Closed candidate cannot resume")
        state = torch.load(output/"checkpoints/latest.pt", map_location="cpu", weights_only=True)
        progress = pilot.read(output/"progress.json")
        validate_resume(state, progress, ledger, output, spec)
        learner.restore(state["learner"])
        sampler.load_state_dict(state["sampler"])
        episode_index = progress["next_episode_index"]
        prior_elapsed = progress["training_wall_seconds"]
    else:
        with np.load(cfg.initial, allow_pickle=False) as saved:
            for name in ("actor", "critic"):
                module = getattr(learner, name)
                module.load_state_dict({k:torch.from_numpy(saved[name+"."+k]) for k in module.state_dict()})
    from .entry_feasibility import NativeBranch
    branch = NativeBranch()
    if not (output/"native-model.json").exists():
        pilot.once(output/"native-model.json", branch.plant.metadata)
    stopped = False
    def stop_requested(signum, frame):
        nonlocal stopped
        stopped = True  # Finish this batch, save, then release the process.
    signal.signal(signal.SIGTERM, stop_requested)
    signal.signal(signal.SIGINT, stop_requested)
    active = reward = row = None
    reward_records = []
    started = time.perf_counter()
    evaluation_seconds = 0.
    evaluations = set(spec["evaluation_checkpoints"])
    # Initial inference keeps torch RNG and the training sampler unchanged.
    if ledger.data["consumed"] == 0:
        nominal = next(r for r in bank["rows"] if r["source_id"] == "nominal" and r["source_time_s"] == 0.)
        initial, _ = pilot.create_episode(branch, learner, nominal, sample=False, episode_id="initial")
        checkpoint = pilot.save_checkpoint(learner, sampler, initial, ledger, "checkpoint-000000", output=output)
        pilot.evaluate(branch, checkpoint, bank, ledger, 0, None, configuration=cfg)
    elif ledger.data["consumed"] in evaluations:
        checkpoint = pilot.recover_assessment_checkpoint(output, ledger.data["consumed"], state)
        pilot.evaluate(branch, checkpoint, bank, ledger, ledger.data["consumed"], None, configuration=cfg)
    started = time.perf_counter()  # Initial/resume evaluation is excluded from training throughput.
    try:
        with (output/"learning.jsonl").open("a", buffering=1) as learning, (output/"episodes.jsonl").open("a", buffering=1) as episodes:
            while ledger.data["consumed"] < cfg.cap and not stopped:
                if active is None or active.finished:
                    row = sampler.sample(ledger.data["consumed"])
                    active, reward = pilot.create_episode(branch, learner, row, sample=True, episode_id=f"train-{episode_index:06d}")
                    episode_index += 1
                    reward_records = []
                prefix = active.stream.cursor.history.detach().clone()
                packets, transitions, rewards = [], [], []
                for _ in range(pilot.rollout_size(ledger.data["consumed"], cap=cfg.cap, cadence=cfg.cadence)):
                    if active.finished:
                        row = sampler.sample(ledger.data["consumed"])
                        active, reward = pilot.create_episode(branch, learner, row, sample=True, episode_id=f"train-{episode_index:06d}")
                        episode_index += 1
                        reward_records = []
                    ledger.charge_decision()
                    block = active.collect(1)
                    if len(block) != 1:
                        raise RuntimeError("Missing sampled transition")
                    result = consume_transition(active, len(active.transitions)-1, reward)
                    reward_records.append(dict(request_index=len(active.requests)-1, **result))
                    transitions.append(copy.deepcopy(block[0]))
                    packets.append(copy.deepcopy(active.requests[block[0]["request_index"]]))
                    rewards.append(result["reward"])
                    if active.finished:
                        outcome = active.assess()
                        outcome.update(reset_id=row["reset_id"], source_time_s=row["source_time_s"],
                            source_id=row["source_id"], episode_id=reward.episode_id,
                            consumed=ledger.data["consumed"], reward_totals=reward.totals,
                            total_reward=sum(reward.totals.values()))
                        episodes.write(json.dumps(outcome)+"\n")
                        if episode_index <= 8 or episode_index % spec["training_trace_stride"] == 0:
                            folder = output/"training-episodes"/reward.episode_id
                            active.persist_raw(folder)
                            pilot.once(folder/"outcome.json", outcome)
                            pilot.once(folder/"rewards.json", reward_records)
                if ledger.data["consumed"] == 64:
                    pilot.once(output/"initial-rollout-comparison.json",
                        first_rollout_matches(packets, transitions, rewards, ROOT/spec["historical_baseline"]))
                batch = pilot.assemble_rollout(learner, prefix, packets, transitions, rewards)
                metrics = learner.update(batch)
                learner.refresh_cursor(active.stream.cursor)
                ledger.trained(len(packets))
                frames = ledger.data["consumed"]
                elapsed = prior_elapsed+time.perf_counter()-started-evaluation_seconds
                checkpoint = pilot.save_checkpoint(learner, sampler, active, ledger, "latest", output=output)
                progress = dict(frames=frames, next_episode_index=episode_index, training_wall_seconds=elapsed,
                    variant=VARIANT, process_status="RUNNING", **learner.clip_diagnostics)
                pilot.atomic_json(output/"progress.json", progress)
                learning.write(json.dumps(progress | dict(reward_mean=float(np.mean(rewards)),
                    actor_loss=float(metrics[0]), critic_loss=float(metrics[1]), actor_grad=float(metrics[2]),
                    critic_grad=float(metrics[3]), approx_kl=float(metrics[4]),
                    log_std=learner.actor.log_std.detach().cpu().tolist(), prefix_tokens=len(prefix)))+"\n")
                if frames % 1024 == 0:
                    print("VALUE_CLIP_TRAIN", frames, round(elapsed, 1), learner.clip_diagnostics, flush=True)
                if frames == spec["pilot_decisions"]:
                    projected = elapsed/frames*cfg.cap
                    decision = projected <= spec["max_training_seconds"]
                    pilot.once(output/"pilot-decision.json", dict(expand=decision,
                        measured_seconds=elapsed, projected_training_seconds=projected,
                        initial_match=pilot.read(output/"initial-rollout-comparison.json")["status"], finite_updates=True,
                        reasoning="Continue same trajectory/RNG to original curriculum endpoints; pilot does not establish flight benefit"))
                    stopped = stopped or not decision
                if frames in evaluations:
                    checkpoint = pilot.save_checkpoint(learner, sampler, active, ledger, f"checkpoint-{frames:06d}", output=output)
                    assessment_start = time.perf_counter()
                    pilot.evaluate(branch, checkpoint, bank, ledger, frames, active, configuration=cfg)
                    evaluation_seconds += time.perf_counter()-assessment_start
                if elapsed > spec["max_training_seconds"]:
                    stopped = True
            if active is not None and not active.finished:
                folder = output/"open-episodes"/f"consumed-{ledger.data['consumed']:06d}"
                active.persist_raw(folder)
                pilot.once(folder/"rewards.json", reward_records)
    except BaseException as exc:
        pilot.atomic_json(output/"interruption.json", dict(error=str(exc), traceback=traceback.format_exc(),
            consumed=ledger.data["consumed"], trained=ledger.data["trained"], resume="Fresh physical reset; retain learner, RNG, consumed budget"))
        raise
    complete = ledger.data["consumed"] == cfg.cap
    ledger.data["closed"] = complete
    pilot.atomic_json(ledger.path, ledger.data)
    progress.update(process_status="COMPLETED" if complete else "STOPPED_AT_BATCH_BOUNDARY")
    pilot.atomic_json(output/"progress.json", progress)
    if complete:
        pilot.once(output/"completed.json", dict(status="FINISHED", consumed=cfg.cap,
            full_task_successes=pilot.read(output/f"eval-{cfg.cap:06d}.json")["full_task_successes"],
            interpretation="Candidate batch complete; long-running research goal remains incomplete"))


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("mode", choices=("prepare", "run"))
    p.add_argument("--config", type=Path, default=CONFIG)
    p.add_argument("--resume", action="store_true")
    args = p.parse_args()
    _, cfg = configuration(args.config)
    cfg.output.mkdir(parents=True, exist_ok=True)
    with (cfg.output/"execution.lock").open("a") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        prepare(args.config) if args.mode == "prepare" else run(args.config, resume=args.resume)


if __name__ == "__main__":
    main()
