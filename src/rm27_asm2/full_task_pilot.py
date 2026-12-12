"""One preregistered Native recurrent PPO development pilot, no method sweep."""
from __future__ import annotations

import argparse
import copy
from dataclasses import dataclass
import hashlib
import json
from pathlib import Path
import shutil
import time
import traceback

import numpy as np
import torch

from simpleflight_lab.ppo import log_prob
from .asset import ROOT, digest
from .contact_task import load_contact_spec
from .flight import load_profile
from .full_task_resets import FixedStageSampler, verify_source_pins
from .full_task_reward import FullTaskReward, consume_transition, reward_version, VERSION as REWARD_VERSION, WEIGHTS
from .native_full_task import NativeFullTaskEpisode, RecurrentCommandStream
from .recurrent_full_task import RecurrentPPO, Settings, VERSION

OUT = ROOT / ".agents/runs/n1-r9-normal-entry/full-task-pilot-v1"
CAP = 98304
EVAL_CAP = 28
CADENCE = 32768
INITIAL = ROOT / ".agents/runs/n1-r9-normal-entry/native-actor-episode-v1/untrained-initialization.npz"


@dataclass(frozen=True)
class RunConfiguration:
    """Explicit experiment identity; defaults preserve the closed pilot protocol.

    New studies must supply their own output, freeze, preflight and authorization.
    Passing this object never authorizes environment collection by itself.
    """
    output: Path = OUT
    cap: int = CAP
    eval_cap: int = EVAL_CAP
    cadence: int = CADENCE
    seed: int = 42724
    initial: Path = INITIAL
    recovery_profile: str = "baseline"
    evaluation_times: tuple = (0.,)
    reuse_initial_nominal: bool = True
    device: str = "cpu"
    approach_profile: str = "disabled"

    def validate(self):
        reward_version(self.recovery_profile, self.approach_profile)
        if (self.cap != CAP or self.cadence != CADENCE or self.seed != 42724
                or self.recovery_profile not in {"baseline", "reflex_continuous_v1"}
                or self.evaluation_times not in {(0.,), (0., .595)}
                or self.eval_cap < 1 or self.device not in {"cpu", "cuda"}):
            raise ValueError("Unsupported fixed pilot configuration")
        return self


def configuration_record(cfg):
    record = dict(output=str(cfg.output.relative_to(ROOT)), cap=cfg.cap, eval_cap=cfg.eval_cap,
        cadence=cfg.cadence, seed=cfg.seed, initial=str(cfg.initial.relative_to(ROOT)),
        recovery_profile=cfg.recovery_profile, evaluation_times=list(cfg.evaluation_times),
        reuse_initial_nominal=cfg.reuse_initial_nominal, device=cfg.device)
    if cfg.approach_profile != "disabled":
        record["approach_profile"] = cfg.approach_profile
    return record


def read(path):
    return json.loads(Path(path).read_text())


def atomic_json(path, data):
    path = Path(path)
    with path.with_suffix(path.suffix+".tmp").open("w") as f:
        json.dump(data, f, indent=2, allow_nan=False); f.write("\n")
    path.with_suffix(path.suffix+".tmp").replace(path)


def once(path, data):
    path = Path(path); path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("x") as f:
        json.dump(data, f, indent=2, allow_nan=False); f.write("\n")


def weights_hash(module):
    h = hashlib.sha256()
    for name, tensor in module.state_dict().items():
        h.update(name.encode()); h.update(tensor.detach().cpu().numpy().tobytes())
    return h.hexdigest()


class Ledger:
    def __init__(self, path, *, create=False, cap=None, eval_cap=None):
        self.path = Path(path)
        self.cap = CAP if cap is None else cap
        self.eval_cap = EVAL_CAP if eval_cap is None else eval_cap
        if create:
            once(path, dict(consumed=0, trained=0, abandoned=0, native_evaluations=0,
                cap=self.cap, eval_cap=self.eval_cap, evaluation_reservations=[], closed=False))
        self.data = read(path)
        if self.data["cap"] != self.cap or self.data["eval_cap"] != self.eval_cap:
            raise ValueError("Pilot budget identity changed")

    def charge_decision(self):
        if self.data["closed"] or self.data["consumed"] >= self.cap:
            raise RuntimeError("Training decision budget closed/exhausted")
        self.data["consumed"] += 1
        atomic_json(self.path, self.data)

    def charge_evaluation(self, label):
        if self.data["closed"] or self.data["native_evaluations"] >= self.eval_cap:
            raise RuntimeError("Development native budget exhausted")
        self.data["native_evaluations"] += 1
        self.data["evaluation_reservations"].append(label)
        atomic_json(self.path, self.data)

    def trained(self, n):
        self.data["trained"] += n
        atomic_json(self.path, self.data)


def reconcile_resume(ledger, state):
    """Discard an uncommitted suffix once, without refunding sampled decisions."""
    extra = ledger.data["consumed"]-state["consumed"]
    if extra < 0 or state["trained"]+state["abandoned"] != state["consumed"]:
        raise ValueError("Inconsistent checkpoint/monotonic budget")
    ledger.data["abandoned"] = state["abandoned"]+extra
    ledger.data["trained"] = state["trained"]
    atomic_json(ledger.path, ledger.data)


def rollout_size(consumed, *, cap=None, cadence=None):
    cap, cadence = CAP if cap is None else cap, CADENCE if cadence is None else cadence
    if not 0 <= consumed < cap:
        raise ValueError("No remaining training budget")
    next_assessment = (consumed//cadence+1)*cadence
    return min(64, cap-consumed, next_assessment-consumed)


def assemble_rollout(learner, prefix, packets, transitions, rewards):
    """Full anchored history + at most64 fresh sampled decisions, including resets."""
    n, k = len(packets), len(prefix)
    if not 0 < n <= 64 or len(transitions) != n or len(rewards) != n:
        raise ValueError("Incomplete controlled rollout")
    obs = torch.cat((prefix.detach().cpu(), torch.tensor(np.asarray([p["observation"] for p in packets]), dtype=torch.float32)[:, None]), 0)
    total = k+n
    starts = torch.zeros(total, 1, dtype=torch.bool); starts[0] = True
    starts[k:, 0] = torch.tensor([t["episode_start"] for t in transitions])
    valid = torch.ones_like(starts)
    terminal = torch.zeros_like(starts); terminal[k:, 0] = torch.tensor([t["terminated"] for t in transitions])
    truncated = torch.zeros_like(starts); truncated[k:, 0] = torch.tensor([t["truncated"] for t in transitions])
    action = torch.zeros(total, 1, 4)
    action[k:, 0] = torch.tensor(np.asarray([p["raw_action"] for p in packets]), dtype=torch.float32)
    def scalar(values):
        result = torch.zeros(total, 1)
        result[k:, 0] = torch.tensor(values, dtype=torch.float32)
        return result
    batch = learner.prepare_batch(obs, starts, valid, action,
        scalar([p["raw_log_prob"] for p in packets]), scalar([t["value_raw"] for t in transitions]),
        scalar([t["next_value_raw"] for t in transitions]), scalar(rewards), terminal, truncated, burn_in=k)
    with torch.no_grad():
        mean = learner._sequence(learner.actor, batch, torch.tensor([0], device=batch.observations.device))
        recomputed = log_prob(batch.raw_actions[k:], mean, learner.actor.log_std)
        if not torch.allclose(recomputed, batch.old_log_prob[k:], atol=1e-6, rtol=0):
            raise ValueError("Stale Actor hidden state/log-probability in fresh rollout")
    return batch


def create_episode(branch, learner, row, *, sample, episode_id, recovery_profile="baseline",
                   approach_profile="disabled"):
    branch.restore(row["snapshot"])
    p = branch.plant
    cfg = read(ROOT / "configs/rm27_asm2_terminal_pilot.json")
    goal = p.spec.target_center+(-p.spec.patch_face_z_m-cfg["goal_inset_m"])*p.spec.target_normal
    stream = RecurrentCommandStream(learner, goal, hover_thrust_N=p.profile.hover_thrust_N,
        source_id=row["reset_id"], epoch="pilot-source-native-clock",
        predecessor_ctbr=row["snapshot"]["predecessor_ctbr"],
        predecessor_apply_time_s=row["predecessor_apply_time_s"], episode_start_time_s=float(p.data.time),
        sample_actions=sample)
    recovery = read(ROOT / "configs/rm27_asm2_normal_entry.json")["recovery"]
    episode = NativeFullTaskEpisode(p, stream, branch.integration,
        remaining_horizon_s=row["snapshot"]["remaining_horizon_s"], recovery=recovery,
        envelope=read(ROOT / "configs/rm27_asm2_handover.json")["flight_envelope"],
        evidence_kind="NATIVE_FULL_TASK_PPO_TRAINING" if sample else "NATIVE_FROZEN_CHECKPOINT_DEVELOPMENT")
    reward = FullTaskReward(recovery, episode_id=episode_id, recovery_profile=recovery_profile,
                            approach_profile=approach_profile, shaping_gamma=learner.settings.gamma)
    return episode, reward


def settings_record():
    return dict(version=VERSION, reward_version=REWARD_VERSION, reward_weights=WEIGHTS,
        ppo_settings=vars(Settings()), seed=42724, transition_cap=CAP, native_eval_cap=EVAL_CAP,
        checkpoints=[0,32768,65536,98304], selection="FINAL_CHECKPOINT_ONLY_NO_POSTHOC_BEST",
        sampling="Frozen full-physical-state schedule; no teacher actions/phase inputs",
        gate=dict(full_task_final_min=3, require_nominal=True, perturbation_axes_min=2,
            interpretation="Limited development continuation only, one correlated synthetic family; not policy promotion"),
        old_retention="NOT_EVALUATED_BY_THIS28CASE_PILOT; original32/36braking,27/30terminal gates not lowered",
        stop="At98,304decisions or technical/source/nonfinite failure; no automatic extension/method change",
        initialization=dict(path=str(INITIAL.relative_to(ROOT)), sha256=digest(INITIAL),
            kind="Same seeded untrained recurrent initialization as34.23; freshAdam/ValueNorm"),
        resume="Full learner/normalizer/Adam/RNG, monotonic consumed count; fresh valid physical reset; no stale rollout/GAE",
        runtime=dict(image="sha256:9c5b00fb775c65913f78f22eadb56912853c1f9f1c38828e53fb99369e29c49e",
            torch="2.5.1+cu124 CPU", mujoco="3.12.0", python="3.10.15", numpy="1.26.4",
            training_worlds=1, rollout_decisions=64, eval_actions="GAUSSIAN_MEAN_NO_SAMPLING"),
        observations="SIMULATOR_DEVELOPMENT_ONLY_NOT_ESTIMATED_RUNTIME", independent_source_families=1,
        heldout=0, single_seed=True)


def verify_freeze():
    frozen = read(OUT / "freeze.json")
    for p,h in frozen["source_pins"].items():
        if digest(ROOT / p) != h:
            raise ValueError("Frozen implementation/input changed: "+p)
    verify_source_pins(read(OUT/"reset-bank.json"))
    return frozen


def freeze():
    bank = read(OUT/"reset-bank.json"); verify_source_pins(bank)
    baseline = read(OUT/"baseline.json")
    for p,h in baseline["protected_sha256"].items():
        if digest(ROOT/p) != h: raise ValueError("Protected baseline changed: "+p)
    spec = settings_record()
    once(OUT/"experiment.json", spec)
    paths = ["src/rm27_asm2/full_task_pilot.py", "src/rm27_asm2/full_task_resets.py",
        "src/rm27_asm2/full_task_reward.py", "src/rm27_asm2/native_full_task.py", "src/rm27_asm2/recurrent_full_task.py",
        "tests/test_asm2_full_task_pilot.py", "tests/test_asm2_full_task_resets.py", "tests/test_asm2_full_task_reward.py",
        "tests/test_asm2_native_full_task.py", "tests/test_asm2_recurrent_full_task.py",
        "src/rm27_asm2/contact_native.py", "src/rm27_asm2/flight_suite.py",
        "configs/rm27_asm2_terminal_pilot.json", "configs/rm27_asm2_handover.json",
        "configs/rm27_asm2_normal_entry.json",
        ".agents/runs/n1-r9-normal-entry/native-actor-episode-v1/runtime-site/mujoco/libmujoco.so.3.12.0",
        str(INITIAL.relative_to(ROOT)), str((OUT/"reset-bank.json").relative_to(ROOT)),
        str((OUT/"experiment.json").relative_to(ROOT))]
    pins = dict(baseline["protected_sha256"]); pins.update({p:digest(ROOT/p) for p in paths})
    once(OUT/"freeze.json", dict(source_pins=pins, specification=spec, baseline=baseline,
        preflight_required=True, execution_scope="User do it after fixed98,304/28pilot proposal"))


def save_checkpoint(learner, sampler, episode, ledger, tag, *, latest=True, output=None):
    output = OUT if output is None else Path(output)
    cursor = episode.stream.cursor
    state = dict(format="rm27.native_full_task_pilot/1", learner=learner.snapshot(cursor),
        sampler=sampler.state_dict(), consumed=ledger.data["consumed"], trained=ledger.data["trained"],
        abandoned=ledger.data["abandoned"], freeze_sha256=digest(output/"freeze.json"),
        resume_semantics="Fresh valid reset; stored cursor is diagnostic, not live physics restoration")
    path = output/"checkpoints"/(tag+".pt"); path.parent.mkdir(exist_ok=True)
    temp = path.with_suffix(".tmp"); torch.save(state, temp); temp.replace(path)
    if latest and tag != "latest":
        temp = path.parent/"latest.tmp"; torch.save(state, temp); temp.replace(path.parent/"latest.pt")
    return path


def recover_assessment_checkpoint(output, frames, state):
    """Complete an interrupted latest→fixed checkpoint write, without an update."""
    output=Path(output)
    target=output/"checkpoints"/f"checkpoint-{frames:06d}.pt"
    if target.exists():
        return target
    if (state["consumed"] != frames or state["trained"]+state["abandoned"] != frames
            or state["freeze_sha256"] != digest(output/"freeze.json")):
        raise ValueError("Cannot materialize assessment from a different checkpoint boundary")
    temporary=target.with_suffix(".recovery-tmp")
    with (output/"checkpoints/latest.pt").open("rb") as source, temporary.open("xb") as dest:
        shutil.copyfileobj(source,dest)
    temporary.replace(target)
    return target


def recontact_summary(contacts):
    """Separate signed and loaded runs; a gap is a complete free physics tick."""
    def starts(predicate):
        ticks = [event["tick"] for event in contacts if any(predicate(row) for row in event["records"])]
        if ticks != sorted(set(ticks)):
            raise ValueError("Contact events must have unique increasing ticks")
        return [tick for i,tick in enumerate(ticks) if i == 0 or tick > ticks[i-1]+1]
    signed = starts(lambda row: row["distance_m"] <= 0)
    loaded = starts(lambda row: row["normal_force_N"] > 0)
    return dict(signed_run_start_ticks=signed, loaded_run_start_ticks=loaded,
        signed_recontact=len(signed)>1, loaded_recontact=len(loaded)>1,
        semantics="A new run after at least one full tick without the respective contact; not a new success criterion")


def validate_evaluation_report(report, checkpoint, bank, frames, cfg):
    """Reject stale/copied cached reports before they can skip an evaluation."""
    checkpoint = Path(checkpoint)
    checkpoint_hash = digest(checkpoint)
    rows = [r for r in bank["rows"] if r["source_time_s"] in cfg.evaluation_times]
    expected = {(r["source_id"] if len(cfg.evaluation_times)==1 else
        ("normal/" if r["source_time_s"]==0. else "late/")+r["source_id"]):r for r in rows}
    if (len(rows) != 7*len(cfg.evaluation_times) or len(expected) != len(rows)
            or report.get("checkpoint") != str(checkpoint.relative_to(ROOT))
            or report.get("checkpoint_sha256") != checkpoint_hash or report.get("frames") != frames
            or report.get("episodes") != len(rows) or set(report.get("cases",{})) != set(expected)):
        raise ValueError("Cached evaluation checkpoint/frame/scenario identity mismatch")
    normal_success=[]
    for case,row in expected.items():
        outcome=report["cases"][case]
        reused=cfg.reuse_initial_nominal and frames==0 and case=="nominal"
        if reused:
            if (outcome.get("reused_native_record") != ".agents/runs/n1-r9-normal-entry/native-actor-episode-v1"
                    or outcome.get("checkpoint_frames") != 0):
                raise ValueError("Cached historical initial reference identity mismatch")
        elif (outcome.get("checkpoint_sha256") != checkpoint_hash
                or outcome.get("checkpoint_frames") != frames or outcome.get("reset_id") != row["reset_id"]):
            raise ValueError("Cached evaluation case checkpoint/reset identity mismatch")
        if len(cfg.evaluation_times)>1 and (outcome.get("source_id") != row["source_id"]
                or outcome.get("source_time_s") != row["source_time_s"]):
            raise ValueError("Cached evaluation source time/identity mismatch")
        if row["source_time_s"]==0. and outcome.get("safe_full_task")=="PASS":
            normal_success.append(row["source_id"])
    axes={source.split("_")[0] for source in normal_success if source!="nominal"}
    gate=len(normal_success)>=3 and "nominal" in normal_success and len(axes)>=2
    if (report.get("full_task_successes") != len(normal_success)
            or set(report.get("successful_sources",[])) != set(normal_success)
            or report.get("limited_development_gate") != gate):
        raise ValueError("Cached evaluation aggregate disagrees with fixed cases")
    return report


def evaluate(branch, checkpoint, bank, ledger, frames, active, *, configuration=None):
    cfg = (configuration or RunConfiguration(output=OUT)).validate()
    output = cfg.output
    report_path = output/f"eval-{frames:06d}.json"
    if report_path.exists():
        return validate_evaluation_report(read(report_path),checkpoint,bank,frames,cfg)
    rng = torch.get_rng_state().clone()
    cuda_rng = torch.cuda.get_rng_state_all() if cfg.device == "cuda" else None
    backup = None
    if active is not None and not active.finished:
        backup = branch.snapshot(predecessor_ctbr=active.stream.cursor.previous_accepted_ctbr.cpu().numpy()[0],
            remaining_horizon_s=active.end_time-float(branch.plant.data.time))
    cases = {}
    try:
        saved = torch.load(checkpoint, map_location="cpu", weights_only=True)
        evaluation_learner = RecurrentPPO(device=cfg.device); evaluation_learner.restore(saved["learner"])
        evaluation_learner.actor.eval(); evaluation_learner.critic.eval()
        rows = [r for r in bank["rows"] if r["source_time_s"] in cfg.evaluation_times]
        if len(rows) != 7*len(cfg.evaluation_times):
            raise ValueError("Incomplete fixed normal/late evaluation manifest")
        for row in rows:
            suite = "normal" if row["source_time_s"] == 0. else "late"
            case = row["source_id"] if len(cfg.evaluation_times) == 1 else suite+"/"+row["source_id"]
            folder = output/"evaluation"/f"{frames:06d}"/case
            if (folder/"outcome.json").exists():
                saved_outcome = read(folder/"outcome.json")
                if not (cfg.reuse_initial_nominal and frames == 0 and case == "nominal"):
                    if (saved_outcome.get("checkpoint_sha256") != digest(checkpoint)
                            or saved_outcome.get("reset_id") != row["reset_id"]
                            or saved_outcome.get("checkpoint_frames") != frames):
                        raise ValueError("Existing evaluation source/checkpoint identity mismatch")
                cases[case] = saved_outcome; continue
            if cfg.reuse_initial_nominal and frames == 0 and case == "nominal":
                old = ROOT/".agents/runs/n1-r9-normal-entry/native-actor-episode-v1"
                outcome = read(old/"outcome.json")
                outcome.update(reused_native_record=str(old.relative_to(ROOT)), checkpoint_frames=0,
                    reuse_basis="Exact initial Actor weights/source state/observation/CTBR/plant/scorer;34.23mean rollout")
                once(folder/"outcome.json", outcome); cases[case] = outcome; continue
            label = f"{frames:06d}/{case}"
            if label in ledger.data["evaluation_reservations"]:
                raise RuntimeError("Incomplete charged evaluation retained; no automatic replacement: "+label)
            ledger.charge_evaluation(label)
            episode, _ = create_episode(branch, evaluation_learner, row, sample=False, episode_id=label,
                recovery_profile=cfg.recovery_profile, approach_profile=cfg.approach_profile)
            initial = dict(integration=branch.integration().tolist(),
                predecessor_apply_time_s=episode.stream.previous_time,
                remaining_horizon_s=episode.end_time-episode.start_time,
                cold_gru=episode.stream.cursor.control_index == 0,
                reset_id=row["reset_id"], source_time_s=row["source_time_s"])
            if not np.array_equal(initial["integration"], row["snapshot"]["integration"]):
                raise ValueError("Evaluation reset does not exactly restore full physical state")
            for actual,key in ((branch.plant.state(),"state13"),
                (branch.plant.motor_thrust_N,"actual_motors"),(branch.plant.data.ctrl,"held_targets")):
                np.testing.assert_array_equal(actual,row["snapshot"][key])
            if (not initial["cold_gru"] or episode.stream.cursor.history.numel()
                    or episode.stream.cursor.actor_hidden.any() or episode.stream.cursor.critic_hidden.any()
                    or initial["predecessor_apply_time_s"] != row["predecessor_apply_time_s"]
                    or not np.isclose(initial["remaining_horizon_s"],row["snapshot"]["remaining_horizon_s"],atol=1e-12,rtol=0)):
                raise ValueError("Evaluation GRU/predecessor/horizon mismatch")
            once(folder/"initial-state.json", initial)
            error = None
            try:
                episode.collect()
            except Exception as exc:
                error = type(exc).__name__+": "+str(exc)
            finally:
                episode.persist_raw(folder)
            if error:
                once(folder/"technical-failure.json", dict(error=error))
                raise RuntimeError("Native development evaluation technical failure: "+label)
            outcome = episode.assess()
            # Import here to avoid the historical evaluator's import cycle.
            from .late_mean_evaluation import earliest_veto, touch_command_counts
            for packet in episode.requests:
                np.testing.assert_array_equal(packet["raw_action"], packet["mean_action"])
            outcome.update(checkpoint_frames=frames, checkpoint_sha256=digest(checkpoint), reset_id=row["reset_id"],
                source_id=row["source_id"], source_time_s=row["source_time_s"], suite=suite,
                profile_clean_full_task=outcome["safe_full_task"],
                recontact=recontact_summary(episode.contacts),
                first_failure=earliest_veto(episode.start_tick, branch.plant.tick, episode.contacts,
                    outcome, episode.scorer.last_tick),
                touch_control=touch_command_counts(episode.start_tick,
                    None if outcome["contact"]["first_touch"] is None else outcome["contact"]["first_touch"]["tick"],
                    episode.requests, episode.transitions),
                official_impact_score="NOT_EVALUATED", ppo_updates=evaluation_learner.tensor_updates,
                training_batch_eligible=False)
            once(folder/"outcome.json", outcome); cases[case] = outcome
    finally:
        if backup is not None: branch.restore(backup)
        torch.set_rng_state(rng)
        if cuda_rng is not None: torch.cuda.set_rng_state_all(cuda_rng)
    successful = [k for k,v in cases.items() if v["safe_full_task"] == "PASS"]
    normal_successful = [r["source_id"] for r in rows if r["source_time_s"] == 0.
        and cases[r["source_id"] if len(cfg.evaluation_times) == 1 else "normal/"+r["source_id"]]["safe_full_task"] == "PASS"]
    axes = {s.split("_")[0] for s in normal_successful if s != "nominal"}
    result = dict(frames=frames, checkpoint=str(checkpoint.relative_to(ROOT)), checkpoint_sha256=digest(checkpoint),
        episodes=len(rows), cases=cases, full_task_successes=len(normal_successful), successful_sources=normal_successful,
        all_suites_full_task_successes=len(successful),
        perturbation_axes=sorted(axes), independent_source_families=1, heldout=False,
        limited_development_gate=len(normal_successful)>=3 and "nominal" in normal_successful and len(axes)>=2,
        promotion="NOT_ASSESSED_OLD_RETENTION_AND_INDEPENDENT_FAMILIES_NOT_EVALUATED")
    validate_evaluation_report(result,checkpoint,bank,frames,cfg)
    once(report_path, result)
    print("FULL_TASK_EVAL", frames, len(successful), successful, flush=True)
    return result


def run(resume=False, *, configuration=None):
    cfg = (configuration or RunConfiguration(output=OUT)).validate()
    output = cfg.output
    torch.set_num_threads(1)
    if configuration is None:
        verify_freeze()
    else:
        frozen = read(output/"freeze.json")
        if frozen.get("run_configuration") != configuration_record(cfg):
            raise ValueError("Run configuration differs from frozen study")
        for path, expected in frozen["source_pins"].items():
            if digest(ROOT/path) != expected:
                raise ValueError("Frozen source changed: "+path)
        verify_source_pins(read(output/"reset-bank.json"))
    if read(output/"preflight.json")["status"] != "PASS": raise ValueError("Preflight must pass")
    authorization = read(output/"authorization.json")
    if authorization.get("freeze_sha256") != digest(output/"freeze.json"):
        raise ValueError("Authorization must bind the frozen pilot")
    bank = read(output/"reset-bank.json")
    sampler = FixedStageSampler(bank, seed=cfg.seed)
    torch.manual_seed(cfg.seed)
    learner = RecurrentPPO(device=cfg.device)
    if resume:
        ledger = Ledger(output/"ledger.json", cap=cfg.cap, eval_cap=cfg.eval_cap)
        if ledger.data["closed"]:
            raise ValueError("Closed pilot cannot be resumed or reconstructed")
        state = torch.load(output/"checkpoints/latest.pt", map_location="cpu", weights_only=True)
        if state["freeze_sha256"] != digest(output/"freeze.json"): raise ValueError("Resume freeze changed")
        learner.restore(state["learner"]); sampler.load_state_dict(state["sampler"])
        reconcile_resume(ledger, state)
    else:
        once(output/"training-started.json", dict(freeze_sha256=digest(output/"freeze.json"), started_unix_s=time.time()))
        ledger = Ledger(output/"ledger.json", create=True, cap=cfg.cap, eval_cap=cfg.eval_cap)
        with np.load(cfg.initial, allow_pickle=False) as saved:
            learner.actor.load_state_dict({k:torch.from_numpy(saved["actor."+k]) for k in learner.actor.state_dict()})
            learner.critic.load_state_dict({k:torch.from_numpy(saved["critic."+k]) for k in learner.critic.state_dict()})
    from .entry_feasibility import NativeBranch
    attempt_root = output/"attempts"; attempt_root.mkdir(exist_ok=True)
    attempt = attempt_root/f"attempt-{len(list(attempt_root.iterdir())):03d}"
    attempt.mkdir()
    branch = NativeBranch()
    once(attempt/"native-model.json", branch.plant.metadata)
    episode_index = len(list((output/"training-episodes").glob("*"))) if (output/"training-episodes").exists() else 0
    active, reward, row = None, None, None
    reward_records = []
    if ledger.data["consumed"] == 0:
        nominal = next(r for r in bank["rows"] if r["source_id"] == "nominal" and r["source_time_s"] == 0.)
        initial_episode, _ = create_episode(branch, learner, nominal, sample=False, episode_id="initial-checkpoint", recovery_profile=cfg.recovery_profile, approach_profile=cfg.approach_profile)
        checkpoint = output/"checkpoints/checkpoint-000000.pt"
        if not checkpoint.exists():
            checkpoint = save_checkpoint(learner, sampler, initial_episode, ledger, "checkpoint-000000", output=output)
        evaluate(branch, checkpoint, bank, ledger, 0, None, configuration=cfg)
    elif ledger.data["consumed"] % cfg.cadence == 0:
        # A crash after saving an assessment checkpoint cannot skip that suite.
        checkpoint = output/"checkpoints"/f"checkpoint-{ledger.data['consumed']:06d}.pt"
        if not checkpoint.exists():
            checkpoint=recover_assessment_checkpoint(output,ledger.data["consumed"],state)
        evaluate(branch, checkpoint, bank, ledger, ledger.data["consumed"], None, configuration=cfg)
    started = time.perf_counter()
    try:
        with (output/"learning.jsonl").open("a", buffering=1) as learning_log, (output/"episodes.jsonl").open("a", buffering=1) as episode_log:
            while ledger.data["consumed"] < cfg.cap:
                if active is None or active.finished:
                    row = sampler.sample(ledger.data["consumed"])
                    active, reward = create_episode(branch, learner, row, sample=True, episode_id=f"train-{episode_index:06d}", recovery_profile=cfg.recovery_profile, approach_profile=cfg.approach_profile)
                    episode_index += 1
                    reward_records = []
                prefix = active.stream.cursor.history.detach().clone()
                packets, transitions, rewards = [], [], []
                n = rollout_size(ledger.data["consumed"], cap=cfg.cap, cadence=cfg.cadence)
                for _ in range(n):
                    if active.finished:
                        row = sampler.sample(ledger.data["consumed"])
                        active, reward = create_episode(branch, learner, row, sample=True, episode_id=f"train-{episode_index:06d}", recovery_profile=cfg.recovery_profile, approach_profile=cfg.approach_profile)
                        episode_index += 1
                        reward_records = []
                    ledger.charge_decision()
                    block = active.collect(1)
                    if len(block) != 1: raise RuntimeError("A charged Actor decision produced no transition")
                    if active.finished:
                        folder = output/"training-episodes"/reward.episode_id
                        active.persist_raw(folder)
                    r = consume_transition(active, len(active.transitions)-1, reward)
                    reward_records.append(dict(request_index=len(active.requests)-1, **r))
                    t = copy.deepcopy(block[0]); t["reward"] = r["reward"]
                    packet = copy.deepcopy(active.requests[t["request_index"]])
                    packets.append(packet); transitions.append(t); rewards.append(r["reward"])
                    if active.finished:
                        outcome = active.assess()
                        outcome.update(reset_id=row["reset_id"], source_id=row["source_id"], source_time_s=row["source_time_s"],
                            consumed=ledger.data["consumed"], episode_id=reward.episode_id,
                            ppo_updates=learner.tensor_updates, training_batch_eligible=True,
                            reward=reward_version(cfg.recovery_profile, cfg.approach_profile), recovery_profile=cfg.recovery_profile,
                            approach_profile=cfg.approach_profile,
                            reward_totals=reward.totals, total_reward=sum(reward.totals.values()))
                        once(folder/"outcome.json", outcome)
                        once(folder/"rewards.json", reward_records)
                        episode_log.write(json.dumps({k:outcome[k] for k in ("episode_id","reset_id","source_time_s","consumed",
                            "safe_full_task","hard_failure","body_loaded_points","total_reward")}
                            | {"contact_reason":outcome["contact"]["reason"],"recovery":outcome["recovery"]["recovery"]})+"\n")
                batch = assemble_rollout(learner, prefix, packets, transitions, rewards)
                metrics = learner.update(batch)
                if not torch.isfinite(metrics).all(): raise FloatingPointError("Nonfinite pilot loss")
                learner.refresh_cursor(active.stream.cursor)
                ledger.trained(len(packets))
                frames = ledger.data["consumed"]
                checkpoint = save_checkpoint(learner, sampler, active, ledger, "latest", output=output)
                learning_log.write(json.dumps(dict(frames=frames, trained=ledger.data["trained"], updates=learner.tensor_updates,
                    reward_mean=float(np.mean(rewards)), actor_loss=float(metrics[0]), critic_loss=float(metrics[1]),
                    actor_grad=float(metrics[2]), critic_grad=float(metrics[3]), approx_kl=float(metrics[4]),
                    log_std=learner.actor.log_std.detach().cpu().numpy().tolist(), prefix_tokens=len(prefix),
                    completed_episodes=episode_index-int(not active.finished), elapsed_s=time.perf_counter()-started))+"\n")
                if frames % 1024 == 0:
                    print("FULL_TASK_TRAIN", frames, learner.tensor_updates, round(time.perf_counter()-started, 1), flush=True)
                if frames % cfg.cadence == 0 or frames == cfg.cap:
                    checkpoint = save_checkpoint(learner, sampler, active, ledger, f"checkpoint-{frames:06d}", output=output)
                    evaluate(branch, checkpoint, bank, ledger, frames, active, configuration=cfg)
            if active is not None and not active.finished:
                active.persist_raw(output/"final-open-training-episode")
                once(output/"final-open-training-episode/status.json", dict(reason="BUDGET_CUT_NOT_TASK_TERMINATION", pending=True))
                once(output/"final-open-training-episode/rewards.json", reward_records)
    except (Exception, KeyboardInterrupt) as exc:
        once(attempt/"technical-failure.json", dict(error=type(exc).__name__+": "+str(exc),
            traceback=traceback.format_exc(), ledger=ledger.data,
            last_complete_checkpoint="checkpoints/latest.pt", automatic_restart=False))
        if active is not None:
            raw_path = output/"training-episodes"/reward.episode_id
            if not (raw_path/"trajectory.npz").exists():
                active.persist_raw(raw_path)
            if not (raw_path/"rewards.json").exists(): once(raw_path/"rewards.json", reward_records)
        raise
    final = read(output/f"eval-{cfg.cap:06d}.json")
    ledger.data["closed"] = True; atomic_json(ledger.path, ledger.data)
    once(output/"completed.json", dict(status="FINISHED", consumed=ledger.data["consumed"], trained=ledger.data["trained"],
        abandoned=ledger.data["abandoned"], new_native_evaluations=ledger.data["native_evaluations"],
        full_task_final_successes=final["full_task_successes"], successful_sources=final["successful_sources"],
        limited_development_gate=final["limited_development_gate"], promotion="NOT_ASSESSED",
        selected_checkpoint=f"checkpoint-{cfg.cap:06d}.pt", automatic_extension=False))


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("mode", choices=("freeze","run"))
    parser.add_argument("--resume", action="store_true")
    args = parser.parse_args()
    freeze() if args.mode == "freeze" else run(args.resume)


if __name__ == "__main__": main()
