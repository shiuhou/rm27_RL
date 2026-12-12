"""Offline physical reset states for one development-only full-task PPO pilot.

Successful witness suffixes establish source feasibility, not Fixed A labels or
teacher actions. Every row starts a new RL authority episode with cold memory;
the complete physical branch, command predecessor and source clock are retained.
"""
from __future__ import annotations

import argparse
import copy
import hashlib
import json
from pathlib import Path

import numpy as np

from .asset import ROOT, digest
from .contact_task import load_contact_spec
from .entry_feasibility import state_metrics
from .flight import load_profile

BASE = Path(".agents/runs/n1-r9-normal-entry/derived-entry")
TIMES = (0., .10, .20, .30, .40, .50, .55, .575, .595)
SOURCE_IDS = ("nominal", "distance_minus", "distance_plus", "height_minus", "height_plus", "speed_minus", "speed_plus")
FAMILY = "single-synthetic-normal-entry-family"
SCHEMA = "rm27.full_task_physical_reset_bank/1"
FRAME_CAP = 98304
STAGE_FRAMES = 32768
RUN = ROOT / ".agents/runs/n1-r9-normal-entry/full-task-pilot-v1"


def _finite(arrays, name, shape):
    if name not in arrays:
        raise ValueError("Missing physical archive field: " + name)
    value = np.asarray(arrays[name])
    if value.shape != shape or value.dtype.kind not in "fi" or not np.isfinite(value).all():
        raise ValueError("Corrupt physical archive field: " + name)
    return value


def _source_rows(source_id, initial, arrays, contacts, outcome, provenance, *, profile, spec):
    """Validate the actual saved branch; never evolve dynamics or infer motors."""
    if (initial["mask"] != 16383 or initial["tick"] != 0 or initial["dt"] != .0001
            or initial["control_phase"] != "BOUNDARY_BEFORE_NEXT_CTBR_APPLY"
            or initial["model"]["profile_sha256"] != profile.profile_sha256
            or initial["model"]["contract_sha256"] != spec.contract_sha256):
        raise ValueError("Source branch model/mask/clock identity mismatch")
    if (outcome.get("completed") is not True or outcome.get("hard_failure") is not None
            or outcome.get("consumed_steps") != 30000
            or outcome.get("contact", {}).get("qualified") is not True
            or outcome.get("contact", {}).get("contract_sha256") != spec.contract_sha256
            or outcome.get("recovery", {}).get("recovery") != "PASS"):
        raise ValueError("Source is not the declared completed qualified-contact/recovery witness")
    time = _finite(arrays, "time_s", (30001,))
    integration = _finite(arrays, "integration_states", (30001, 46))
    states = _finite(arrays, "states", (30001, 13))
    actual = _finite(arrays, "motor_thrust_N", (30001, 4))
    held = _finite(arrays, "motor_targets_N", (30001, 4))
    commands = _finite(arrays, "ctbr_Tpqr", (600, 4))
    command_times = _finite(arrays, "command_apply_time_s", (600,))
    if (not np.allclose(time, np.arange(30001)*.0001, atol=1e-10, rtol=0)
            or not np.allclose(command_times, np.arange(600)*.005, atol=1e-10, rtol=0)
            or not np.array_equal(integration[:, 0], time)
            or not np.array_equal(integration[:, 1:14], states)
            or not np.array_equal(integration[:, 14:18], actual)
            or not np.array_equal(integration[:, 24:28], held)):
        raise ValueError("Recorded physical branches and clock/channels disagree")
    metrics = state_metrics(states, spec)
    for motors in (actual, held):
        if np.any(motors < 0) or np.any(motors > profile.max_rotor_thrust_N):
            raise ValueError("Actual thrust or held targets violate actuator limits")
    if (np.any(commands[:, 0] < .5*profile.hover_thrust_N)
            or np.any(commands[:, 0] > 1.5*profile.hover_thrust_N)
            or np.any(abs(commands[:, 1:]) > 2)):
        raise ValueError("Recorded predecessor commands exceed Direct-CTBR limits")
    flags = {}
    for name in ("signed_contact", "loaded_contact", "designated_loaded_contact"):
        value = np.asarray(arrays.get("metric_" + name))
        if value.shape != (30001,) or value.dtype != np.bool_:
            raise ValueError("Missing recorded contact flags: " + name)
        flags[name] = value
    if not isinstance(contacts, list):
        raise ValueError("Missing ordered source contact reports")
    first_native = outcome["contact"].get("first_touch")
    if (not isinstance(first_native, dict) or type(first_native.get("tick")) is not int
            or first_native["tick"] <= round(max(TIMES)/.0001)):
        raise ValueError("Selected reset times are not before native first contact")
    rows = []
    for source_time in TIMES:
        tick = round(source_time/.0001)
        if tick % 50 or not metrics["inside_airspace"][tick]:
            raise ValueError("Reset is off the control boundary or outside crop")
        if any(flags[name][:tick+1].any() for name in flags):
            raise ValueError("Reset follows an already signed/loaded contact")
        for event in contacts:
            event_tick = event.get("tick")
            if type(event_tick) is not int or not isinstance(event.get("records"), list):
                raise ValueError("Invalid source contact event")
            if event_tick == tick and event["records"]:
                raise ValueError("Reset boundary has a reported contact manifold")
            if event_tick <= tick and any(r.get("distance_m", float("nan")) <= 0
                                        or r.get("normal_force_N", float("nan")) > 0
                                        for r in event["records"]):
                raise ValueError("Reset follows a physical contact in the reports")
        control = tick//50
        predecessor = np.asarray(initial["predecessor_ctbr"], dtype=float) if not control else commands[control-1]
        if predecessor.shape != (4,) or not np.isfinite(predecessor).all():
            raise ValueError("Missing complete predecessor CTBR")
        predecessor_time = float(time[0]) if not control else float(command_times[control-1])
        if predecessor_time > time[tick]:
            raise ValueError("Predecessor command belongs to the future")
        snapshot = copy.deepcopy(initial)
        snapshot.update(integration=integration[tick].tolist(), tick=tick, dt=.0001,
            state13=states[tick].tolist(), actual_motors=actual[tick].tolist(),
            held_targets=held[tick].tolist(), predecessor_ctbr=predecessor.tolist(),
            remaining_horizon_s=3.-source_time, control_phase="BOUNDARY_BEFORE_NEXT_CTBR_APPLY")
        rows.append(dict(reset_id=f"{source_id}/tick-{tick:05d}", source_id=source_id,
            source_family=FAMILY, independent_source_family=False, split="development_only",
            source_time_s=source_time, recorded_time_s=float(time[tick]), source_tick=tick,
            predecessor_apply_time_s=predecessor_time, snapshot=snapshot,
            predecessor_kind="SYNTHETIC_HELD_INITIAL_BOUNDARY" if not control else "RECORDED_APPLIED_CTBR",
            rl_episode_semantics="NEW_AUTHORITY_EPISODE_COLD_GRU_NOT_WITNESS_CONTINUATION",
            recurrent_initialization="ZERO_AT_TRUE_RL_EPISODE_START",
            observation_kind="SIMULATOR_DEVELOPMENT_NOT_ESTIMATED_RUNTIME",
            admission=dict(recorded_contact_free=True, actual_and_held_actuator_limits=True,
                complete46D_channel_consistency=True, control_boundary=True,
                finite_body_clearance="Source collision reports only; not a new distance computation/certificate"),
            source_provenance=copy.deepcopy(provenance)))
    return rows


def build_reset_bank(root=ROOT):
    """Select all fixed63 rows before training outcomes; reads and arithmetic only."""
    root = Path(root)
    profile, spec = load_profile(), load_contact_spec()
    low_path = root / BASE / "low-normal-speed-v1/manifest.json"
    near_path = root / BASE / "entry-neighbors-v1/manifest.json"
    low = json.loads(low_path.read_text())
    near = json.loads(near_path.read_text())
    sources = [("nominal", root / BASE / "low-normal-speed-v1/candidate", low["initial_snapshot"], low_path, low["source_family"])]
    by_id = {entry["id"]: entry for entry in near["cases"]}
    if set(by_id) != set(SOURCE_IDS[1:]):
        raise ValueError("Six fixed source identities changed")
    sources += [(source_id, root / BASE / "entry-neighbors-v1" / source_id / "native",
                 by_id[source_id]["snapshot"], near_path, near["source_family"]) for source_id in SOURCE_IDS[1:]]
    pins = {str(p.relative_to(root)): digest(p) for p in (low_path, near_path)}
    rows = []
    models = []
    for source_id, folder, initial, manifest_path, family in sources:
        files = {name: folder / name for name in ("trajectory.npz", "contacts.json", "outcome.json")}
        hashes = {str(path.relative_to(root)): digest(path) for path in files.values()}
        pins.update(hashes)
        with np.load(files["trajectory.npz"], allow_pickle=False) as archive:
            arrays = {key: archive[key] for key in archive.files}
        provenance = dict(source_kind="OPTIMIZED_PREFIX_PLUS_PD_WITNESS_FEASIBILITY_ONLY",
            source_manifest=str(manifest_path.relative_to(root)), source_manifest_sha256=digest(manifest_path),
            source_trajectory=str(files["trajectory.npz"].relative_to(root)),
            file_sha256=hashes, recorded_source_family=family,
            fixed_a_continuation_label="NOT_ASSIGNED", teacher_actions="NOT_SUPPLIED",
            source_qualified_outcome="Source trajectory evidence only, not a guarantee for the learned Actor")
        rows.extend(_source_rows(source_id, initial, arrays, json.loads(files["contacts.json"].read_text()),
                    json.loads(files["outcome.json"].read_text()), provenance, profile=profile, spec=spec))
        models.append(initial["model"])
    if any(model != models[0] for model in models):
        raise ValueError("Sources disagree on complete native model identity")
    return dict(schema=SCHEMA, study_id="N1-R9-full-task-native-pilot-v1", rows=rows,
        source_pins=pins, implementation_sha256={str(Path(__file__).relative_to(ROOT)): digest(__file__)},
        counts=dict(rows=63, source_trajectories=7, independent_source_families=1, heldout=0,
                    normal_entry_rows=7, later_contact_free_rows=56),
        source_family=FAMILY, data_kind="DEVELOPMENT_PHYSICAL_RESETS_NOT_TEACHER_DATA",
        frame_times_s=list(TIMES), source_ids=list(SOURCE_IDS), physics_dt_s=.0001, control_dt_s=.005,
        horizon="Preserve source remaining horizon3-t; never give arbitrary late states a fresh3s",
        selection_rationale="Cover the full autonomous transition before learned contact, without an unobserved0-to-.5s gap. Fixed before training; no outcome-adaptive expansion.",
        scientific_scope="Seven correlated descendants of one synthetic entry; no navigation envelope or reachability certification",
        sampling=dict(seed=42724, stage_frames=32768, transition_cap=98304,
            stage_time_weights=[{"0.575": .5, "0.595": .5},
                {"0.2": .175, "0.3": .175, "0.4": .175, "0.5": .175, "0.575": .15, "0.595": .15},
                {"0.0": .50, "0.1": .15, "0.2": .10, "0.3": .075, "0.4": .075,
                 "0.5": .025, "0.55": .025, "0.575": .025, "0.595": .025}],
            source_weights="Uniform across seven source trajectories within each selected time",
            adaptation="NONE; stage changes depend only on consumed transition count"))


def verify_source_pins(bank, root=ROOT):
    if bank.get("schema") != SCHEMA:
        raise ValueError("Unknown reset bank schema")
    for relative, expected in bank["source_pins"].items():
        if digest(Path(root) / relative) != expected:
            raise ValueError("Reset source content changed: " + relative)


def write_reset_bank(bank, path=RUN / "reset-bank.json"):
    """Write once; caller owns creating the task output directory."""
    path = Path(path)
    if not path.parent.is_dir():
        raise FileNotFoundError("Parent must create the pilot output directory first")
    with path.open("x") as f:
        json.dump(bank, f, indent=2, allow_nan=False); f.write("\n")


class FixedStageSampler:
    def __init__(self, bank, seed=42724):
        if bank.get("schema") != SCHEMA or len(bank.get("rows", [])) != 63:
            raise ValueError("Expected the fixed63-state reset bank")
        self.bank = copy.deepcopy(bank)
        self.seed = seed
        self.rng = np.random.default_rng(seed)
        self.last_consumed_frames = -1
        payload = json.dumps(self.bank, sort_keys=True, separators=(",", ":"), allow_nan=False).encode()
        self.bank_identity = hashlib.sha256(payload).hexdigest()

    def probabilities(self, consumed_frames):
        if type(consumed_frames) is not int or not 0 <= consumed_frames < FRAME_CAP:
            raise ValueError("Reset selection outside the authorized transition interval")
        stage = consumed_frames // STAGE_FRAMES
        weights = self.bank["sampling"]["stage_time_weights"][stage]
        probability = np.asarray([weights.get(str(row["source_time_s"]), 0.) / 7 for row in self.bank["rows"]])
        if not np.isclose(probability.sum(), 1., atol=1e-14, rtol=0):
            raise ValueError("Invalid fixed reset-stage weights")
        return probability

    def sample(self, consumed_frames):
        probability = self.probabilities(consumed_frames)
        if consumed_frames < self.last_consumed_frames:
            raise ValueError("Consumed transition counter cannot move backward")
        index = int(self.rng.choice(63, p=probability))
        self.last_consumed_frames = consumed_frames
        return copy.deepcopy(self.bank["rows"][index])

    def state_dict(self):
        return copy.deepcopy(dict(schema="rm27.fixed_reset_sampler/1", bank_identity=self.bank_identity,
            seed=self.seed, bit_generator=self.rng.bit_generator.state, last_consumed_frames=self.last_consumed_frames))

    def load_state_dict(self, state):
        if (set(state) != {"schema", "bank_identity", "seed", "bit_generator", "last_consumed_frames"}
                or state["schema"] != "rm27.fixed_reset_sampler/1" or state["bank_identity"] != self.bank_identity
                or state["seed"] != self.seed or type(state["last_consumed_frames"]) is not int
                or not -1 <= state["last_consumed_frames"] < FRAME_CAP):
            raise ValueError("Incompatible sampler restore")
        probe = np.random.default_rng(self.seed)
        probe.bit_generator.state = copy.deepcopy(state["bit_generator"])
        self.rng = probe
        self.last_consumed_frames = state["last_consumed_frames"]


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, default=RUN/"reset-bank.json")
    args = parser.parse_args()
    write_reset_bank(build_reset_bank(), args.output)
