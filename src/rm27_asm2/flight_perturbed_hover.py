"""Compare two frozen controllers on collision-free hover after a combined offset."""

import argparse
from dataclasses import asdict
from pathlib import Path

import mujoco
import numpy as np

from simpleflight_lab.rm27_legacy import load_legacy_flight

from .asset import digest, read_json, write_result
from .flight import load_profile
from .flight_native import NativeFlight
from .flight_policy import portable_controller_factory
from .flight_suite import PositionController, flight_settings, score


class PerturbedHover:
    """World-frame position, outward velocity and a matching outward lean."""

    def __init__(self, profile, config):
        self.legacy = load_legacy_flight("hover")
        if (self.legacy.policy_dt_s, self.legacy.physics_dt_s) != (profile.policy_dt_s, profile.physics_dt_s):
            raise ValueError("Legacy evaluator and plant timing differ")
        self.settings = flight_settings()
        self.moving = self.settings["moving_reference"]
        self.origin = np.array([0., 0., 1.])
        self.dt = profile.policy_dt_s
        self.steps = round(self.legacy.horizon_s / self.dt)

        names = ["nominal"]
        initial = [np.r_[self.origin, 1., np.zeros(9)]]
        for scale in config["scales"]:
            for axis, direction in enumerate(("x", "y")):
                unit = np.eye(3)[axis]
                rotation_axis = np.cross([0., 0., 1.], unit)
                for sign in (-1, 1):
                    multiplier = sign * scale
                    half_angle = np.deg2rad(multiplier * config["tilt_deg"]) / 2
                    position = self.origin + multiplier * config["position_m"] * unit
                    orientation = np.r_[np.cos(half_angle), np.sin(half_angle) * rotation_axis]
                    velocity = multiplier * config["speed_m_s"] * unit
                    initial.append(np.r_[position, orientation, velocity, np.zeros(3)])
                    names.append(f"{direction}_{sign:+d}_scale{scale}")
        self.names = tuple(names)
        self.groups = ("hover",) * len(names)
        self.initial = np.stack(initial)
        self.target = np.broadcast_to(self.origin, (len(names), 3))
        self.zero = np.zeros_like(self.target)

    def reference(self, _seconds):
        return self.target, self.zero, self.zero


def evaluate(plant, suite, controller, path):
    """Record the same samples and apply the same scorer as the historic suite."""
    plant.reset(suite.initial)
    if plant.metadata["collision_geoms"] != 0:
        raise RuntimeError("Expected a collision-free plant")
    cases = len(suite.names)
    states = np.empty((suite.steps + 1, cases, 13))
    motors = np.empty((suite.steps + 1, cases, 4))
    commands = np.empty((suite.steps, cases, 4))
    saturated = np.empty((suite.steps, cases), dtype=bool)
    states[0], motors[0] = plant.state(), plant.motor_thrust_N
    np.testing.assert_allclose(states[0], suite.initial, atol=1e-12, rtol=0)
    for tick in range(suite.steps):
        commands[tick] = controller(states[tick], tick)
        saturated[tick] = plant.step(commands[tick])
        states[tick + 1], motors[tick + 1] = plant.state(), plant.motor_thrust_N
    reference = np.broadcast_to(suite.target, states.shape[:2] + (3,))
    with path.open("xb") as stream:
        np.savez_compressed(stream, states=states, reference=reference, names=np.asarray(suite.names), dt=suite.dt,
                            ctbr_N_rad_s=commands, mixer_saturated=saturated, motor_thrust_N=motors)
    results = score(suite, states, reference, saturated)
    return {
        "controller": controller.metadata,
        "archive": path.name,
        "archive_sha256": digest(path),
        "pass_count": sum(row["pass"] for row in results.values()),
        "case_count": len(results),
        "cases": results,
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", required=True, type=Path)
    parser.add_argument("--output-dir", required=True, type=Path)
    args = parser.parse_args()
    config = read_json(args.config)
    scales = config["scales"]
    offsets = [config[key] for key in ("position_m", "speed_m_s", "tilt_deg")]
    if (not scales or any(type(scale) is not int or scale < 1 for scale in scales)
            or len(set(scales)) != len(scales) or not all(np.isfinite(x) and x > 0 for x in offsets)):
        parser.error("Provide finite positive offsets and distinct positive integer scales")
    weights = Path(config["weights"])
    if digest(weights) != config["weights_sha256"]:
        raise ValueError(f"Unexpected frozen policy weights: {weights}")

    profile = load_profile()
    suite = PerturbedHover(profile, config)
    plant = NativeFlight(profile, len(suite.names))
    controllers = {
        "pd": PositionController(profile, suite),
        "ver2": portable_controller_factory(weights)(profile, suite),
    }
    args.output_dir.mkdir(parents=True, exist_ok=False)
    result = {
        "profile_sha256": profile.profile_sha256,
        "plant": plant.metadata,
        "mujoco_version": mujoco.__version__,
        "numpy_version": np.__version__,
        "config": config,
        "config_sha256": digest(args.config),
        "runner_sha256": digest(__file__),
        "steps_per_case": suite.steps,
        "policy_dt_s": suite.dt,
        "physics_dt_s": profile.physics_dt_s,
        "settled_gate": asdict(suite.legacy.gate),
        "whole_flight_gate": {
            "reference_to_world": suite.legacy.target_rotation.tolist(),
            "reference_offset_m": suite.legacy.normal_standoff_m,
            "position_low_m": suite.legacy.safety_low.tolist(),
            "position_high_m": suite.legacy.safety_high.tolist(),
            "speed_max_m_s": suite.legacy.safety_max_speed_m_s,
            "body_rate_max_rad_s": suite.legacy.safety_max_body_rate_rad_s,
            "altitude_must_exceed_m": 0.1,
        },
        "initial_motor_thrust_N": profile.hover_motor_thrust_N.tolist(),
        "initial_state_axes": "world XYZ, body-to-world wxyz, world velocity, body FLU rates",
        "observation_source": "MuJoCo simulation truth",
        "case_family": "deterministic synthetic co-aligned offsets around fixed hover",
        "initial_states": dict(zip(suite.names, suite.initial.tolist())),
        "training_transitions": 0,
    }
    result["arms"] = {
        name: evaluate(plant, suite, controller, args.output_dir / f"{name}.npz")
        for name, controller in controllers.items()
    }
    pd, ver2 = (result["arms"][name]["cases"] for name in ("pd", "ver2"))
    result["paired_counts"] = {
        "both_pass": sum(pd[k]["pass"] and ver2[k]["pass"] for k in suite.names),
        "pd_only": sum(pd[k]["pass"] and not ver2[k]["pass"] for k in suite.names),
        "ver2_only": sum(ver2[k]["pass"] and not pd[k]["pass"] for k in suite.names),
        "both_fail": sum(not pd[k]["pass"] and not ver2[k]["pass"] for k in suite.names),
    }
    result["simulated_control_transitions"] = len(controllers) * len(suite.names) * suite.steps
    write_result(args.output_dir / "review.json", result)


if __name__ == "__main__":
    main()
