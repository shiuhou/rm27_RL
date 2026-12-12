"""Compare rotor-thrust proxies on saved, collision-free MuJoCo flight runs."""

import argparse
from pathlib import Path

import numpy as np

from .asset import digest, read_json, write_result
from .flight import allocate_ctbr, load_profile


CONTROLLERS = {"pd": "position_pd_ctbr", "ver2": "frozen_ver2_track"}
FLIGHT_SUMMARY_FIELDS = (
    "backend", "profile_sha256", "plant", "controller", "gate", "moving_gate", "groups", "cases",
)


def estimate_thrust(targets, trim, decay, history):
    """Estimate at each control interval's end using only targets up to that interval."""
    if history is None:
        # The recorded reset establishes trim at the start of each world.
        estimate = np.empty_like(targets)
        previous = trim
        for tick, target in enumerate(targets):
            estimate[tick] = decay * previous + (1 - decay) * target
            previous = estimate[tick]
        return estimate

    # Each finite window starts from trim at its oldest retained sample.
    estimate = np.broadcast_to(trim, targets.shape).copy()
    for age in range(min(history, len(targets))):
        estimate[age:] += (1 - decay) * decay**age * (targets[:len(targets) - age] - trim)
    return estimate


def summarize(error):
    magnitude = np.abs(error)
    return {
        "rmse_N": float(np.sqrt(np.mean(error**2))),
        "p95_abs_N": float(np.percentile(magnitude, 95)),
        "peak_abs_N": float(magnitude.max()),
    }


def analyze(prefix, historical_prefix, expected_controller, profile, windows, tolerance):
    summary_path = prefix.with_suffix(".json")
    archive_path = prefix.with_suffix(".npz")
    summary = read_json(summary_path)
    if (summary["controller"]["name"] != expected_controller
            or summary["profile_sha256"] != profile.profile_sha256
            or summary["plant"]["collision_geoms"] != 0
            or summary["plant"]["motor_integration"] != "MuJoCo filterexact, actearly=false"
            or summary["training_transitions"] != 0):
        raise ValueError(f"Expected a matching non-contact NativeFlight archive: {prefix}")

    historical_summary = historical_prefix.with_suffix(".json")
    historical_archive = historical_prefix.with_suffix(".npz")
    previous_summary = read_json(historical_summary)
    summary_match = {key: summary[key] == previous_summary[key] for key in FLIGHT_SUMMARY_FIELDS}
    with (
        np.load(archive_path, allow_pickle=False) as archive,
        np.load(historical_archive, allow_pickle=False) as previous,
    ):
        arrays_match = {
            key: key in previous.files and archive[key].dtype == previous[key].dtype
            and np.array_equal(archive[key], previous[key])
            for key in archive.files
        }
        keys_match = set(archive.files) == set(previous.files)
        names = archive["names"]
        states = archive["states"]
        commands = archive["ctbr_N_rad_s"]
        motors = archive["motor_thrust_N"]
        saturated = archive["mixer_saturated"]
        dt = float(archive["dt"])

    if commands.ndim != 3 or commands.shape[2] != 4:
        raise ValueError(f"Expected [ticks, worlds, CTBR] in {archive_path}")
    ticks, worlds, _ = commands.shape
    if (ticks != 800 or worlds != 25 or states.shape != (ticks + 1, worlds, 13)
            or motors.shape != (ticks + 1, worlds, 4) or saturated.shape != (ticks, worlds)
            or names.shape != (worlds,) or len(set(names)) != worlds
            or set(names) != set(summary["cases"])
            or dt != profile.policy_dt_s or dt != summary["policy_dt_s"]
            or ticks * worlds != summary["simulated_control_transitions"]
            or not np.isfinite(states).all() or not np.isfinite(motors).all()):
        raise ValueError(f"Invalid free-flight trace layout: {archive_path}")
    trim = profile.hover_motor_thrust_N
    np.testing.assert_allclose(motors[0], np.broadcast_to(trim, (worlds, 4)), atol=tolerance, rtol=0)
    targets, clipped = allocate_ctbr(profile, commands.reshape(-1, 4), states[:-1, :, 10:13].reshape(-1, 3))
    targets = targets.reshape(ticks, worlds, 4)
    np.testing.assert_array_equal(clipped.reshape(ticks, worlds), saturated)
    decay = np.exp(-dt / profile.motor_time_constant_s)
    # data.act at the next decision boundary is the label. Actearly=false
    # means this endpoint is distinct from the force used at the last substep.
    actual = motors[1:]
    estimates = {"last_target": targets, "full_history": estimate_thrust(targets, trim, decay, None)}
    estimates.update({f"history_{length}": estimate_thrust(targets, trim, decay, length) for length in windows})
    errors = {key: value - actual for key, value in estimates.items()}
    return {
        "input_sha256": {path.name: digest(path) for path in (summary_path, archive_path)},
        "historical_sha256": {path.name: digest(path) for path in (historical_summary, historical_archive)},
        "historical_match": {
            "array_names": keys_match,
            "arrays": arrays_match,
            "summary_fields": summary_match,
            "pass": keys_match and all(arrays_match.values()) and all(summary_match.values()),
        },
        "controller": summary["controller"],
        "transitions": ticks * worlds,
        "profile_sha256": profile.profile_sha256,
        "plant": summary["plant"],
        "metrics": {key: summarize(error) for key, error in errors.items()},
        "cases": {
            name: {
                "flight": summary["cases"][name],
                "metrics": {key: summarize(error[:, index]) for key, error in errors.items()},
            }
            for index, name in enumerate(names.tolist())
        },
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", type=Path, required=True)
    parser.add_argument("--run-dir", type=Path, required=True, help="Directory containing both fresh flight runs")
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    if args.output.exists():
        parser.error(f"Output already exists: {args.output}")

    config = read_json(args.config)
    baselines = config["baselines"]
    if not isinstance(baselines, dict) or baselines.keys() != CONTROLLERS.keys():
        parser.error("Expected one historical baseline for each of pd and ver2")
    baselines = {name: Path(path).resolve() for name, path in baselines.items()}
    if len(set(baselines.values())) != len(CONTROLLERS):
        parser.error("Historical baselines must be distinct")
    windows = config["history_controls"]
    tolerance = float(config["max_full_history_abs_error_N"])
    if (not windows or any(type(length) is not int or length < 1 for length in windows)
            or len(set(windows)) != len(windows) or not np.isfinite(tolerance) or tolerance <= 0):
        parser.error("Expected unique positive history lengths and a finite positive tolerance")
    profile = load_profile()
    arms = {}
    for name, controller in CONTROLLERS.items():
        prefix = (args.run_dir / f"mujoco-{name}").resolve()
        if prefix in baselines.values():
            parser.error("Fresh runs and historical baselines must have different prefixes")
        arms[name] = analyze(prefix, baselines[name], controller, profile, windows, tolerance)
    baseline_pass = all(arm["historical_match"]["pass"] for arm in arms.values())
    model_pass = all(arm["metrics"]["full_history"]["peak_abs_N"] <= tolerance for arm in arms.values())
    write_result(args.output, {
        "format": 1,
        "config": config,
        "config_sha256": digest(args.config),
        "analyzer_sha256": digest(__file__),
        "numpy_version": np.__version__,
        "control_dt_s": profile.policy_dt_s,
        "motor_time_constant_s": profile.motor_time_constant_s,
        "historical_baseline_parity_pass": baseline_pass,
        "full_history_model_parity_pass": model_pass,
        "arms": arms,
    })
    return 0 if baseline_pass and model_pass else 2


if __name__ == "__main__":
    raise SystemExit(main())
