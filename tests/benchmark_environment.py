"""Replay temperature cycles and continuous 50 Hz operation in the Node host pipeline."""
import argparse
from dataclasses import asdict
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile

from run_tests import IMU, ROOT, TESTS, build, pipeline_sources

REFERENCE_REVISION = "32a1d6a45f3e95bae4abb4e0786056368b80b769"


def load_profile(reference):
    source = subprocess.check_output(
        ["git", "-C", str(reference), "show", f"{REFERENCE_REVISION}:benchmarks/topcon/simulation.py"],
        encoding="utf-8",
    )
    # The fixture has no relative imports. Load the pinned profile without requiring
    # the user's reference worktree to be switched to the benchmark revision.
    import types
    module = types.ModuleType("node_benchmark_fixture")
    sys.modules[module.__name__] = module
    exec(compile(source, "simulation.py", "exec"), module.__dict__)
    return module.Profile()


def profile_input(profile):
    fields = (profile.accel_noise_g, profile.gyro_noise_dps, profile.accel_cross_axis,
              profile.accel_lsb_per_g, profile.gyro_lsb_per_dps, profile.vibration_g,
              profile.vibration_hz, profile.jitter_us, *profile.accel_offset_g, *profile.accel_gain,
              *profile.gyro_bias_dps, *profile.gyro_drift_dps_per_s, *profile.accel_temp_g_per_c,
              *profile.gyro_temp_dps_per_c)
    return " ".join(map(str, fields)) + "\n"


def compare(options, profile, output, build_root):
    variants = {"current": (IMU, [], [])}
    if options.before_repo:
        variants = {"before": (options.before_repo.resolve() / "Node/src/Imu", ["-DNODE_ENV_LEGACY"], []),
                    **variants}
    if options.simulate_compensation:
        variants["fixture_compensated"] = (IMU, [], ["--fixture-compensation"])
    runs = {}
    compiled = {}
    for name, (imu, flags, args) in variants.items():
        if imu not in compiled:
            runner = TESTS / "benchmark_environment.cpp"
            compiled[imu] = build(options.cxx, build_root, name,
                                  [*flags, runner, imu / "BaselineCapture.cpp", imu / "BaselineStore.cpp",
                                   *pipeline_sources(imu)], imu)
        binary, env = compiled[imu]
        runs[name] = {}
        for scenario in ("thermal", "soak"):
            trace = output / f"{name}-{scenario}.csv"
            run = subprocess.run(
                [binary, scenario, str(options.hours), str(options.seed), trace, *args],
                input=profile_input(profile), capture_output=True, text=True, check=True, env=env,
            )
            records = [json.loads(line) for line in run.stdout.splitlines()]
            runs[name][scenario] = {"trace": trace.name, "records": records}
            for record in records:
                if record["record"] != "metrics":
                    continue
                phase = record["phase"]
                if phase == "cumulative":
                    phase = f"{record['checkpoint_hours']}h"
                rmses = " / ".join(f"{axis['rmse']:.5f}" for axis in record["filtered_error_deg"])
                print(f"{name} {scenario} {phase}: RMSE X/Y/Z {rmses} deg, "
                      f"valid {record['filtered']}/{record['slots']}")
    return runs


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--cxx", default=os.environ.get("CXX", "g++"))
    parser.add_argument("--reference-repo", type=Path, default=ROOT.parent / "read-value-mpu6050-sensor")
    parser.add_argument("--before-repo", type=Path, help="Optional pre-change node-src source snapshot")
    parser.add_argument("--hours", type=int, default=72, choices=range(1, 73), metavar="[1-72]")
    parser.add_argument("--seed", type=int, default=302055)
    parser.add_argument("--simulate-compensation", action="store_true",
                        help="Add a test-only profile using the synthetic model's known slopes")
    parser.add_argument("--out", type=Path, default=Path("node-environment-benchmark"))
    options = parser.parse_args()
    if not 0 <= options.seed <= 0xFFFFFFFF:
        parser.error("--seed must fit in an unsigned 32-bit integer")
    profile = load_profile(options.reference_repo)
    output = options.out.resolve()
    output.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(prefix="node-env-") as temp:
        runs = compare(options, profile, output, Path(temp))
    report = {
        "provenance": "SIMULATED. No physical MPU6050, ESP32, TOPCON, chamber or hardware timing readings.",
        "profile_reference_revision": REFERENCE_REVISION,
        "profile": asdict(profile),
        "seed": options.seed,
        "soak_hours": options.hours,
        "axes": ["roll_x", "pitch_y", "spatial_tilt_z"],
        "sensor_axes": ["x", "y", "z"],
        "scope": ("No ACC6 fit. Full-rate discrete sensor model. Upstream warm-up drift capped at 120 seconds. "
                  "I2C faults are input status injections. One estimator reset revokes gyro confirmation at 36 h. "
                  "Host wall time and estimator object size are not MCU timing, heap or watchdog results."),
        "fixture_compensation": "Known model slopes, test-only and not eligible for device deployment."
                                if options.simulate_compensation else None,
        "runs": runs,
    }
    target = output / "environment.json"
    target.write_text(json.dumps(report, indent=2, allow_nan=False) + "\n", encoding="utf-8")
    print(target)


if __name__ == "__main__":
    main()
