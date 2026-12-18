"""Compare Node orientation pipelines on identical synthetic inputs."""
import argparse
from collections import Counter, defaultdict
import csv
from dataclasses import replace
import json
import math
import os
from pathlib import Path
import subprocess
import sys
import tempfile

from run_tests import IMU, ROOT, TESTS, build, pipeline_sources

LABEL = "SIMULATED — NOT EXPERIMENTAL TOPCON GM-55 DATA"
REFERENCE_REVISION = "32a1d6a45f3e95bae4abb4e0786056368b80b769"
AXES = ("roll", "pitch", "spatial_tilt")
SCENARIOS = {"ideal": 5, "static": 5, "dynamic": 1, "clean_step": 1, "temperature": 1,
             "vibration": 1, "full_range": 1, "faults": 1, "outage": 1}


def fixtures(config, fixture, profile, scenario, seed):
    if scenario == "clean_step":
        session = fixture.Session(config, replace(profile, external_linear_g=(0, 0, 0)), "ideal", seed, 0)
        yield from session.prepare(config)
        yield from session.event()
        return
    source = "static" if scenario in ("faults", "outage") else scenario
    slots = Counter()
    for row in fixture.simulate(config, profile, source, seed, 0, custom=()):
        if row.phase == "measure":
            slot = slots[row.posture]
            slots[row.posture] += 1
            periodic_fault = scenario == "faults" and row.sequence % 31 < 3
            outage = scenario == "outage" and (slot == 12 or 36 <= slot < 39 or 60 <= slot < 72)
            if periodic_fault or outage:
                row = replace(row, status="i2c_error", raw=(math.nan,) * 6 + (row.raw[-1],))
        yield row


def execute(executable, env, packet, flags):
    run = subprocess.run([executable, *flags], input=packet, text=True, capture_output=True, env=env)
    if run.returncode:
        raise RuntimeError(f"{executable.name} {' '.join(flags)} exited {run.returncode}: {run.stderr.strip()}")
    return csv.reader(run.stdout.splitlines()), json.loads(run.stderr)


def assess_recovery(bursts, rows):
    """Count unpublishable healthy reads between an input burst and the next finite spatial tilt."""
    previous = None
    missing = 0
    pending = {}
    for sequence, status, outputs in rows:
        if previous is not None and sequence != previous + 1:
            missing = 0
            pending.clear()
        previous = sequence
        if status not in ("valid", "gyro_saturated"):
            missing += 1
            pending.clear()
            continue
        if missing:
            pending = {name: [missing, 0] for name in outputs}
            for name in outputs:
                bursts[name][missing]["bursts"] += 1
            missing = 0
        for name in tuple(pending):
            count, wait = pending[name]
            if math.isfinite(outputs[name][2]):
                tally = bursts[name][count]
                tally["recovered_before_next_burst"] += 1
                tally["immediate"] += wait == 0
                tally["max_healthy_slots_lost"] = max(tally["max_healthy_slots_lost"], wait)
                del pending[name]
            else:
                pending[name][1] += 1


def checked_upstream(reference):
    revision = REFERENCE_REVISION
    for name in ("KalmanFilter/KalmanFilter.h", "KalmanFilter/KalmanFilter.cpp"):
        source = subprocess.check_output(["git", "-C", reference, "show", f"{revision}:src/{name}"])
        if source.decode("utf-8").splitlines() != (IMU / name).read_text(encoding="utf-8").splitlines():
            raise ValueError(f"{name} differs from the verified reference")
    return revision


def summarize(runs):
    total = sum(run["total_us"] for run in runs)
    frames = sum(run["frames"] for run in runs)
    return {"mean_us": total / frames, "max_us": max(run["max_us"] for run in runs), "frames": frames}


def benchmark(options, fixture, report, revision):
    compare_filters = options.before_repo is None
    profile = fixture.Profile()
    accumulators = defaultdict(lambda: [report.Stats() for _ in AXES])
    performance, response, coverage, recovery = {}, {}, {}, {}
    total_timings = defaultdict(list)

    def collect(scenario, version, resolution, target, estimate):
        errors = report.errors(target, estimate)
        if compare_filters and math.isfinite(errors[1]):
            errors = (errors[0], fixture.wrap(errors[1]), errors[2])
        for stat, error, ref in zip(accumulators[scenario, version, resolution], errors, target):
            stat.add(error, ref)

    with tempfile.TemporaryDirectory(prefix="node-orientation-benchmark-") as temp:
        directory = Path(temp)
        after, env = build(options.cxx, directory, "with_average", [TESTS / "benchmark.cpp", *pipeline_sources()])
        config = json.loads(subprocess.check_output([after, "--describe"], env=env))
        if compare_filters:
            selected = {name: (after, [f"--{name}"]) for name in ("standalone", "complementary")}
            calibrations = dict.fromkeys(selected, "gyro_only")
            node = config
        else:
            before_imu = options.before_repo.resolve() / "Node/src/Imu"
            before_sources = [p for p in sorted(before_imu.rglob("*.cpp"))
                              if p.name not in ("CalibrationStore.cpp", "MPU6050Driver.cpp", "MpuSampler.cpp")]
            before, _ = build(options.cxx, directory, "prior",
                              ["-DBEFORE_BUILD", TESTS / "benchmark.cpp", *before_sources], before_imu)
            previous_config = json.loads(subprocess.check_output([before, "--describe"], env=env))
            for key in ("interval_us", "gyro_samples", "mounting"):
                if config[key] != previous_config[key]:
                    raise ValueError(f"Pre-refactor and production firmware differ for {key}")
            selected = {"before": (before, ["--legacy"]), "after_legacy": (after, ["--legacy"]), "after": (after, [])}
            calibrations = {"before": "diagonal", "after_legacy": "diagonal", "after": "six_face_matrix"}
            node = {"before": previous_config, "after": config}

        # Retain the upstream fixture's 16 s preparation and seeded measurement stream.
        # Its phase eight is ordinary orientation input to both executables.
        fixture_config = config | {"baseline_timeout_ms": 15000}
        for scenario, repetitions in SCENARIOS.items():
            timings = {name: [] for name in selected}
            bursts = {name: defaultdict(lambda: dict.fromkeys((
                "bursts", "recovered_before_next_burst", "immediate", "max_healthy_slots_lost"), 0))
                for name in selected}
            pose_responses = {}
            status_counts = Counter()
            for rep in range(1, repetitions + 1):
                rows = list(fixtures(fixture_config, fixture, profile, scenario, f"{options.seed}:{scenario}:{rep}"))
                if compare_filters:
                    rows = [row for row in rows if row.runner_phase >= 7]
                packet = "".join(" ".join(map(str, (row.runner_phase, row.sequence, row.time_us,
                                                    fixture.STATUS[row.status], *row.raw))) + "\n" for row in rows)
                streams = []
                for name, (executable, flags) in selected.items():
                    stream, timing = execute(executable, env, packet, flags)
                    streams.append(stream)
                    timings[name].append(timing)
                grouped, traces, start = defaultdict(list), defaultdict(list), None
                recovery_rows = []
                orientation_rows = (row for row in rows if row.runner_phase >= 8)
                for row, *results in zip(orientation_rows, *streams, strict=True):
                    if any(len(fields) != 4 or row.sequence != int(fields[0]) for fields in results):
                        raise ValueError("Output does not match the common input")
                    if row.phase not in fixture.SCORED:
                        continue
                    status_counts[row.status] += 1
                    if start is None:
                        start = row.time_us
                    time = (row.time_us - start) * 1e-6
                    target = fixture.angles(row.reference)
                    if compare_filters:
                        roll, pitch, tilt = target
                        _, _, z = fixture.gravity(row.reference)
                        pitch_y = -pitch if z >= 0 else math.copysign(180 - abs(pitch), -pitch if pitch else -1)
                        target = (roll, pitch_y, tilt)
                    outputs = {name: tuple(map(float, result[1:])) for name, result in zip(selected, results)}
                    if scenario in ("faults", "outage"):
                        recovery_rows.append((row.sequence, row.status, outputs))
                    common_axes = tuple(all(math.isfinite(values[axis]) for values in outputs.values())
                                        for axis in range(3))
                    for label, values in outputs.items():
                        collect(scenario, label, "samples", target, values[:3])
                        common = tuple(v if valid else math.nan for v, valid in zip(values[:3], common_axes))
                        collect(scenario, label, "common_samples", target, common)
                        if row.phase == "measure":
                            grouped[label, row.posture].append((target, values[:3]))
                        if scenario in ("clean_step", "dynamic"):
                            traces[label].append((time, values[0]))
                assess_recovery(bursts, recovery_rows)
                for (label, _), pairs in grouped.items():
                    n = math.ceil(.8 * len(pairs))
                    representative = [
                        tuple(report.representative([pair[i][axis] for pair in pairs],
                                                    axis == 0 or (compare_filters and axis == 1), n if i else 1)
                              for axis in range(3)) for i in range(2)
                    ]
                    collect(scenario, label, "pairs", *representative)
                for label, trace in traces.items():
                    pose_responses[label] = report.response(trace, .4, .9)
            coverage[scenario] = dict(status_counts)
            if scenario in ("faults", "outage"):
                recovery[scenario] = bursts
            if pose_responses:
                response[scenario] = pose_responses
            performance[scenario] = {name: summarize(runs) for name, runs in timings.items()}
            for name, runs in timings.items():
                total_timings[name].extend(runs)

    metrics = {}
    for (scenario, label, resolution), axes in accumulators.items():
        results = dict(zip(AXES, (axis.result() for axis in axes)))
        for entry in results.values():
            entry["coverage"] = entry["valid"] / (entry["valid"] + entry["invalid"])
        result = {"axes": results}
        if resolution == "pairs" and scenario in ("static", "ideal"):
            result["meets_targets"] = all(
                axis["valid"] == 65 and all(axis[key] <= limit for key, limit in report.TARGETS.items())
                for axis in results.values())
        metrics.setdefault(scenario, {}).setdefault(label, {})[resolution] = result
    return {"provenance": LABEL, "seed": options.seed, "reference_revision": revision,
            "node": node, "repetitions": SCENARIOS, "calibration": calibrations,
            "profile": vars(profile), "targets_deg": report.TARGETS, "absolute": metrics,
            "input_status": coverage,
            "recovery": recovery, "response": response, "host_performance": performance,
            "host_performance_total": {name: summarize(runs) for name, runs in total_timings.items()}}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--cxx", default=os.environ.get("CXX", "g++"))
    parser.add_argument("--seed", type=int, default=302055)
    parser.add_argument("--reference-repo", type=Path, default=ROOT.parent / "read-value-mpu6050-sensor")
    parser.add_argument("--before-repo", type=Path, help="Run the historical calibration comparison against Node at 069b83b")
    parser.add_argument("--out", type=Path, default=Path("node-imu-benchmark.json"))
    options = parser.parse_args()
    if options.before_repo and not (options.before_repo / "Node/src/Imu/TowerInclination.cpp").is_file():
        parser.error("Specify the pre-refactor Node source for the historical comparison")
    revision = checked_upstream(options.reference_repo)
    with tempfile.TemporaryDirectory(prefix="node-reference-fixture-") as temp:
        fixture = Path(temp)
        for name in ("simulation.py", "report.py"):
            (fixture / name).write_bytes(subprocess.check_output(
                ["git", "-C", options.reference_repo, "show", f"{revision}:benchmarks/topcon/{name}"]))
        sys.path.insert(0, str(fixture))
        import report
        import simulation
        result = benchmark(options, simulation, report, revision)
    options.out.write_text(json.dumps(result, indent=2, allow_nan=False) + "\n", encoding="utf-8")
    print(LABEL)
    for scenario, variants in result["absolute"].items():
        for name, buckets in variants.items():
            z = buckets.get("pairs", buckets["samples"])["axes"]["spatial_tilt"]
            errors = " ".join(
                f"{key}={z[key]:.5f}" if z[key] is not None else f"{key}=N/A"
                for key in ("mae", "rmse", "max_error"))
            print(f"{scenario:12s} {name:6s} spatial tilt {errors} "
                  f"invalid_slots={buckets['samples']['axes']['spatial_tilt']['invalid']}")
    print(json.dumps(result["host_performance_total"]))
    print(options.out.resolve())


if __name__ == "__main__":
    main()
