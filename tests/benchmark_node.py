"""Compare the Node publication and reference pipeline on independent TOPCON fixtures."""
import argparse
from collections import defaultdict
import csv
from dataclasses import replace
import json
import math
import os
from pathlib import Path
import subprocess
import sys
import tempfile

from run_tests import DSP, ROOT, TESTS, build, pipeline_sources

LABEL = "SIMULATED â€” NOT EXPERIMENTAL TOPCON GM-55 DATA"
AXES = ("x", "y", "z")
TOLERANCE_DEG = 1e-6
SCENARIOS = {"ideal": 5, "static": 5, "dynamic": 1, "clean_step": 1, "temperature": 1,
             "vibration": 1, "full_range": 1, "faults": 1}


def fixtures(config, fixture, profile, scenario, seed):
    if scenario == "clean_step":
        session = fixture.Session(config, replace(profile, external_linear_g=(0, 0, 0)), "ideal", seed, 0)
        yield from session.prepare(config)
        yield from session.event()
        return
    source = "static" if scenario == "faults" else scenario
    for row in fixture.simulate(config, profile, source, seed, 0, custom=()):
        if scenario == "faults" and row.phase == "measure" and row.sequence % 31 < 3:
            yield replace(row, status="i2c_error", raw=(math.nan,) * 6 + (row.raw[-1],))
        else:
            yield row


def execute(executable, env, config, packet):
    args = [config["stage"], *config["mounting"]]
    run = subprocess.run([executable, *map(str, args)], input=packet, text=True, capture_output=True, env=env)
    if run.returncode:
        raise RuntimeError(f"{executable.name}: {run.stderr}")
    return csv.reader(run.stdout.splitlines()), json.loads(run.stderr)


def verify_row(expected, actual):
    if len(expected) != len(actual) or expected[0] != actual[0]:
        raise ValueError("Production and reference frame layouts differ")
    deltas = []
    for a, b in zip(map(float, expected[1:]), map(float, actual[1:]), strict=True):
        if math.isnan(a) and math.isnan(b):
            continue
        if not (math.isfinite(a) and math.isfinite(b) and abs(a - b) <= TOLERANCE_DEG):
            raise ValueError(f"Frame {actual[0]} differs: reference {a}, Node {b}")
        deltas.append(abs(a - b))
    return len(deltas), max(deltas, default=0)


def benchmark(options, fixture, report):
    source = options.reference_repo.resolve() / "src"
    profile = fixture.Profile()
    accumulators = defaultdict(lambda: [report.Stats() for _ in AXES])
    performance, response = {}, {}
    comparisons = {"reference": {"frames": 0, "finite_values": 0, "maximum_difference_deg": 0.0}}
    if options.before_repo:
        comparisons["before"] = {"frames": 0, "finite_values": 0, "maximum_difference_deg": 0.0}

    def compare(label, expected, actual):
        n, delta = verify_row(expected, actual)
        tally = comparisons[label]
        tally["frames"] += 1
        tally["finite_values"] += n
        tally["maximum_difference_deg"] = max(tally["maximum_difference_deg"], delta)

    def collect(scenario, resolution, reference, estimate):
        for stats, error, target in zip(accumulators[scenario, resolution],
                                        report.errors(reference, estimate), reference):
            stats.add(error, target)

    with tempfile.TemporaryDirectory(prefix="node-reference-benchmark-") as temp:
        directory = Path(temp)
        native, env = build(options.cxx, directory, "node", [TESTS / "benchmark.cpp", *pipeline_sources()])
        reference, _ = build(options.cxx, directory, "reference",
                             ["-DREFERENCE_BUILD", "-iquote", source, TESTS / "benchmark.cpp",
                              *(source / module / f"{module}.cpp" for module in DSP)])
        config = json.loads(subprocess.check_output([native, "--describe"], env=env))
        executables = {"node": native, "reference": reference}
        if options.before_repo:
            before_imu = options.before_repo.resolve() / "Node/src/Imu"
            executables["before"], _ = build(options.cxx, directory, "before",
                                             [TESTS / "benchmark.cpp", *pipeline_sources(before_imu)], before_imu)
        for scenario, repetitions in SCENARIOS.items():
            timings = {name: [] for name in executables}
            for rep in range(1, repetitions + 1):
                seed = f"{options.seed}:{scenario}:{rep}"
                # Keep the generator's original fixture warm-up and the scored measurement stream.
                # The executables process phase eight as ordinary absolute measurements.
                rows = list(fixtures(config, fixture, profile, scenario, seed))
                packet = "".join(" ".join(map(str, (row.runner_phase, row.sequence, row.time_us,
                                                    fixture.STATUS[row.status], *row.raw))) + "\n" for row in rows)
                outputs = []
                for name, binary in executables.items():
                    records, timing = execute(binary, env, config, packet)
                    timings[name].append(timing)
                    outputs.append(records)
                grouped, trace, start = defaultdict(list), [], None
                orientation_rows = (row for row in rows if row.runner_phase >= 8)
                for row, actual, expected, *old in zip(orientation_rows, *outputs, strict=True):
                    if row.sequence != int(actual[0]) or len(actual) != 6:
                        raise ValueError("Node output does not match the fixture")
                    compare("reference", expected, actual[:4])
                    if old:
                        compare("before", old[0], actual)
                    if row.phase not in fixture.SCORED:
                        continue
                    if start is None:
                        start = row.time_us
                    target = fixture.angles(row.reference)
                    estimate = tuple(map(float, actual[1:4]))
                    collect(scenario, "samples", target, estimate)
                    if row.phase == "measure":
                        grouped[row.posture].append((target, estimate))
                    if row.phase == "event":
                        trace.append(((row.time_us - start) / 1e6, estimate[0]))
                for pairs in grouped.values():
                    coverage = math.ceil(.8 * len(pairs))
                    representative = [
                        tuple(report.representative([pair[i][axis] for pair in pairs], axis == 0, coverage if i else 1)
                              for axis in range(3)) for i in range(2)
                    ]
                    collect(scenario, "pairs", *representative)
                if trace:
                    response[scenario] = report.response(trace, .4, .9)
            performance[scenario] = {name: {
                "mean_us": sum(r["total_us"] for r in runs) / sum(r["frames"] for r in runs),
                "max_us": max(r["max_us"] for r in runs), "sample_count": sum(r["frames"] for r in runs)}
                for name, runs in timings.items()}

    metrics = {}
    for (scenario, resolution), axes in accumulators.items():
        stats = dict(zip(AXES, (axis.result() for axis in axes)))
        result = {"axes": stats}
        for entry in stats.values():
            entry["coverage"] = entry["valid"] / (entry["valid"] + entry["invalid"])
        if resolution == "pairs" and scenario in ("static", "ideal"):
            result["status"] = "PASS" if report.acceptance(stats, 65) else "FAIL"
        metrics.setdefault(scenario, {})[resolution] = result
    revision = subprocess.check_output(["git", "-C", options.reference_repo, "rev-parse", "HEAD"],
                                       text=True).strip()
    return {"provenance": LABEL, "seed": options.seed, "reference_revision": revision, "node": config,
            "scenario_repetitions": SCENARIOS, "profile": vars(profile), "targets_deg": report.TARGETS,
            "equivalence": {"tolerance_deg": TOLERANCE_DEG, **comparisons},
            "metrics": metrics, "response": response, "host_performance": performance}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--cxx", default=os.environ.get("CXX", "g++"))
    parser.add_argument("--seed", type=int, default=302055)
    parser.add_argument("--reference-repo", type=Path, default=ROOT.parent / "read-value-mpu6050-sensor")
    parser.add_argument("--before-repo", type=Path, help="Compare angles with the pre-refactor Node source")
    parser.add_argument("--out", type=Path, default=Path("node-imu-benchmark.json"))
    options = parser.parse_args()
    fixture = options.reference_repo / "benchmarks/topcon"
    if not (fixture / "simulation.py").is_file():
        parser.error("Specify the local read-value-mpu6050-sensor checkout with the TOPCON benchmark")
    if options.before_repo and not (options.before_repo / "Node/src/Imu/TowerInclination.cpp").is_file():
        parser.error("Specify a Node checkout or archive for --before-repo")
    sys.path.insert(0, str(fixture.resolve()))
    import report
    import simulation
    result = benchmark(options, simulation, report)
    options.out.write_text(json.dumps(result, indent=2, allow_nan=False) + "\n", encoding="utf-8")
    print(LABEL)
    print(json.dumps(result["equivalence"]))
    for scenario, groups in result["metrics"].items():
        entry = groups.get("pairs", groups["samples"])
        z = entry["axes"]["z"]
        print(f"{scenario:12s} spatial tilt MAE={z['mae']:.5f} RMSE={z['rmse']:.5f} "
              f"Max={z['max_error']:.5f} N={z['valid']} invalid={z['invalid']} {entry.get('status', '')}")
    print(json.dumps(result["response"], indent=2))
    print(options.out.resolve())


if __name__ == "__main__":
    main()
