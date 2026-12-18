"""Benchmark the Node pipeline and its standalone stage against the independent fixture."""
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

from run_tests import ROOT, TESTS, build, pipeline_sources

LABEL = "SIMULATED â€” NOT EXPERIMENTAL TOPCON GM-55 DATA"
STAGES = ("Kalman Standalone", "Node cascade")
MODES = ("absolute", "relative")
AXES = ("x", "y", "z")


def benchmark(options, fixture, report):
    args = options
    profile = fixture.Profile()
    accumulators = defaultdict(lambda: [report.Stats() for _ in AXES])
    response = {}

    def collect(scenario, mode, stage, resolution, reference, estimate):
        key = (scenario, mode, stage, resolution)
        for stats, difference, expected in zip(accumulators[key], report.errors(reference, estimate), reference):
            stats.add(difference, expected)

    with tempfile.TemporaryDirectory(prefix="node-imu-benchmark-") as temp:
        directory = Path(temp)
        binary, env = build(args.cxx, directory, "bench", [TESTS / "benchmark.cpp", *pipeline_sources()])
        config = json.loads(subprocess.check_output([binary, "--describe"], env=env))
        for scenario, repetitions in (("ideal", 5), ("static", 5), ("dynamic", 1),
                                      ("clean_step", 1), ("vibration", 1)):
            for rep in range(1, repetitions + 1):
                seed = f"{args.seed}:{scenario}:{rep}"
                if scenario == "clean_step":
                    session = fixture.Session(config, replace(profile, external_linear_g=(0, 0, 0)),
                                              "ideal", seed, 0)
                    rows = [*session.prepare(config), *session.event()]
                else:
                    rows = list(fixture.simulate(config, profile, scenario, seed, 0, custom=()))
                origin = next(row.reference for row in rows if row.phase == "baseline")
                packet = "".join(" ".join(map(str, (row.runner_phase, row.sequence, row.time_us,
                                                    fixture.STATUS[row.status], *row.raw))) + "\n" for row in rows)
                measured = subprocess.check_output([binary], input=packet, text=True, env=env)
                group = defaultdict(list)
                trace = defaultdict(list)
                start = None
                for row, decoded in zip((r for r in rows if r.runner_phase >= 9),
                                        csv.reader(measured.splitlines()), strict=True):
                    if int(decoded[0]) != row.sequence or len(decoded) != 14:
                        raise ValueError("Native Node output does not match fixture sequence")
                    if row.phase not in fixture.SCORED:
                        continue
                    if start is None:
                        start = row.time_us
                    refs = (fixture.angles(row.reference), fixture.relative(origin, row.reference))
                    for i, stage in enumerate(STAGES):
                        for j, mode in enumerate(MODES):
                            offset = 2 + i * 6 + j * 3
                            estimate = tuple(float(v) for v in decoded[offset:offset + 3])
                            ref = refs[j]
                            collect(scenario, mode, stage, "samples", ref, estimate)
                            if row.phase == "measure":
                                group[row.posture, mode, stage].append((ref, estimate))
                            if row.phase == "event" and mode == "absolute":
                                trace[stage].append(((row.time_us - start) / 1e6, estimate[0]))
                for (_, mode, stage), pairs in group.items():
                    coverage = math.ceil(.8 * len(pairs))
                    ref, estimate = (tuple(report.representative([pair[k][axis] for pair in pairs],
                                                                 axis == 0, coverage if k else 1)
                                           for axis in range(3)) for k in range(2))
                    collect(scenario, mode, stage, "pairs", ref, estimate)
                if trace:
                    response[scenario] = {stage: report.response(samples, .4, .9)
                                          for stage, samples in trace.items()}

    results = {}
    for (scenario, mode, stage, resolution), axes in accumulators.items():
        stats = dict(zip(AXES, (a.result() for a in axes)))
        run = results.setdefault(scenario, {}).setdefault(resolution, {}).setdefault(mode, {})
        run[stage] = {"axes": stats}
        if resolution == "pairs":
            run[stage]["status"] = "PASS" if report.acceptance(stats, 65) else "FAIL"
    source_commit = subprocess.check_output(["git", "-C", args.reference_repo, "rev-parse", "HEAD"],
                                           text=True).strip()
    return {"provenance": LABEL, "seed": args.seed, "fixture_revision": source_commit,
            "hardware_dynamics": "Idealized acquisition with configurable interference, after DLPF",
            "node_config": config, "sensor_profile": vars(profile), "targets": report.TARGETS,
            "metrics": results, "response": response}


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--cxx", default=os.environ.get("CXX", "g++"))
    parser.add_argument("--seed", type=int, default=302055)
    parser.add_argument("--reference-repo", type=Path, default=ROOT.parent / "read-value-mpu6050-sensor")
    parser.add_argument("--out", type=Path, default=Path("node-imu-benchmark.json"))
    options = parser.parse_args()
    fixture_path = options.reference_repo / "benchmarks/topcon"
    if not (fixture_path / "simulation.py").is_file():
        parser.error("Specify the local read-value-mpu6050-sensor checkout with the TOPCON benchmark")
    sys.path.insert(0, str(fixture_path.resolve()))
    import simulation
    import report
    result = benchmark(options, simulation, report)
    options.out.write_text(json.dumps(result, indent=2, allow_nan=False) + "\n", encoding="utf-8")
    print(LABEL)
    for name in ("ideal", "static", "vibration", "dynamic"):
        group = result["metrics"][name]
        for mode, frames in group.get("pairs", group["samples"]).items():
            for stage, entry in frames.items():
                z = entry["axes"]["z"]
                print(f"{name:10s} {mode:8s} {stage:18s} Z MAE={z['mae']:.5f} "
                      f"RMSE={z['rmse']:.5f} max={z['max_error']:.5f} {entry.get('status','')}")
    print(json.dumps(result["response"], indent=2))
    print(options.out.resolve())


if __name__ == "__main__":
    main()
