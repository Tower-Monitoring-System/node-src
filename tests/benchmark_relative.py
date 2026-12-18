"""Score absolute/relative Node tilt before and after LoRa v1 on the same synthetic frames."""
import argparse
import csv
import importlib.util
import json
import math
import os
from dataclasses import replace
from pathlib import Path
import statistics
import subprocess
import sys
import tarfile
import tempfile

from run_tests import IMU, LORA, ROOT, TESTS, build, pipeline_sources


BEFORE = "f9d5763"
HISTORICAL_BEFORE = "f0aef7c"
FIXTURE_REVISION = "32a1d6a45f3e95bae4abb4e0786056368b80b769"
CONFIG = {"interval_us": 20000, "gyro_samples": 2000, "mounting": (1, -2, -3)}
PAPER_ORIGIN = (0.0, 0.0)
CHANNELS = ("roll", "pitch_y", "spatial_tilt", "relative")
TARGETS = {"mae": .01, "rmse": .015, "max": .03}


def compile_runner(cxx, root, name, imu):
    return build(cxx, root, name, [TESTS / "benchmark_relative.cpp",
                 imu / "BaselineCapture.cpp", imu / "BaselineStore.cpp", LORA / "LoRaProtocol.cpp",
                 *pipeline_sources(imu)], imu)


def angle(a, b):
    cross = (a[1]*b[2] - a[2]*b[1], a[2]*b[0] - a[0]*b[2], a[0]*b[1] - a[1]*b[0])
    return math.degrees(math.atan2(math.hypot(*cross), math.fsum(x*y for x, y in zip(a, b))))


def avg(vectors):
    return tuple(math.fsum(axis) / len(vectors) for axis in zip(*vectors))


def from_legacy(roll, pitch):
    r, p = map(math.radians, (roll, pitch))
    return math.sin(p), math.sin(r)*abs(math.cos(p)), math.cos(r)*abs(math.cos(p))


def axes(gravity):
    x, y, z = gravity
    roll = math.degrees(math.atan2(y, z))
    pitch = math.degrees(math.atan2(x, math.hypot(y, z)))
    pitch = pitch if z >= 0 else (180 - pitch if pitch > 0 else -180 - pitch)
    return roll, pitch, math.degrees(math.atan2(math.hypot(x, y), z))


def errors(reference, estimate):
    delta = tuple(a - b for a, b in zip(estimate, reference, strict=True))
    return math.remainder(delta[0], 360), math.remainder(delta[1], 360), *delta[2:]


def metrics(values):
    n = len(values)
    if not n:
        raise ValueError("A scored channel contains no valid measurements")
    return {"n": n, "mae": math.fsum(map(abs, values))/n,
            "rmse": math.sqrt(math.fsum(x*x for x in values)/n), "max": max(map(abs, values)),
            "bias": math.fsum(values)/n, "std_dev": statistics.stdev(values) if n > 1 else 0.0,
            "peak_to_peak": max(values)-min(values)}


def channel_metrics(rows):
    return {name: metrics(values) for name, values in zip(CHANNELS, zip(*rows), strict=True)}


def prepare(model, scenario, seed, origin):
    profile = model.Profile()
    session = model.Session(CONFIG, profile, "static", seed, 0)
    for _ in range(CONFIG["gyro_samples"]):
        yield 1, session.row("gyro", "fixture", "bias", origin, fixture=True)
    for i in range(session.frames(32)):
        pose, extra, temp = origin, (0, 0, 0), 25
        if scenario == "slow":
            pose = (origin[0] + .30*max(0, i-65)/1500, origin[1])
        elif scenario == "vibration" and 650 <= i < 700:
            extra = (0, 0, .012*math.sin(2*math.pi*12*i*session.dt))
        elif scenario == "thermal_capture":
            temp += i / 1600
        frame = session.row("baseline", "fixture", "origin", pose, temp=temp, fixture=True, extra=extra)
        if scenario == "invalid" and i == 750:
            frame = replace(frame, status="i2c_error")
        yield 2, frame
    session.validation_start_us = (session.sequence+1)*CONFIG["interval_us"]
    if scenario == "static":
        yield from ((0, frame) for frame in session.postures([("test", str(i), p)
                    for i, p in enumerate(model.STANDARD)], start=origin))
    elif scenario == "step":
        session.profile = replace(profile, missing_probability=0)
        end = (origin[0]+.5, origin[1])
        for _ in range(125):
            yield 0, session.row("event", "step", "step", end, reference=end, fixture=True)
    elif scenario == "temperature":
        for i in range(session.frames(profile.temperature_seconds)):
            temp = 25 + profile.temperature_rise_c*i/(session.frames(profile.temperature_seconds)-1)
            yield 0, session.row("stress", "thermal", "thermal", origin, temp=temp, fixture=True)
    elif scenario == "long":
        # Hourly excerpts verify baseline restore. Continuous replay belongs in the endurance benchmark.
        for hour in range(73):
            session.sequence = hour*180000 + 4000
            temp = 25 + 7*math.sin(hour*math.tau/24)
            for slot in range(100):
                phase = 3 if hour == 36 and slot == 0 else 0
                yield phase, session.row("stress", "long", str(hour), origin, temp=temp, fixture=True)


def packet_text(model, rows):
    return "".join(" ".join(map(str, (phase, row.sequence, row.time_us, model.STATUS[row.status], *row.raw)))+"\n"
                   for phase, row in rows)


def execute(exe, rows, packet):
    binary, env = exe
    run = subprocess.run([binary], env=env, input=packet, text=True, capture_output=True, check=True)
    state, count, roll, pitch, z = map(float, run.stderr.strip().split(","))
    data = []
    for (phase, frame), values in zip((item for item in rows if item[0] != 1),
                                      csv.reader(run.stdout.splitlines()), strict=True):
        seq, valid, gx, gy, gz, roll_out, pitch_out, z_out, wire_roll, wire_pitch, wire_z = values
        if int(seq) != frame.sequence:
            raise ValueError("Replay lost frame alignment")
        direct = tuple(map(float, (roll_out, pitch_out, z_out)))
        wire = tuple(map(float, (wire_roll, wire_pitch, wire_z)))
        estimate = None
        if int(valid) and all(map(math.isfinite, (*direct, *wire))):
            estimate = (tuple(map(float, (gx, gy, gz))), direct, wire)
        data.append((phase, frame, estimate))
    return {"state": int(state), "samples": int(count), "angles": (roll, pitch, z)}, data


def evaluate_static(executables, model, seed, origin, trials):
    out = {name: {"direct_pairs": [], "direct_shared_frames": [], "lora_pairs": [], "lora_shared_frames": [],
                  "valid_frames": 0} for name in executables}
    total, shared = 0, 0
    reference_origin = model.gravity(origin)
    for trial in range(trials):
        rows = list(prepare(model, "static", f"{seed}:{trial}", origin))
        packet = packet_text(model, rows)
        bases, streams = {}, {}
        for name, exe in executables.items():
            saved, data = execute(exe, rows, packet)
            if saved["state"] != 5 or saved["samples"] != 1500:
                raise ValueError(f"{name} trial {trial} requires a 1500-sample baseline: {saved}")
            bases[name] = from_legacy(*saved["angles"][:2])
            streams[name] = [(row, estimate) for _, row, estimate in data if row.phase == "measure"]
        postures = {}
        for group in zip(*streams.values(), strict=True):
            row = group[0][0]
            ref_gravity = model.gravity(row.reference)
            ref = (*axes(ref_gravity), angle(reference_origin, ref_gravity))
            held = postures.setdefault(row.posture, (ref, {name: ([], [], []) for name in executables}))
            total += 1
            for name, (_, estimate) in zip(executables, group, strict=True):
                out[name]["valid_frames"] += estimate is not None
            if any(estimate is None for _, estimate in group):
                continue
            shared += 1
            for name, (_, (gravity, direct, wire)) in zip(executables, group, strict=True):
                wire_gravity = from_legacy(*wire[:2])
                out[name]["direct_shared_frames"].append(errors(ref, (*direct, angle(bases[name], gravity))))
                out[name]["lora_shared_frames"].append(errors(ref, (*wire, angle(bases[name], wire_gravity))))
                held[1][name][0].append(gravity)
                held[1][name][1].append(wire_gravity)
                held[1][name][2].append(wire)
        if len(postures) != 13:
            raise ValueError(f"Expected 13 independent reference poses, got {len(postures)}")
        for ref, observations in postures.values():
            for name, (gravity, wire_gravity, wire_angles) in observations.items():
                # This uses the same shared frame mask for per-frame statistics and paired means.
                if len(gravity) < 80:
                    raise ValueError("Every posture needs at least 80 of 100 shared stable frames")
                direct_mean = avg(gravity)
                out[name]["direct_pairs"].append(errors(ref, (*axes(direct_mean), angle(bases[name], direct_mean))))
                out[name]["lora_pairs"].append(errors(ref, (*avg(wire_angles), angle(bases[name], avg(wire_gravity)))))
    return {name: {key: channel_metrics(records) if isinstance(records, list) else records
                   for key, records in data.items()} | {"scheduled_frames": total, "shared_frames": shared}
            for name, data in out.items()}


def evaluate_stress(exe, model, seed, origin):
    result = {}
    for scenario in ("slow", "vibration", "invalid", "thermal_capture", "temperature", "step", "long"):
        fixture = list(prepare(model, scenario, seed, origin))
        saved, rows = execute(exe, fixture, packet_text(model, fixture))
        result[scenario] = {"state": saved["state"], "samples": saved["samples"]}
        selected = [(row, v) for phase, row, v in rows if phase != 2]
        if not selected or not saved["samples"]:
            continue
        base = from_legacy(*saved["angles"][:2])
        trace = [(row, angle(base, v[0]) if v is not None else None) for row, v in selected]
        available = [x for _, x in trace if x is not None]
        if not available:
            continue
        result[scenario].update({"peak_relative_deg": max(available), "last_relative_deg": available[-1],
                                 "valid": len(available), "frames": len(trace)})
        if scenario == "step":
            t0 = trace[0][0].time_us
            first = next((row.time_us for row, x in trace if x is not None and x >= .05), None)
            last = max((row.time_us for row, x in trace if x is None or abs(x-.5) > .01), default=t0-20000)
            result[scenario].update({"first_10_pct_s": (first-t0)/1e6 if first is not None else None,
                                     "settle_2_pct_s": (last+20000-t0)/1e6 if last < trace[-1][0].time_us else None})
        if scenario == "long":
            reboot = next(i for i, (phase, _, _) in enumerate(rows) if phase == 3)
            result[scenario]["post_reboot_slots"] = next(i for i, (_, _, v) in enumerate(rows[reboot:]) if v is not None)
    return result


def load_model(root, reference_repo):
    path = root / "fixture.py"
    path.write_bytes(subprocess.check_output(["git", "-C", reference_repo, "show",
                     f"{FIXTURE_REVISION}:benchmarks/topcon/simulation.py"]))
    spec = importlib.util.spec_from_file_location("fixture", path)
    model = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = model
    spec.loader.exec_module(model)
    return model


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--cxx", default=os.environ.get("CXX", "g++"))
    cli.add_argument("--seed", type=int, default=302055)
    cli.add_argument("--reference-repo", type=Path, default=ROOT.parent/"read-value-mpu6050-sensor")
    cli.add_argument("--before", help=f"Git revision to replay before the worktree (default {BEFORE})")
    cli.add_argument("--history-repo", type=Path, default=ROOT, help="Repository containing the before revision")
    cli.add_argument("--historical", action="store_true", help="Replay the prior 15×13 protocol with shifted origin")
    cli.add_argument("--out", type=Path)
    opts = cli.parse_args()
    before_ref = opts.before or (HISTORICAL_BEFORE if opts.historical else BEFORE)
    with tempfile.TemporaryDirectory(prefix="node-relative-") as tmp:
        root = Path(tmp)
        model = load_model(root, opts.reference_repo)
        archive = root/"before.tar"
        with archive.open("wb") as output:
            subprocess.run(["git", "-C", opts.history_repo, "archive", before_ref, "Node/src/Imu"],
                           stdout=output, check=True)
        with tarfile.open(archive) as tar:
            tar.extractall(root, filter="data")
        executables = {"before": compile_runner(opts.cxx, root, "before", root/"Node/src/Imu"),
                       "after": compile_runner(opts.cxx, root, "after", IMU)}
        origin = model.BASELINE if opts.historical else PAPER_ORIGIN
        trials = 15 if opts.historical else 5
        static = evaluate_static(executables, model, opts.seed, origin, trials)
        stress = {name: evaluate_stress(exe, model, opts.seed, origin) for name, exe in executables.items()}
    result = {"provenance": model.LABEL, "seed": opts.seed, "baseline_pose_deg": origin, "trials": trials,
              "poses_deg": model.STANDARD, "before_commit": before_ref, "fixture_commit": FIXTURE_REVISION,
              "acceptance_targets_deg": TARGETS, "static": static, "stress": stress}
    text = json.dumps(result, indent=2, allow_nan=False)
    if opts.out:
        opts.out.write_text(text+"\n", encoding="utf-8")
    print(text)


if __name__ == "__main__":
    main()
