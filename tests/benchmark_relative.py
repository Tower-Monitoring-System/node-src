"""Compare gyro-only relative tilt and baseline gate using independent simulated raw frames."""
import argparse
import csv
import importlib.util
import json
import math
from dataclasses import replace
from pathlib import Path
import subprocess
import sys
import tarfile
import tempfile

from run_tests import IMU, LORA, ROOT, TESTS, build, pipeline_sources

BEFORE = "f0aef7c"
FIXTURE_REVISION = "32a1d6a45f3e95bae4abb4e0786056368b80b769"
CONFIG = {"interval_us": 20000, "gyro_samples": 2000, "mounting": (1, -2, -3)}
TARGETS = {"mae": .01, "rmse": .015, "max": .03}


def compile_runner(cxx, root, name, imu):
    return build(cxx, root, name, [TESTS / "benchmark_relative.cpp",
                 imu / "BaselineCapture.cpp", imu / "BaselineStore.cpp", LORA / "LoRaProtocol.cpp",
                 *pipeline_sources(imu)], imu)


def angle(a, b):
    cross = (a[1]*b[2] - a[2]*b[1], a[2]*b[0] - a[0]*b[2], a[0]*b[1] - a[1]*b[0])
    return math.degrees(math.atan2(math.hypot(*cross), math.fsum(x*y for x, y in zip(a, b))))


def normalized(v):
    norm = math.hypot(*v)
    return tuple(x/norm for x in v)


def avg(vectors):
    return normalized(tuple(math.fsum(axis) for axis in zip(*vectors)))


def from_legacy(roll, pitch):
    r, p = map(math.radians, (roll, pitch))
    return math.sin(p), math.sin(r)*abs(math.cos(p)), math.cos(r)*abs(math.cos(p))


def metrics(errors):
    return {"n": len(errors), "mae": math.fsum(map(abs, errors))/len(errors),
            "rmse": math.sqrt(math.fsum(x*x for x in errors)/len(errors)), "max": max(map(abs, errors))}


def prepare(model, scenario, seed):
    profile = model.Profile()
    session = model.Session(CONFIG, profile, "static", seed, 0)
    origin = model.BASELINE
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
        for i in range(125):
            yield 0, session.row("event", "step", "step", end, reference=end, fixture=True)
    elif scenario == "temperature":
        for i in range(session.frames(profile.temperature_seconds)):
            temp = 25 + profile.temperature_rise_c*i/(session.frames(profile.temperature_seconds)-1)
            yield 0, session.row("stress", "thermal", "thermal", origin, temp=temp, fixture=True)
    elif scenario == "long":
        # Exercise the unchanged baseline over 72 hours of clock time using hourly
        # bursts. The inactive intervals are gaps, not invented 50 Hz observations.
        for hour in range(73):
            session.sequence = hour*180000 + 4000
            temp = 25 + 7*math.sin(hour*math.tau/24)
            for slot in range(100):
                phase = 3 if hour == 36 and slot == 0 else 0
                yield phase, session.row("stress", "long", str(hour), origin, temp=temp, fixture=True)


def execute(exe, model, scenario, seed):
    binary, env = exe
    rows = list(prepare(model, scenario, seed))
    text = "".join(" ".join(map(str, (phase, row.sequence, row.time_us, model.STATUS[row.status], *row.raw)))+"\n"
                   for phase, row in rows)
    run = subprocess.run([binary], env=env, input=text, text=True, capture_output=True, check=True)
    state, count, roll, pitch, z = map(float, run.stderr.strip().split(","))
    data = []
    for (phase, frame), values in zip((item for item in rows if item[0] != 1),
                                     csv.reader(run.stdout.splitlines()), strict=True):
        seq, valid, gx, gy, gz, wire_roll, wire_pitch = values
        if int(seq) != frame.sequence:
            raise ValueError("Replay lost frame alignment")
        estimate = (tuple(map(float, (gx, gy, gz))), from_legacy(int(wire_roll)/100, int(wire_pitch)/100)) if int(valid) else None
        data.append((phase, frame, estimate))
    return {"state": int(state), "samples": int(count), "angles": (roll, pitch, z)}, data


def evaluate(exe, model, seed):
    errors, frame_errors, wire_errors, wire_frame_errors = [], [], [], []
    valid, total = 0, 0
    for trial in range(15):
        saved, rows = execute(exe, model, "static", f"{seed}:{trial}")
        if saved["state"] != 5 or saved["samples"] != 1500:
            raise ValueError(f"Trial {trial} needs a reference with 1500 samples: {saved}")
        base = from_legacy(*saved["angles"][:2])
        postures = {}
        for _, row, estimate in rows:
            if row.phase != "measure":
                continue
            total += 1
            group = postures.setdefault(row.posture, (model.gravity(row.truth), [], []))
            if estimate is not None:
                valid += 1
                raw, wire = estimate
                group[1].append(raw)
                group[2].append(wire)
                target = angle(model.gravity(model.BASELINE), group[0])
                frame_errors.append(angle(base, raw) - target)
                wire_frame_errors.append(angle(base, wire) - target)
        for truth, samples, wire_samples in postures.values():
            if not samples:
                raise ValueError("A static posture pair had no valid frames")
            target = angle(model.gravity(model.BASELINE), truth)
            errors.append(angle(base, avg(samples)) - target)
            wire_errors.append(angle(base, avg(wire_samples)) - target)
    if len(errors) != 195:
        raise ValueError(f"Expected 195 pairs, got {len(errors)}")
    result = {"pairs": metrics(errors), "frames": metrics(frame_errors) | {"total": total, "valid_rate": valid/total},
              "lora_pairs": metrics(wire_errors), "lora_frames": metrics(wire_frame_errors)}
    for scenario in ("slow", "vibration", "invalid", "thermal_capture", "temperature", "step", "long"):
        saved, rows = execute(exe, model, scenario, seed)
        result[scenario] = {"state": saved["state"], "samples": saved["samples"]}
        selected = [(row, v) for phase, row, v in rows if phase != 2]
        if not selected or not saved["samples"]:
            continue
        base = from_legacy(*saved["angles"][:2])
        trace = [(row, angle(base, v[0]) if v is not None else None) for row, v in selected]
        available = [x for _, x in trace if x is not None]
        result[scenario].update({"peak_relative_deg": max(available), "last_relative_deg": available[-1],
                                 "valid": len(available), "frames": len(trace)})
        if scenario == "temperature":
            first, last = selected[:50], selected[-50:]
            def mean_raw(frames, axis):
                return math.fsum(row.raw[axis] for row, _ in frames) / len(frames)
            result[scenario]["raw_end_minus_start_ax_ay_az_gx_gy_gz_temp"] = [
                mean_raw(last, axis) - mean_raw(first, axis) for axis in range(7)]
        if scenario == "step":
            t0 = trace[0][0].time_us
            first = next(row for row, x in trace if x is not None and x >= .05)
            last = max(row.time_us for row, x in trace if x is None or abs(x-.5) > .01)
            result[scenario].update({"first_10_pct_s": (first.time_us-t0)/1e6,
                                     "settle_2_pct_s": (last+20000-t0)/1e6})
        if scenario == "long":
            reboot = next(i for i, (phase, _, _) in enumerate(rows) if phase == 3)
            result[scenario]["post_reboot_slots"] = next(i for i, (_, _, v) in enumerate(rows[reboot:]) if v is not None)
    return result


def main():
    cli = argparse.ArgumentParser()
    cli.add_argument("--cxx", default="g++")
    cli.add_argument("--seed", type=int, default=302055)
    cli.add_argument("--reference-repo", type=Path, default=ROOT.parent/"read-value-mpu6050-sensor")
    cli.add_argument("--out", type=Path)
    opts = cli.parse_args()
    with tempfile.TemporaryDirectory(prefix="node-relative-") as tmp:
        root = Path(tmp)
        fixture_path = root/"fixture.py"
        fixture_path.write_bytes(subprocess.check_output(["git", "-C", opts.reference_repo, "show",
            f"{FIXTURE_REVISION}:benchmarks/topcon/simulation.py"]))
        spec = importlib.util.spec_from_file_location("fixture", fixture_path)
        model = importlib.util.module_from_spec(spec)
        sys.modules[spec.name] = model
        spec.loader.exec_module(model)
        archive = root/"before.tar"
        with archive.open("wb") as output:
            subprocess.run(["git", "-C", ROOT, "archive", BEFORE, "Node/src/Imu"], stdout=output, check=True)
        with tarfile.open(archive) as tar:
            tar.extractall(root, filter="data")
        before = evaluate(compile_runner(opts.cxx, root, "before", root/"Node/src/Imu"), model, opts.seed)
        after = evaluate(compile_runner(opts.cxx, root, "after", IMU), model, opts.seed)
    result = {"provenance": model.LABEL, "seed": opts.seed, "before_commit": BEFORE,
              "fixture_commit": FIXTURE_REVISION, "acceptance_targets_deg": TARGETS, "before": before, "after": after}
    text = json.dumps(result, indent=2, allow_nan=False)
    if opts.out:
        opts.out.write_text(text+"\n", encoding="utf-8")
    print(text)


if __name__ == "__main__":
    main()
