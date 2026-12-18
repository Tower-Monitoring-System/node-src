"""Fit provisional sensor-space thermal slopes from independently referenced, stationary UART captures."""

import argparse
from collections import defaultdict
import csv
import hashlib
import json
import math
from pathlib import Path

from capture_mpu6050 import AXES, ANGLES, angles


def mean(values):
    return math.fsum(values) / len(values)


def read_holds(path, direction):
    groups = defaultdict(list)
    mounting = set()
    capture_ids = set()
    previous = None
    preceding_label = None
    with path.open(encoding="utf-8-sig", newline="") as stream:
        for row in csv.DictReader(stream):
            label = row["reference_window"]
            if not label:
                continue
            if label != preceding_label and label in groups:
                raise ValueError(f"{path}: reuse of hold label {label}")
            preceding_label = label
            sample = (row["boot_epoch"], int(row["sample_us"]))
            if previous is not None and (sample[0] != previous[0] or sample[1] <= previous[1]):
                raise ValueError(f"{path}: holds must come from one ordered boot")
            previous = sample
            capture_ids.add((row["received_utc"], row["sequence"]))
            if row["sample_status"] != "valid":
                continue
            if row["matrix_profile"] != "0":
                raise ValueError(f"{path}: use the installed profile without ACC6")
            axes = tuple(map(int, row["mounting"].split("/")))
            if sorted(map(abs, axes)) != [1, 2, 3]:
                raise ValueError(f"{path}: invalid axis mapping")
            a, b, c = map(abs, axes)
            if (a - b) * (b - c) * (c - a) * math.prod(axes) < 0:
                raise ValueError(f"{path}: require right-handed mounting")
            mounting.add(axes)
            temp, roll, pitch, _ = (float(row[key]) for key in (
                "temp_die_c", *(f"reference_{axis}" for axis in ANGLES)))
            raw = tuple(float(row[f"{field}_{axis}"]) for field in ("accel_raw_g", "gyro_raw_dps") for axis in AXES)
            if not all(math.isfinite(v) for v in (temp, roll, pitch, *raw)):
                raise ValueError(f"{path}: invalid raw vector or reference")
            r, p = math.radians(roll), math.radians(pitch)
            g_node = (math.sin(p), math.sin(r) * abs(math.cos(p)), math.cos(r) * abs(math.cos(p)))
            g_sensor = [0.0] * 3
            for value, axis in zip(g_node, axes):
                g_sensor[abs(axis) - 1] = math.copysign(1, axis) * value
            groups[label].append((temp, (roll, pitch), raw, (*g_sensor, 0, 0, 0)))
    if len(mounting) != 1 or len(groups) < 3:
        raise ValueError(f"{path}: require one mounting and at least three temperature holds")
    held = []
    for label, rows in groups.items():
        temp = [row[0] for row in rows]
        if len(rows) < 30 or max(temp) - min(temp) > 0.50:
            raise ValueError(f"{path}: {label} needs 30 valid samples within a 0.50°C plateau")
        refs = [row[1] for row in rows]
        if any(ref != refs[0] for ref in refs):
            raise ValueError(f"{path}: reference changed within {label}")
        measured = tuple(mean([row[2][i] for row in rows]) for i in range(6))
        held.append((mean(temp), refs[0], measured, rows[0][3]))
    if any(direction * (b[0] - a[0]) < 1.0 for a, b in zip(held, held[1:])):
        raise ValueError(f"{path}: plateau temperatures must follow the declared heat/cool direction")
    if abs(held[-1][0] - held[0][0]) < 10.0:
        raise ValueError(f"{path}: require at least 10°C across the holds")
    if any(any(abs(math.remainder(a - b, 360)) > 0.03 for a, b in zip(pose, held[0][1]))
           for _, pose, *_ in held):
        raise ValueError(f"{path}: use fixed-pose holds for thermal fitting, and validate motion separately")
    return held, next(iter(mounting)), capture_ids


def slopes(runs):
    numerator = [0.0] * 6
    denominator = 0.0
    # Fit a separate intercept per session so the shared slope is not fitted to offsets between runs.
    for holds in runs:
        center = mean([hold[0] for hold in holds])
        for t, _, reading, truth in holds:
            d = t - center
            denominator += d * d
            for i in range(6):
                numerator[i] += d * (reading[i] - truth[i])
    return tuple(v / denominator for v in numerator)


def metrics(errors):
    return {"mae": mean([abs(x) for x in errors]), "rmse": math.sqrt(mean([x*x for x in errors])),
            "max_absolute": max(map(abs, errors)), "peak_to_peak": max(errors) - min(errors)}


def evaluate(holds, axes, coeff, bounds, reference):
    tables = {}
    for name, model in (("before", (0.0,) * 6), ("candidate", coeff)):
        residuals, errors = [], []
        for t, _, measured, truth in holds:
            bounded = min(bounds[1], max(bounds[0], t))
            corrected = tuple(x - k * (bounded - reference) for x, k in zip(measured, model))
            residuals.append(tuple(x - y for x, y in zip(corrected, truth)))
            def node_angle(sensor):
                return angles(*(math.copysign(1, a) * sensor[abs(a) - 1] for a in axes))
            errors.append(tuple(math.remainder(a - b, 360)
                                for a, b in zip(node_angle(corrected), node_angle(truth))))
        tables[name] = {
            "absolute_raw_angles_deg": {axis: metrics(column) for axis, column in zip(AXES, zip(*errors))},
            "thermal_angle_change_deg": {
                axis: metrics([math.remainder(v - column[0], 360) for v in column])
                for axis, column in zip(AXES, zip(*errors))},
            "sensor_drift": {
                f"{sensor}_{axis}": metrics([v - column[0] for v in column])
                for (sensor, axis), column in zip(
                    [(sensor, axis) for sensor in ("accel_g", "gyro_dps") for axis in AXES], zip(*residuals))},
        }
    return tables


def improves(check):
    before, after = (check[name]["thermal_angle_change_deg"] for name in ("before", "candidate"))
    keys = ("mae", "rmse", "max_absolute")
    # A candidate must reduce drift without worsening any checked angle on either thermal leg.
    gyro_keys = [f"gyro_dps_{axis}" for axis in AXES]
    gyro = lambda name: sum(check[name]["sensor_drift"][key]["rmse"] ** 2 for key in gyro_keys)
    return (all(after[axis][key] <= before[axis][key] + 1e-9 for axis in AXES for key in keys) and
            any(after[axis]["rmse"] < before[axis]["rmse"] - 1e-9 for axis in AXES) and
            gyro("candidate") < gyro("before"))


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--sensor", required=True, help="Identity of the assembled board and MPU6050")
    for name in ("fit-heating", "fit-cooling", "check-heating", "check-cooling"):
        cli.add_argument(f"--{name}", type=Path, required=True)
    cli.add_argument("--reference-c", type=float, required=True,
                     help="Die temperature at the existing accelerometer reference/commissioning pose")
    cli.add_argument("--physical-captures", action="store_true",
                     help="Attest that the independent captures were measured on this sensor")
    cli.add_argument("--out", type=Path, required=True)
    opt = cli.parse_args()
    try:
        paths = (opt.fit_heating, opt.fit_cooling, opt.check_heating, opt.check_cooling)
        hashes = [hashlib.sha256(path.read_bytes()).hexdigest() for path in paths]
        if len(set(hashes)) != 4 or not opt.physical_captures:
            raise ValueError("Four separate physical capture files must be attested")
        runs = [read_holds(path, d) for path, d in zip(paths, (1, -1, 1, -1))]
        axes = runs[0][1]
        if any(m != axes for _, m, _ in runs):
            raise ValueError("All sessions must use the same sensor-axis mapping")
        seen = set()
        for _, _, ids in runs:
            if seen & ids:
                raise ValueError("Capture samples overlap across sessions")
            seen.update(ids)
        low = max(min(h[0] for h in run) for run, _, _ in runs)
        high = min(max(h[0] for h in run) for run, _, _ in runs)
        if high - low < 5 or not low <= opt.reference_c <= high:
            raise ValueError("Reference temperature must lie in the common span of at least 5°C")
        fit = slopes([run for run, _, _ in runs[:2]])
        heating, cooling = [evaluate(run, axes, fit, (low, high), opt.reference_c)
                            for run, _, _ in runs[2:]]
        span = high - low
        fits_limits = (-40 <= low <= high <= 85 and
                       all(abs(k) * span <= limit for k, limit in zip(fit, (.1, .1, .1, 25, 25, 25))))
        eligible = fits_limits and all(map(improves, (heating, cooling)))
        out = {
            "status": "commissioning_candidate" if eligible else "rejected",
            "sensor": opt.sensor, "physical_source_attested_by_operator": True,
            "input_sha256": dict(zip(("fit_heating", "fit_cooling", "check_heating", "check_cooling"), hashes)),
            "mounting": axes, "min_c": low, "reference_c": opt.reference_c, "max_c": high,
            "accel_g_per_c": fit[:3], "gyro_dps_per_c": fit[3:],
            "held_out_raw_heating": heating, "held_out_raw_cooling": cooling,
            "needs": "Independent end-to-end filtered thermal and motion trials before production activation",
        }
        if eligible:
            out["commissioning_command"] = "IMU THERMAL " + " ".join(
                format(x, ".9g") for x in (low, opt.reference_c, high, *fit))
        opt.out.write_text(json.dumps(out, indent=2, allow_nan=False) + "\n", encoding="utf-8")
        print(out["status"], opt.out)
    except (ValueError, OSError, KeyError) as error:
        cli.error(str(error))


if __name__ == "__main__":
    main()
