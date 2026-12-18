"""Capture real MPU6050 mount traces to CSV, or replay a timestamped serial log."""

import argparse
from bisect import bisect_right
import csv
from dataclasses import dataclass
from datetime import datetime, timezone
import math
from pathlib import Path
import re
import time


MOUNT = re.compile(r"^\[MOUNT (\d+)\] (.*)$")
HEADER_KEYS = {"us", "map", "st", "ac", "gc", "mat"}
STATUS_NAMES = ("offline", "starting", "i2c_error", "not_ready", "accel_saturated", "valid", "gyro_saturated")
AXES = ("x", "y", "z")
ANGLES = ("roll_x_deg", "pitch_y_deg", "spatial_tilt_z_deg")
VECTORS = ("accel_raw_g", "accel_cal_g", "accel_node_g", "gyro_raw_dps",
           "gyro_cal_dps", "gyro_node_dps", "gyro_bias_sensor_dps")
CSV_COLUMNS = (
    "received_utc", "boot_epoch", "sequence", "sample_us", "mounting", "sample_status",
    "accel_confirmed", "gyro_confirmed", "matrix_profile", "orientation_valid",
    "temp_die_c", "temp_gyro_cal_c",
    *(f"{vector}_{axis}" for vector in VECTORS for axis in AXES),
    *(f"{stage}_{angle}" for stage in ("unfiltered", "filtered", "reference") for angle in ANGLES),
    "reference_window",
)
TRACE_ON, TRACE_OFF = b"IMU MOUNT ON\n", b"IMU MOUNT OFF\n"


def utc(value):
    stamp = datetime.fromisoformat(value.replace("Z", "+00:00"))
    if stamp.utcoffset() is None:
        raise ValueError("Timestamps require an explicit UTC offset or Z suffix")
    return stamp.astimezone(timezone.utc)


def parse_fields(value):
    return dict(token.split("=", 1) for token in value.split())


def values(value):
    result = tuple(float(part) for part in value.split("/"))
    if len(result) != 3:
        raise ValueError("Expected a three-axis serial field")
    return result


def angles(x, y, z):
    norm = math.hypot(x, y, z)
    if not math.isfinite(norm) or norm <= 1e-6:
        return (math.nan,) * 3
    yz = math.hypot(y, z)
    roll = math.degrees(math.atan2(y, z)) if yz > norm * 1e-4 else math.nan
    structural_pitch = math.degrees(math.atan2(-x, yz))
    tilt = math.degrees(math.atan2(math.hypot(x, y), z))
    return roll, legacy_pitch(structural_pitch, tilt), tilt


def legacy_pitch(pitch, tilt):
    pitch = -pitch
    if tilt > 90.0:
        return 180 - pitch if pitch > 0 else -180 - pitch
    return pitch


@dataclass(frozen=True)
class Window:
    label: str
    start: datetime
    end: datetime
    reference: tuple


class ReferenceWindows:
    """Associate the measured instrument pose only with its declared hold interval."""

    def __init__(self, path=None):
        self.windows = []
        if path:
            with path.open(encoding="utf-8-sig", newline="") as stream:
                for row in csv.DictReader(stream):
                    roll, pitch = (float(row[name]) for name in ANGLES[:2])
                    if not all(math.isfinite(value) and -180 <= value <= 180 for value in (roll, pitch)):
                        raise ValueError("Reference angles must be finite and lie within ±180°")
                    # For the Node's folded Y convention, cos(roll)*cos(structural pitch)
                    # is the Z component of the independent instrument's vertical direction.
                    roll_rad, pitch_rad = math.radians(roll), math.radians(pitch)
                    cosine_pitch = abs(math.cos(pitch_rad))
                    x = math.sin(pitch_rad)
                    y, z = math.sin(roll_rad) * cosine_pitch, math.cos(roll_rad) * cosine_pitch
                    self.windows.append(Window(row["label"], utc(row["start_utc"]), utc(row["end_utc"]),
                                               (roll, pitch, math.degrees(math.atan2(math.hypot(x, y), z)))))
        self.windows.sort(key=lambda w: w.start)
        for i, window in enumerate(self.windows):
            if not window.label or window.start >= window.end or (i and self.windows[i - 1].end > window.start):
                raise ValueError("Reference windows must be named, positive in duration, and non-overlapping")
        self.starts = [window.start for window in self.windows]

    def at(self, timestamp):
        index = bisect_right(self.starts, timestamp) - 1
        if index >= 0 and timestamp < self.windows[index].end:
            return self.windows[index]
        return None


class MountDecoder:
    """Reassemble the four UART lines. Never join different sequences or boots."""

    def __init__(self, windows):
        self.windows = windows
        self.partial = {}
        self.last_sample_us = None
        self.boot_epoch = 0
        self.dropped_groups = 0

    def feed(self, received, line):
        if line.startswith("[OLED] "):
            if self.last_sample_us is not None:
                self.boot_epoch += 1
            self.last_sample_us = None
        if line.startswith(("[OLED] ", "[HOST] serial disconnected")):
            self._discard()
        match = MOUNT.match(line)
        if not match:
            return None
        sequence = int(match[1])
        text = match[2]
        try:
            if text.startswith("us="):
                self._discard()
                header = parse_fields(text)
                if not HEADER_KEYS <= header.keys():
                    raise ValueError("Incomplete mount header")
                sample_us = int(header["us"])
                if self.last_sample_us is not None and sample_us < self.last_sample_us:
                    self.boot_epoch += 1
                elif sample_us == self.last_sample_us:
                    return None
                self.last_sample_us = sample_us
                self.partial = {"received": received, "sequence": sequence, "sample_us": sample_us, **header}
                return None
            if not self.partial or self.partial["sequence"] != sequence:
                return None
            if text.startswith(("A[g] ", "G[dps] ")):
                label, fields = text.split(" ", 1)
                components = parse_fields(fields)
                self.partial[label] = tuple(values(components[key]) for key in ("r", "c", "n"))
                return None
            if text.startswith("deg "):
                if "A[g]" not in self.partial or "G[dps]" not in self.partial:
                    self._discard()
                    return None
                row = self._finish(parse_fields(text[4:]))
                self.partial = {}
                return row
        except (KeyError, ValueError, OverflowError):
            self._discard()
        return None

    def _discard(self):
        if self.partial:
            self.dropped_groups += 1
            self.partial = {}

    def _finish(self, payload):
        frame = self.partial
        code = int(frame["st"])
        status = STATUS_NAMES[code] if 0 <= code < len(STATUS_NAMES) else f"unknown_{code}"
        accel, gyro = frame["A[g]"], frame["G[dps]"]
        bias_applied = frame["gc"] == "1" and status == "valid"
        applied_bias = tuple(r - c for r, c in zip(gyro[0], gyro[1])) if bias_applied else (math.nan,) * 3
        roll, pitch, tilt = values(payload["abs"])
        reference = self.windows.at(frame["received"])
        return (
            frame["received"].isoformat(), self.boot_epoch, frame["sequence"], frame["sample_us"],
            frame["map"], status, frame["ac"], frame["gc"], frame["mat"],
            status in ("valid", "gyro_saturated") and math.isfinite(tilt),
            float(payload["dieC"]), float(payload["gyroCalC"]),
            *(part for vector in (*accel, *gyro, applied_bias) for part in vector),
            *angles(*accel[2]), roll, legacy_pitch(pitch, tilt), tilt,
            *(reference.reference if reference else (math.nan,) * 3), reference.label if reference else "",
        )


def read_log(stream):
    for line_number, line in enumerate(stream, start=1):
        try:
            stamp, text = line.rstrip("\r\n").split("\t", 1)
            yield utc(stamp), text
        except ValueError as error:
            raise ValueError(f"Invalid timestamped serial log at line {line_number}: {error}") from error


def capture(port, seconds):
    try:
        import serial
    except ImportError as error:
        raise ValueError("Serial capture requires pyserial. Install it with python -m pip install pyserial.") from error

    deadline = time.monotonic() + seconds
    device = serial.Serial(baudrate=115200, timeout=.2, write_timeout=.5, dsrdtr=False, rtscts=False)
    device.port = port
    # Avoid deliberately toggling the programmer reset lines when opening a port.
    device.dtr = device.rts = False
    while time.monotonic() < deadline:
        try:
            device.open()
            yield datetime.now(timezone.utc), "[HOST] serial connected"
            device.write(TRACE_ON)
            next_trace = time.monotonic() + 3
            pending = bytearray()
            overlong = False
            while time.monotonic() < deadline:
                chunk = device.read_until(size=1024)
                if chunk:
                    pending.extend(chunk)
                    if len(pending) > 2048:
                        pending.clear()
                        overlong = True
                    if chunk.endswith(b"\n"):
                        if not overlong:
                            line = pending.decode("utf-8", errors="replace").rstrip("\r\n")
                            yield datetime.now(timezone.utc), line
                            if line.startswith("[MOUNT "):
                                next_trace = time.monotonic() + 3
                        pending.clear()
                        overlong = False
                if time.monotonic() >= next_trace:
                    # A reboot turns the firmware trace off. Re-arm without resetting the board.
                    device.write(TRACE_ON)
                    next_trace = time.monotonic() + 3
        except (serial.SerialException, OSError) as error:
            yield datetime.now(timezone.utc), f"[HOST] serial disconnected: {error}"
            time.sleep(min(1, max(0, deadline - time.monotonic())))
        finally:
            if device.is_open:
                try:
                    device.write(TRACE_OFF)
                except (serial.SerialException, OSError):
                    pass
                device.close()


def write_capture(lines, output, windows):
    output.mkdir(parents=True, exist_ok=True)
    decoder = MountDecoder(windows)
    rows = 0
    with ((output / "serial.tsv").open("x", encoding="utf-8", newline="") as raw,
          (output / "imu.csv").open("x", encoding="utf-8", newline="") as samples):
        writer = csv.writer(samples)
        writer.writerow(CSV_COLUMNS)
        next_flush = time.monotonic() + 1
        try:
            for received, line in lines:
                raw.write(f"{received.isoformat()}\t{line}\n")
                row = decoder.feed(received, line)
                if row is not None:
                    writer.writerow(None if isinstance(value, float) and not math.isfinite(value) else value for value in row)
                    rows += 1
                if time.monotonic() >= next_flush:
                    raw.flush()
                    samples.flush()
                    next_flush = time.monotonic() + 1
        finally:
            decoder._discard()
    return rows, decoder.dropped_groups


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    source = parser.add_mutually_exclusive_group(required=True)
    source.add_argument("--port", help="ESP32 diagnostic UART, for example COM6")
    source.add_argument("--input", type=Path, help="Replay a serial.tsv written by this tool")
    parser.add_argument("--seconds", type=float, help="Capture duration with --port, including reconnects")
    parser.add_argument("--reference", type=Path, help="CSV of independent TOPCON hold windows")
    parser.add_argument("--out", type=Path, required=True, help="Output directory with no existing capture files")
    options = parser.parse_args(argv)
    if options.port and (options.seconds is None or not math.isfinite(options.seconds) or options.seconds <= 0):
        parser.error("--port requires a positive finite --seconds")
    if options.input and options.seconds is not None:
        parser.error("--seconds applies to live serial capture only")
    try:
        windows = ReferenceWindows(options.reference)
        if options.port:
            lines = capture(options.port, options.seconds)
            try:
                rows, dropped = write_capture(lines, options.out, windows)
            finally:
                lines.close()
        else:
            with options.input.open(encoding="utf-8") as stream:
                rows, dropped = write_capture(read_log(stream), options.out, windows)
    except KeyboardInterrupt:
        print(f"Capture stopped. Completed rows remain in {options.out / 'imu.csv'}.")
        return 130
    except (OSError, ValueError, KeyError) as error:
        parser.error(str(error))
    print(f"{rows} complete UART groups and {dropped} incomplete groups in {options.out}")
    return 0 if rows else 1


if __name__ == "__main__":
    raise SystemExit(main())
