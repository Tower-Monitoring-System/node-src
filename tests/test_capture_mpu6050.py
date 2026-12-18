import csv
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))
from capture_mpu6050 import ReferenceWindows

COLLECTOR = ROOT / "tools" / "capture_mpu6050.py"
PREFIX = "2026-12-18T12:00:06+00:00\t"


def header(sequence, time_us, status=5, gyro=1):
    return f"[MOUNT {sequence}] us={time_us} map=+1/-2/-3 st={status} ac=1 gc={gyro} mat=0"


def frame(sequence, time_us, status=5, gyro=1):
    prefix = f"[MOUNT {sequence}] "
    return (
        header(sequence, time_us, status, gyro),
        prefix + "A[g] r=0/0/-1 c=0/0/-1 n=0/0/1",
        prefix + "G[dps] r=0.1/-0.2/0.3 c=0/0/0 n=0/0/0",
        prefix + ("deg abs=nan/nan/nan dieC=nan gyroCalC=25" if status == 2 else
                  "deg abs=0.1000/-0.2000/0.2236 dieC=35.50 gyroCalC=25"),
    )


class TestMountCapture(unittest.TestCase):
    def test_replay_two_boots_and_bad_frames(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            raw = root / "original.tsv"
            refs = root / "refs.csv"
            out = root / "joined"
            refs.write_text(
                "label,start_utc,end_utc,roll_x_deg,pitch_y_deg\n"
                "hold,2026-12-18T12:00:05Z,2026-12-18T12:00:07Z,0.1,0.2\n",
                encoding="utf-8",
            )
            raw.write_text("".join(PREFIX + line + "\n" for line in (
                *frame(110, 2200000),
                header(115, 2300000),
                "[MOUNT 115] A[g] r=0/0/-1 c=0/0/-1 n=0/0/1",
                "[MOUNT 116] G[dps] r=0/0/0 c=0/0/0 n=0/0/0",  # Must not join a different frame.
                "[LORA] ID=7 SNAP flags=0x1F X=0.10 Y=0.20 Z=0.22",
                "[OLED] Node dashboard",
                *frame(12, 240000, 2, 0),
                *frame(17, 340000, 5, 0),
            )), encoding="utf-8")
            run = subprocess.run([sys.executable, COLLECTOR, "--input", raw, "--reference", refs,
                                  "--out", out], check=True, text=True, capture_output=True)
            self.assertIn("3 complete UART groups and 1 incomplete groups", run.stdout)
            with (out / "imu.csv").open(newline="", encoding="utf-8") as stream:
                rows = list(csv.DictReader(stream))
            initial, fault, fallback = rows
            self.assertEqual((out / "serial.tsv").read_text(), raw.read_text())
            self.assertEqual(initial["reference_window"], "hold")
            self.assertAlmostEqual(float(initial["reference_spatial_tilt_z_deg"]), .2236067, places=6)
            self.assertEqual(initial["filtered_pitch_y_deg"], "0.2")
            self.assertEqual(initial["unfiltered_spatial_tilt_z_deg"], "0.0")
            self.assertEqual(initial["gyro_bias_sensor_dps_y"], "-0.2")
            self.assertEqual(initial["temp_die_c"], "35.5")
            self.assertEqual((initial["boot_epoch"], fault["boot_epoch"], fallback["boot_epoch"]), ("0", "1", "1"))
            self.assertEqual(fault["sample_status"], "i2c_error")
            self.assertEqual(fault["filtered_spatial_tilt_z_deg"], "")
            self.assertEqual(fault["orientation_valid"], "False")
            self.assertEqual(fallback["orientation_valid"], "True")
            self.assertEqual(fallback["gyro_bias_sensor_dps_z"], "")

    def test_reference_overlap_rejected(self):
        with tempfile.TemporaryDirectory() as directory:
            refs = Path(directory) / "refs.csv"
            refs.write_text(
                "label,start_utc,end_utc,roll_x_deg,pitch_y_deg\n"
                "first,2026-12-18T12:00:01Z,2026-12-18T12:00:08Z,0,0\n"
                "other,2026-12-18T12:00:02Z,2026-12-18T12:00:07Z,0,0\n",
                encoding="utf-8",
            )
            with self.assertRaisesRegex(ValueError, "non-overlapping"):
                ReferenceWindows(refs)


if __name__ == "__main__":
    unittest.main()
