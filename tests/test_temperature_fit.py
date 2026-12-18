"""Regression checks for the portable fitter. All data here are synthetic test fixtures."""

import csv
from pathlib import Path
import sys
import tempfile
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))
from capture_mpu6050 import ANGLES
from fit_imu_temperature import evaluate, improves, read_holds, slopes


THERMAL = (.0002, -.00015, .0001, .018, -.012, .009)
COLUMNS = ("reference_window", "boot_epoch", "sample_us", "received_utc", "sequence", "sample_status",
           "matrix_profile", "mounting", "temp_die_c", *(f"reference_{axis}" for axis in ANGLES),
           *(f"{field}_{axis}" for field in ("accel_raw_g", "gyro_raw_dps") for axis in "xyz"))


def make_capture(path, temperatures, session, *, moving=False):
    with path.open("w", encoding="utf-8", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow(COLUMNS)
        for i, temp in enumerate(temperatures):
            for n in range(40):
                index = i * 40 + n
                raw = [base + coeff * (temp - 25)
                       for base, coeff in zip((.002, -.001, -.997, .3, -.2, .1), THERMAL)]
                writer.writerow((f"plateau-{i}", 0, 20000 * index, f"{session}-{index}", index, "valid",
                                 "0", "1/-2/-3", temp, .2 if moving and i else 0, 0, 0, *raw))


class TestFitter(unittest.TestCase):
    def test_independent_cycle(self):
        with tempfile.TemporaryDirectory() as folder:
            paths = [Path(folder) / f"{i}.csv" for i in range(3)]
            heat, cool = [25, 30, 35, 40], [40, 35, 30, 25]
            for i, levels in enumerate((heat, cool, cool)):
                make_capture(paths[i], levels, i)
            fit_heat, mounting, ids = read_holds(paths[0], 1)
            fit_cool, _, _ = read_holds(paths[1], -1)
            validation, axes, val_ids = read_holds(paths[2], -1)
            self.assertEqual(axes, mounting)
            self.assertFalse(ids & val_ids)
            profile = slopes([fit_heat, fit_cool])
            for received, expected in zip(profile, THERMAL):
                self.assertAlmostEqual(received, expected, 10)
            self.assertTrue(improves(evaluate(validation, axes, profile, (25, 40), 25)))
            with self.assertRaisesRegex(ValueError, "declared heat/cool"):
                read_holds(paths[2], 1)

    def test_refuses_motion_during_training(self):
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / "moving.csv"
            make_capture(path, [25, 30, 35, 40], 0, moving=True)
            with self.assertRaisesRegex(ValueError, "fixed-pose"):
                read_holds(path, 1)


if __name__ == "__main__":
    unittest.main()
