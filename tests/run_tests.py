"""Build Node MPU, driver, scheduler and LoRa protocol tests on the host."""
import argparse
import os
import re
import shutil
from pathlib import Path
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[1]
IMU = ROOT / "Node/src/Imu"
LORA = ROOT / "Node/src/LoRa"
TESTS = ROOT / "tests"
DSP = ("ComplementaryFilter", "KalmanFilter", "MovingAverageFilter", "SensorCalibration", "SignalStatistics", "TiltCalculator")


def build(cxx, directory, name, sources, imu=IMU):
    env = os.environ.copy()
    env["PATH"] = os.pathsep.join((str(Path(cxx).parent), env["PATH"]))
    output = directory / (name + (".exe" if os.name == "nt" else ""))
    subprocess.run([cxx, "-std=c++17", "-O2", "-Wall", "-Wextra", "-Wpedantic", "-Werror",
                    "-I", TESTS / "mock", "-I", imu, "-I", LORA, *sources, "-o", output], check=True, env=env)
    return output, env


def pipeline_sources(imu=IMU):
    return [imu / "TowerInclination.cpp", *(imu / name / f"{name}.cpp" for name in DSP)]


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--cxx", default=os.environ.get("CXX", "g++"))
    cxx = parser.parse_args().cxx
    with tempfile.TemporaryDirectory(prefix="node-imu-tests-") as temp:
        directory = Path(temp)
        driver = IMU / "MPU6050Driver/MPU6050Driver.cpp"
        store = IMU / "SensorCalibration/CalibrationStore.cpp"
        baseline = [IMU / "BaselineCapture.cpp", IMU / "BaselineStore.cpp"]
        sampler = [IMU / "MpuSampler.cpp", driver, store, *baseline, *pipeline_sources()]
        suites = {
            "baseline": [TESTS / "test_baseline.cpp", *sampler],
            "persistence": [TESTS / "test_persistence.cpp", store, IMU / "SensorCalibration/SensorCalibration.cpp",
                            IMU / "TiltCalculator/TiltCalculator.cpp", IMU / "SignalStatistics/SignalStatistics.cpp"],
            "mounting": [TESTS / "test_mounting.cpp", IMU / "TiltCalculator/TiltCalculator.cpp"],
            "driver": [TESTS / "test_driver.cpp", driver],
            "inclination": [TESTS / "test_inclination.cpp", *pipeline_sources(), LORA / "LoRaProtocol.cpp"],
            "scheduler": [TESTS / "test_sampler.cpp", *sampler],
            "node_loop": [TESTS / "test_node_loop.cpp", IMU.parent / "Sensors/Tower_Sensors.cpp",
                          IMU.parent / "Sensors/TowerAdc2.cpp", IMU.parent / "WebDashboard/MaintenanceDashboard.cpp",
                          LORA / "LoRaProtocol.cpp", *sampler],
        }
        for name, sources in suites.items():
            binary, env = build(cxx, directory, name, sources)
            subprocess.run([binary], check=True, env=env)

        fixtures = directory / "fixtures"
        fixtures.mkdir()

        # Compile the actual Node adapter for two fixture orientations without touching firmware settings.
        for name, axes in (("perpendicular", (2, 3, 1)), ("upright", (1, 2, 3))):
            imu = fixtures / name
            shutil.copytree(IMU, imu)
            cfg = imu / "Config.h"
            text = cfg.read_text(encoding="utf-8")
            text, count = re.subn(
                r"kMountingX = -?\d+, kMountingY = -?\d+, kMountingZ = -?\d+",
                f"kMountingX = {axes[0]}, kMountingY = {axes[1]}, kMountingZ = {axes[2]}", text)
            if count != 1:
                raise ValueError("Could not locate the compile-time mounting tuple")
            cfg.write_text(text, encoding="utf-8")
            print(f"Node adapter fixture {name} {axes}", flush=True)
            binary, env = build(cxx, directory, name,
                                [TESTS / "test_inclination.cpp", *pipeline_sources(imu), LORA / "LoRaProtocol.cpp"], imu)
            subprocess.run([binary], check=True, env=env)


if __name__ == "__main__":
    main()
