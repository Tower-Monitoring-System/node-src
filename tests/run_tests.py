"""Build Node MPU, driver, scheduler and LoRa protocol tests on the host."""
import argparse
import os
from pathlib import Path
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[1]
IMU = ROOT / "Node/src/Imu"
LORA = ROOT / "Node/src/LoRa"
TESTS = ROOT / "tests"
DSP = ("ComplementaryFilter", "KalmanFilter", "MovingAverageFilter", "SensorCalibration",
       "SignalStatistics", "TiltCalculator", "InclinationPipeline")


def build(cxx, directory, name, sources):
    env = os.environ.copy()
    env["PATH"] = os.pathsep.join((str(Path(cxx).parent), env["PATH"]))
    output = directory / (name + (".exe" if os.name == "nt" else ""))
    subprocess.run([cxx, "-std=c++17", "-O2", "-Wall", "-Wextra", "-Wpedantic", "-Werror",
                    "-I", TESTS / "mock", "-I", IMU, "-I", LORA, *sources, "-o", output], check=True, env=env)
    return output, env


def pipeline_sources():
    return [IMU / "TowerInclination.cpp", *(IMU / name / f"{name}.cpp" for name in DSP)]


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--cxx", default=os.environ.get("CXX", "g++"))
    cxx = parser.parse_args().cxx
    with tempfile.TemporaryDirectory(prefix="node-imu-tests-") as temp:
        directory = Path(temp)
        driver = IMU / "MPU6050Driver/MPU6050Driver.cpp"
        stores = [IMU / "BaselineStore.cpp", IMU / "SensorCalibration/CalibrationStore.cpp"]
        suites = {
            "persistence": [TESTS / "test_persistence.cpp", *stores, *pipeline_sources()],
            "driver": [TESTS / "test_driver.cpp", driver],
            "inclination": [TESTS / "test_inclination.cpp", *pipeline_sources(), LORA / "LoRaProtocol.cpp"],
            "scheduler": [TESTS / "test_sampler.cpp", IMU / "MpuSampler.cpp", driver, *stores, *pipeline_sources()],
        }
        for name, sources in suites.items():
            binary, env = build(cxx, directory, name, sources)
            subprocess.run([binary], check=True, env=env)


if __name__ == "__main__":
    main()
