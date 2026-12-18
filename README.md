# Node

## MPU6050 production pipeline

The ESP32 WROOM reads the direct MPU6050 registers on IÂ²C1 at **GPIO18/19**, **400 kHz**, with hardware DLPF CFG 4. Its static FreeRTOS task targets **50 Hz** with a 20 ms release period and a 4 ms IÂ²C transaction timeout. Missed deadlines skip slots. LoRa, OLED, LM35, battery and relay use the existing loop. The loop consumes an atomic snapshot that expires after 100 ms.

Production runs the companion project's seven-mode **InclinationPipeline**. Select its published stage at compile time in [NodeImuSettings.h](Node/src/Imu/NodeImuSettings.h). The provisional selection is **Kalman Standalone** for static inclination. Available paired physical records do not identify an experimentally validated filter for this installation. Hybrid Final follows **DLPF â†’ Calibration â†’ Complementary â†’ Kalman â†’ Moving Average**. All seven stage states are maintained so publishing a different mode uses the same reference processing and warm-up behavior.

Node separately uses the chosen stage for absolute and baseline-relative tilt and the existing **1.00Â° enter**, **0.70Â° clear**, **2 s persistence** alarm. Loss of usable data interrupts the persistence timer and retains the last alarm state. Vibration and the alarm are diagnostics alongside live measurements.

### Commissioning and NVS

Use a 115200 baud Serial Monitor with newline termination.

- `IMU STATUS` reports sensor freshness, accelerometer and gyro confirmation, the selected stage and its validity, baseline progress, storage status and missed slots.
- `IMU ACC bx by bz sx sy sz` saves independently measured offset (g) and scale coefficients for this physical MPU6050. Use six-face fixture data measured in the sensor axes. At boot the Node validates and loads the reference `imu-cal/coefficients` record. With no valid record the accelerometer is flagged uncalibrated and its provisional readings use identity correction. Gyro bias is confirmed from 2,000 accepted stationary samples, about 40 seconds at 50 Hz. It is reconfirmed after an IÂ²C disconnect.
- `IMU BASELINE` explicitly commissions the current stable structural pose after accelerometer and gyro confirmation. The reference pipeline averages 250 eligible frames and normalizes one gravity vector per available stage. The previous baseline stays in use until its replacement is successfully written. A failed or timed-out capture can be retried. Reboot and IÂ²C recovery reuse a compatible commissioned baseline.
- Baselines bind to the Node calibration revision, exact accelerometer coefficients, mounting permutation and filter profile. Changing the six-face coefficients invalidates the earlier baseline, even if the old values are restored later. Gyro bias reconfirmation is a session correction and does not redefine the structural baseline. An MPU6050 exposes no unique per-device serial to this firmware. Commission any sensor replacement independently with its own coefficients and baseline.

NVS reads at boot and queued writes run outside the sampling task. Baseline commands affect the relative reference, while the live absolute output and alarm continue using the current sensor data.

### Mounting verification

Use `IMU MOUNT ON` and `IMU MOUNT OFF` to log raw, calibrated and remapped vectors plus absolute and relative inclination. Verify the signed axes on the fully assembled enclosure before changing the compile-time mapping. [Physical verification procedure](docs/MPU6050_MOUNTING.md)

### LoRa v1 and OLED

OLED and LoRa v1 use legacy roll and pitch conventions. The LoRa **Z field carries gyro-relative yaw** with its legacy sign. Yaw starts at a local reference, can drift and is unavailable at a singularity or while the gyro is unconfirmed. The Master already checks the individual validity flags before uploading measurements. Spatial tilt is exposed on the Node as `structuralTiltDegrees` and `relativeTiltDegrees`. To send it to Master, coordinate a new packet version and field with the Master parser, uploader and downstream consumers.

## Build and verify

```sh
arduino-cli compile --fqbn esp32:esp32:esp32 --warnings all Node
python tests/run_tests.py
python tests/benchmark_node.py --reference-repo ../read-value-mpu6050-sensor
```

The benchmark builds the reference repository and the Node pipeline independently. A C++17 compiler is required. Specify the compiler using `--cxx` or `CXX`. [Benchmark results](tests/BENCHMARK_REPORT.md)

The shared IMU modules match `read-value-mpu6050-sensor` revision `32a1d6a`. The upstream license for the vendored implementation is in [LICENSE.reference-imu](Node/src/Imu/LICENSE.reference-imu).
