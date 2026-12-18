# Node

## MPU6050 production pipeline

The ESP32 WROOM reads the direct MPU6050 registers on IÂ²C1 at **GPIO18/19**, **400 kHz**, with hardware DLPF CFG 4. Its static FreeRTOS task targets **50 Hz** with a 20 ms release period and a 4 ms IÂ²C transaction timeout. Missed deadlines skip slots. LoRa, OLED, LM35, battery and relay use the existing loop. The loop consumes an atomic snapshot that expires after 100 ms.

Production runs the companion project's seven-mode **InclinationPipeline**. Select its published stage at compile time in [NodeImuSettings.h](Node/src/Imu/NodeImuSettings.h). The provisional selection is **Kalman Standalone** for static inclination. Available paired physical records do not identify an experimentally validated filter for this installation. Hybrid Final follows **DLPF â†’ Calibration â†’ Complementary â†’ Kalman â†’ Moving Average**. All seven stage states are maintained so publishing a different mode uses the same reference processing and warm-up behavior.

Node publishes the current measured orientation. Google Apps Script manages the structural baseline, relative angles, inclination thresholds, statistics and alarms.

### Calibration and NVS

Use a 115200 baud Serial Monitor with newline termination.

- `IMU STATUS` reports sensor freshness, accelerometer and gyro confirmation, the selected stage and its validity, calibration storage status and missed slots.
- `IMU ACC bx by bz sx sy sz` saves offsets (g) and scale coefficients measured for this MPU6050 in a six-face fixture in Sensor axes. At boot the Node validates and loads the compatible `imu-cal/coefficients` record. Until a valid accelerometer record is present, the provisional output uses identity correction and reports `uncalibrated`.
- Gyro bias is confirmed from 2,000 accepted stationary samples, about 40 seconds at 50 Hz. The Node reconfirms it after an I²C disconnect. Boot reads and queued calibration writes run outside the sampling task.

### Mounting verification

The verified mounting maps Node axes to Sensor `(+1, -2, -3)`. Use `IMU MOUNT ON` and `IMU MOUNT OFF` to log raw, calibrated and remapped vectors plus the filtered absolute angles. [Physical verification procedure](docs/MPU6050_MOUNTING.md)

### LoRa v1 and OLED

OLED and LoRa v1 use X for roll and Y for legacy pitch. LoRa Z carries gyro-relative yaw. Yaw starts at a local reference, can drift and is unavailable at a singularity or while the gyro is unconfirmed. Absolute spatial tilt is available in the mounting diagnostic. The Master checks the individual validity flags before uploading measurements.

## Build and verify

```sh
arduino-cli compile --fqbn esp32:esp32:esp32 --warnings all Node
python tests/run_tests.py
python tests/benchmark_node.py --reference-repo ../read-value-mpu6050-sensor
```

The benchmark builds the reference repository and the Node pipeline independently. A C++17 compiler is required. Specify the compiler using `--cxx` or `CXX`. [Benchmark results](tests/BENCHMARK_REPORT.md)

The shared IMU modules match `read-value-mpu6050-sensor` revision `32a1d6a`. The upstream license for the vendored implementation is in [LICENSE.reference-imu](Node/src/Imu/LICENSE.reference-imu).
