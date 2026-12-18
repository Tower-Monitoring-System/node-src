# Node

## MPU6050

The ESP32 WROOM uses IÂ²C1 on **SDA GPIO18 / SCL GPIO19**, with OLED on its existing bus. The MPU6050 runs with DLPF CFG 4 and direct data-ready reads of acceleration, temperature and gyro. A static FreeRTOS task acquires at a nominal **50 Hz** independently of the LoRa and OLED loop. Each transfer has a 4 ms timeout. Missed releases are skipped, and the loop reads a bounded-age snapshot.

The tilt pipeline is **DLPF â†’ calibration â†’ Kalman Standalone â†’ Complementary â†’ Moving Average â†’ inclination**. Kalman smooths the calibrated acceleration direction. Complementary uses it as its gravity observation and the bias-corrected gyro for prediction. The ten-sample mean of its three components is normalized before calculating roll, pitch and spatial tilt. The separate fixed-window vibration detector uses gravity-subtracted acceleration and calibrated angular velocity. It qualifies baseline capture and reports vibration. A sustained valid inclination can still trigger the alarm during vibration.

Set measured six-face accelerometer coefficients and the right-handed mounting permutation in [Imu configuration](Node/src/Imu/Config.h). The default accelerometer coefficients are identity. Keep the sensor still for gyro calibration at boot and after reconnecting. It takes about 40 seconds at 50 Hz. The first 250 consecutive stationary filtered frames establish the boot baseline. It survives IÂ²C reconnections and lasts until reboot. Absolute structural Z is measured from +Z, and relative Z is the angle between the baseline and current vectors.

The tilt alarm uses absolute Z with the existing **1.00Â° enter**, **0.70Â° clear** and **2 s persistence**. Invalid frames interrupt the timer and retain the current alarm. The absolute and relative angle fields mark unavailable axes separately.

### LoRa v1 and OLED

X and Y keep the legacy roll and pitch conventions. Z carries **gyro-relative yaw** with the legacy sign. Gravity only provides the horizontal plane. Yaw starts at zero when a heading frame can initialize, can drift, and resets after an orientation outage. The packet layout, CRC, ACK, and field positions remain v1. An undefined roll or yaw clears its corresponding validity bit. The existing Master requires valid X/Y/Z and battery before uploading the measurement. Spatial inclination remains in `structuralTiltDegrees` and `relativeTiltDegrees` on the Node.

## Build, test and compare

```sh
arduino-cli compile --fqbn esp32:esp32:esp32 --warnings all Node
python tests/run_tests.py
python tests/benchmark_node.py --reference-repo ../read-value-mpu6050-sensor
```

The host tests use GCC or Clang with C++17. Use `--cxx` or `CXX` to select the compiler. The benchmark uses the companion repository's independent TOPCON fixture and emits `node-imu-benchmark.json`. [Benchmark results](tests/BENCHMARK_REPORT.md) Â· [Vendored source notice](Node/src/Imu/NOTICE.md)
