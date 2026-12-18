# Node

## MPU6050 production pipeline

The ESP32 WROOM reads the direct MPU6050 registers on IÂ²C1 at **GPIO18/19**, **400 kHz**, with hardware DLPF CFG 4. Its static FreeRTOS task targets **50 Hz** with a 20 ms release period and a 4 ms IÂ²C transaction timeout. Missed deadlines skip slots. LoRa, OLED, LM35, battery and relay use the existing loop. The loop consumes an atomic snapshot that expires after 100 ms.

The production path is **DLPF → sensor calibration → axis mapping → Complementary → Kalman → 10-sample vector Moving Average → absolute orientation → LoRa**. The Complementary stage uses α = 0.98 and calibrated gyro rates above 0.50°/s and the measured sample interval. With lower rates, unavailable gyro data or an unconfirmed bias, Kalman receives the normalized accelerometer vector directly. The final normalized gravity vector gives roll, pitch and spatial tilt. Kalman retains the reference conversion of Q = 0.001 and R = 0.03. Set `kUseComplementaryGravity` to `false` in [Config.h](Node/src/Imu/Config.h) to use the previous pipeline throughout.

The fixed-size window starts with 10 usable observations. After a short transport gap, a fresh sample can resume a full window if it arrives within 100 ms of the last observation and its gravity direction agrees within 1°. Failed slots remain unavailable. A larger change or longer gap refills the window. The driver can recover a running sensor after up to three failed polls by checking its configuration in the returning read. Persistent errors or a reset sensor trigger reinitialization. Per-axis LoRa validity applies to the published angles.

The Node dashboard records an installation baseline for transfer to Google Apps Script. Google Apps Script uses it for relative inclination, thresholds, statistics and alarms.

### Calibration and NVS

Use a 115200 baud Serial Monitor with newline termination.

- **Calibrate** confirms gyro bias from 2,000 accepted stationary samples in the installed orientation, about 40 seconds at 50 Hz. The Node records the mean internal MPU6050 temperature. After reboot, the saved gyro bias remains provisional until a fresh manual calibration. A transient I²C disconnect preserves the bias already confirmed in that session.
- The standard procedure and primary benchmark use gyro calibration and raw accelerometer data. Legacy measured diagonal profiles are still supported through `IMU ACC bx by bz sx sy sz`. The running firmware skips six-face matrix profiles. A baseline from another accelerometer profile or mounting is ineligible.
- `IMU STATUS` reports live die temperature, gyro calibration temperature and the confirmed baseline's mean, min and max die temperature. `IMU MOUNT ON` aligns raw acceleration, gyro, output angles and temperature by sequence.

### Mounting verification

The verified mounting maps Node axes to Sensor `(+1, -2, -3)`. Use `IMU MOUNT ON` and `IMU MOUNT OFF` to log raw, calibrated and remapped vectors plus the filtered absolute angles. [Physical verification procedure](docs/MPU6050_MOUNTING.md)

### LoRa v1 and OLED

OLED, the dashboard and LoRa v1 use X for roll, Y for legacy pitch and Z for absolute spatial tilt (0–180°). Spatial tilt is the angle between the filtered gravity vector and the upright axis. It is available when the gravity estimate is ready, including before gyro calibration. LoRa retains its v1 packet format. Consumers that display historical Z should distinguish earlier azimuth readings from spatial tilt in this firmware.

## Commission the baseline over the maintenance dashboard

1. Fix the enclosure on the tower. Hold the GPIO23 button for 2 seconds to turn on the access point. A short press still wakes the OLED.
2. Connect to `Tower-Node-01` for Node ID 1 and open `http://192.168.4.1`. Edit the SSID prefix and fixed AP passphrase in [MaintenanceConfig.h](Node/src/WebDashboard/MaintenanceConfig.h), then rebuild and flash the Node.
3. Run **Calibrate** while the Node is stationary in its final mounting. After calibration succeeds, **Set baseline** becomes available if the Node has no compatible saved baseline.
4. Select **Set baseline** and hold the Node still. The precheck has a 10-second timeout and collection needs 1,500 consecutive samples (about 30 seconds). The sampler checks gyro rate, raw dispersion and directional drift between short segments. If capture fails, check the installation and retry **Set baseline**. **Cancel** stops capture before saving. **Clear** explicitly removes the gyro bias and baseline.
5. Read the confirmed Baseline X/Y/Z on the dashboard. Google Apps Script calculates relative tilt using X/Y and the configured baseline X/Y. Baseline Z shows the absolute spatial tilt of the averaged baseline pose.
6. Hold GPIO23 for 2 seconds again to turn Wi-Fi off.

Dashboard roll, pitch, spatial tilt and the live chart are available with valid MPU6050 samples. A compatible CRC-checked baseline is restored from NVS after reboot and remains confirmed across I²C recovery. Apps Script uses its separately confirmed X/Y baseline for relative tilt and alarms. [Capture settings](Node/src/Imu/BaselineCapture.h) · [Relative tilt benchmark](tests/RELATIVE_BENCHMARK_REPORT.md)

While Wi-Fi owns ADC2, the Node pauses LM35 and battery measurements. The existing relay state is retained, and a scheduled telemetry cycle that needs a fresh battery reading can be skipped. With Wi-Fi off, ADC2 restarts from fresh data. [ESP32 ADC2 limitation](https://docs.espressif.com/projects/esp-idf/en/latest/esp32/api-reference/peripherals/gpio.html)

## Build and verify

```sh
arduino-cli compile --fqbn esp32:esp32:esp32 --warnings all Node
python tests/run_tests.py
node tests/test_dashboard.js /path/to/chromium
python tests/benchmark_node.py --reference-repo ../read-value-mpu6050-sensor
```

The filter benchmark replays the companion synthetic fixture at `32a1d6a` through both processing paths with identical calibration and timestamps. To reproduce the earlier calibration benchmark, pass `--before-repo` with a source archive or checkout of Node at `069b83b`. A C++17 compiler is required. Specify it with `--cxx` or `CXX`. [Benchmark procedure and results](tests/BENCHMARK_REPORT.md)

The Complementary and Kalman implementations and sensor calibration were imported from `read-value-mpu6050-sensor` revision `32a1d6a`. The upstream license is in [LICENSE.reference-imu](Node/src/Imu/LICENSE.reference-imu).
