# Node

## MPU6050 production pipeline

The ESP32 WROOM reads the direct MPU6050 registers on IÂ²C1 at **GPIO18/19**, **400 kHz**, with hardware DLPF CFG 4. Its static FreeRTOS task targets **50 Hz** with a 20 ms release period and a 4 ms IÂ²C transaction timeout. Missed deadlines skip slots. LoRa, OLED, LM35, battery and relay use the existing loop. The loop consumes an atomic snapshot that expires after 100 ms.

The production path is **DLPF → sensor calibration → axis mapping → Kalman Standalone → 10-sample vector Moving Average → absolute orientation → LoRa**. The accelerometer vector is normalized before Kalman, then the mean of the Kalman gravity vectors is normalized before calculating roll, pitch and spatial tilt. Kalman uses the reference unit-gravity tangent conversion of Q = 0.001 and R = 0.03.

The fixed-size window starts with 10 usable observations. After a short transport gap, a fresh sample can resume a full window if it arrives within 100 ms of the last observation and its gravity direction agrees within 1°. Failed slots remain unavailable. A larger change or longer gap refills the window. The driver can recover a running sensor after up to three failed polls by checking its configuration in the returning read. Persistent errors or a reset sensor trigger reinitialization. Per-axis LoRa validity applies to the published angles.

The Node dashboard records an installation baseline for transfer to Google Apps Script. Google Apps Script uses it for relative inclination, thresholds, statistics and alarms.

### Calibration and NVS

Use a 115200 baud Serial Monitor with newline termination. The [six-face matrix procedure](docs/MPU6050_MOUNTING.md#fit-the-six-face-accelerometer-matrix) adds cross-axis correction after measuring all three raw axes on each face.

- `IMU STATUS` reports sensor freshness, accelerometer and gyro confirmation, the inclination state, calibration storage status and missed slots.
- `IMU ACC bx by bz sx sy sz` saves offsets (g) and scale coefficients measured for this MPU6050 in a six-face fixture in Sensor axes. At boot the Node validates and loads the compatible `imu-cal/coefficients` record. Until a valid accelerometer record is present, the provisional output uses identity correction and reports `uncalibrated`.
- Gyro bias is confirmed from 2,000 accepted stationary samples, about 40 seconds at 50 Hz. The Node reconfirms it after an I²C disconnect. Boot reads and queued calibration writes run outside the sampling task.

### Mounting verification

The verified mounting maps Node axes to Sensor `(+1, -2, -3)`. Use `IMU MOUNT ON` and `IMU MOUNT OFF` to log raw, calibrated and remapped vectors plus the filtered absolute angles. [Physical verification procedure](docs/MPU6050_MOUNTING.md)

### LoRa v1 and OLED

OLED and LoRa v1 use X for roll and Y for legacy pitch. LoRa Z carries gyro-relative yaw. Yaw integrates the calibrated gyroscope and uses the final gravity vector to project the heading onto the horizontal plane. It starts at a local reference and can drift. It is unavailable during window refill, while gyro calibration is unconfirmed or at a singularity. Absolute spatial tilt is available in the mounting diagnostic. The Master checks the individual validity flags before uploading measurements.

## Commission the baseline over the maintenance dashboard

1. Fix the enclosure on the tower. Hold the GPIO23 button for 2 seconds to turn on the access point. A short press still wakes the OLED.
2. Connect to `Tower-Node-01` for Node ID 1 and open `http://192.168.4.1`. Configure the SSID prefix and an optional private passphrase in [MaintenanceConfig.h](Node/src/WebDashboard/MaintenanceConfig.h). With the empty default, a temporary password is printed to Serial at 115200 each time the AP starts.
3. Run **Calibrate** when available and hold the Node still until **Set baseline** becomes enabled. A valid gyro bias is required. The accelerometer can use its existing calibration or the default correction.
4. Select **Set baseline**. The sampler checks calibrated raw acceleration, gyro rate and dispersion and accepts distinct, valid readings for about 30 s, or 1,500 samples at 50 Hz. **Cancel** can stop capture before the flash write. Motion, a long sample gap or leaving maintenance mode also aborts capture. A completed NVS write is required before the new reference is confirmed.
5. Copy the confirmed Apps Script values. If HTTP prevents Clipboard API access, the copy button selects the exact values for manual copy. Baseline Z is the gyro-relative yaw at capture and is for diagnostics. LoRa continues to use its existing absolute X/Y and gyro-relative Z conventions.
6. Hold GPIO23 for 2 seconds again to turn Wi-Fi off.

After a reboot the Node restores the saved reference. A changed mounting or effective accelerometer correction marks it for reconfirmation. Boot-time gyro calibration does not invalidate it. Collection and stability settings are in [BaselineCapture.h](Node/src/Imu/BaselineCapture.h).

While Wi-Fi owns ADC2, the Node pauses LM35 and battery measurements. The existing relay state is retained, and a scheduled telemetry cycle that needs a fresh battery reading can be skipped. With Wi-Fi off, ADC2 restarts from fresh data. [ESP32 ADC2 limitation](https://docs.espressif.com/projects/esp-idf/en/latest/esp32/api-reference/peripherals/gpio.html)

## Build and verify

```sh
arduino-cli compile --fqbn esp32:esp32:esp32 --warnings all Node
python tests/run_tests.py
node tests/test_dashboard.js /path/to/chromium
python tests/benchmark_node.py --reference-repo ../read-value-mpu6050-sensor --before-repo /path/to/node-src-before
```

The benchmark takes a checkout or source archive of the preceding Node firmware at `069b83b` and the companion synthetic fixture at `32a1d6a`. A C++17 compiler is required. Specify it with `--cxx` or `CXX`. [Benchmark procedure and results](tests/BENCHMARK_REPORT.md)

The Kalman implementation and sensor calibration were imported from `read-value-mpu6050-sensor` revision `32a1d6a`. The upstream license is in [LICENSE.reference-imu](Node/src/Imu/LICENSE.reference-imu).
