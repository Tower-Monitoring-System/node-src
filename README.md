# Node

## MPU6050 production pipeline

The ESP32 WROOM reads the direct MPU6050 registers on IÂ²C1 at **GPIO18/19**, **400 kHz**, with hardware DLPF CFG 4. Its static FreeRTOS task targets **50 Hz** with a 20 ms release period and a 4 ms IÂ²C transaction timeout. Missed deadlines skip slots. LoRa, OLED, LM35, battery and relay use the existing loop. The loop consumes an atomic snapshot that expires after 100 ms.

The production path is **DLPF → sensor calibration → axis mapping → Complementary → Kalman → 10-sample vector Moving Average → absolute orientation → LoRa**. The Complementary stage uses α = 0.98 and calibrated gyro rates above 0.50°/s and the measured sample interval. With lower rates, unavailable gyro data or an unconfirmed bias, Kalman receives the normalized accelerometer vector directly. The final normalized gravity vector gives roll, pitch and spatial tilt. Kalman retains the reference conversion of Q = 0.001 and R = 0.03. Set `kUseComplementaryGravity` to `false` in [Config.h](Node/src/Imu/Config.h) to use the previous pipeline throughout.

The fixed-size window starts with 10 usable observations. After a short transport gap, a fresh sample can resume a full window if it arrives within 100 ms of the last observation and its gravity direction agrees within 1°. Failed slots remain unavailable. A larger change or longer gap refills the window. The driver can recover a running sensor after up to three failed polls by checking its configuration in the returning read. Persistent errors or a reset sensor trigger reinitialization. Per-axis LoRa validity applies to the published angles at the first UART send. ACK retries preserve the v1 transaction and suppress retransmission of a pose if valid IMU data has been interrupted.

The Node dashboard records an installation baseline for transfer to Google Apps Script. Google Apps Script uses it for relative inclination, thresholds, statistics and alarms.

### Calibration and NVS

Use a 115200 baud Serial Monitor with newline termination.

- **Calibrate** confirms gyro bias from 2,000 accepted stationary samples in the installed orientation, about 40 seconds at 50 Hz. The Node records the mean internal MPU6050 temperature. After reboot, the saved gyro bias remains provisional until a fresh manual calibration. An isolated failed poll leaves the confirmed bias available. A full sensor disconnect returns to accelerometer-only measurement until the gyro is next calibrated while stationary.
- The standard procedure and primary benchmark use gyro calibration and raw accelerometer data. Legacy measured diagonal profiles are still supported through `IMU ACC bx by bz sx sy sz`. The running firmware skips six-face matrix profiles. A baseline from another accelerometer profile or mounting is ineligible.
- `IMU STATUS` reports live die temperature, gyro calibration temperature and the confirmed baseline's mean, min and max die temperature. `IMU MOUNT ON` aligns raw acceleration, gyro, output angles and temperature by sequence.

### Mounting verification

The verified mounting maps Node axes to Sensor `(+1, -2, -3)`. Use `IMU MOUNT ON` and `IMU MOUNT OFF` to log raw, calibrated and remapped vectors plus the filtered absolute angles. [Physical verification procedure](docs/MPU6050_MOUNTING.md)

## Commission the baseline over the maintenance dashboard

1. Fix the enclosure on the tower. Hold the GPIO23 button for 2 seconds to turn on the access point. A short press still wakes the OLED.
2. Connect to `Tower-Node-01` for Node ID 1 and open `http://192.168.4.1`. Edit the SSID prefix and fixed AP passphrase in [MaintenanceConfig.h](Node/src/WebDashboard/MaintenanceConfig.h), then rebuild and flash the Node.
3. Run **Calibrate** while the Node is stationary in its final mounting. After calibration succeeds, **Set baseline** becomes available if the Node has no saved baseline. Clear a previous record explicitly before commissioning a new one.
4. Select **Set baseline** and hold the Node still. The precheck has a 10-second timeout and collection needs 1,500 consecutive samples (about 30 seconds). The sampler checks gyro rate, raw dispersion and directional drift between short segments. If capture fails, check the installation and retry **Set baseline**. **Cancel** stops capture before saving. **Clear** explicitly removes the gyro bias and baseline.
5. Read the confirmed Baseline X/Y/Z on the dashboard. Google Apps Script calculates relative tilt using X/Y and the configured baseline X/Y. Baseline Z shows the absolute spatial tilt of the averaged baseline pose.
6. Hold GPIO23 for 2 seconds again to turn Wi-Fi off.

Dashboard roll, pitch, spatial tilt and the live chart are available with valid MPU6050 samples. A compatible CRC-checked baseline is restored from NVS after reboot and remains confirmed across I²C recovery. If the calibration frame changes, the stored pose is retained and kept ineligible until an operator chooses Clear. Apps Script uses its separately confirmed X/Y baseline for relative tilt and alarms. [Capture settings](Node/src/Imu/BaselineCapture.h) · [Relative tilt benchmark](tests/RELATIVE_BENCHMARK_REPORT.md)

Hold GPIO23 for two seconds to shut down the AP. Closing the browser tab leaves the AP running. While Wi-Fi owns ADC2, the Node pauses LM35 and battery measurements, leaves the divider off and retains the relay state. The Node retries a failed shutdown every 500 ms. After confirmed Wi-Fi shutdown, it starts a fresh LM35 window, measures the battery and starts a LoRa cycle ahead of the previous deadline. If the battery read fails, the Node makes one early retry after one second. If the LM35 alone stays unavailable, the Node can send a packet with valid voltage and orientation and marks temperature unavailable.

The LM35 on GPIO4 uses ADC2 at 0 dB and the battery divider on GPIO27 uses ADC2 at 12 dB. The firmware configures and calibrates the channels separately. ADC read errors are skipped, and the application still uses the board-specific LM35 and battery corrections. To verify the transition, check for `[WEB] AP off; ADC2 released`, `[LORA] ADC2 resumed`, then a snapshot with valid battery and temperature and an ACK. [ESP32 ADC2 sharing](https://docs.espressif.com/projects/esp-idf/en/v5.4.2/esp32/api-reference/peripherals/adc/adc_oneshot.html)

## Verify the installed Node

Run the host regressions with `python tests/run_tests.py` and the dashboard test with `node tests/test_dashboard.js <chromium>`. The firmware uses the ESP32 WROOM build target `arduino-cli compile --fqbn esp32:esp32:esp32 --warnings all Node`.

The [absolute angle report](tests/BENCHMARK_REPORT.md) covers the 65-pair replay and temperature/long-duration simulations. For measured UART, temperature and TOPCON data, follow the [field verification and capture procedure](docs/MPU6050_FIELD_VERIFICATION.md).

### MPU6050 thermal commissioning

Production thermal compensation is disabled pending independent field data. The fitter consumes raw stationary heat/cool captures and evaluates a separate pair of measured sessions. The commissioning path supports a versioned, CRC-checked NVS profile in sensor axes. [Capture, fit and validate a profile](docs/MPU6050_FIELD_VERIFICATION.md#build-an-mpu6050-thermal-profile)
