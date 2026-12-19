# Tower Node

ESP32 inclinometer with MPU6050 acquisition, installation baseline capture, LM35 and battery monitoring, and LoRa v1 telemetry.

## Inclination pipeline

**DLPF CFG 4 → calibration → signed axis mapping → complementary filter → vector Kalman filter → 10-sample vector mean**

| Stage | Parameters and constraints |
|---|---|
| Acquisition | Dedicated 50 Hz task, 400 kHz I²C, 4 ms transaction timeout, 100 ms snapshot lifetime |
| Complementary | α = 0.98 above 0.50°/s with confirmed gyro bias and measured Δt. Near rest, Kalman receives the accelerometer vector directly to limit residual gyro drift. |
| Kalman | Q = 0.001 and R = 0.03 in degree-squared equivalents, converted to gravity tangent variance |
| Gyro calibration | 2,000 stationary samples. Reboot or full MPU6050 disconnect uses accelerometer-only estimation until bias confirmation. |
| Baseline | Mean gravity direction from 1,500 consecutive filtered samples. Segment dispersion and direction checks reject motion and gaps. A CRC-checked NVS record binds the baseline to the mounting and calibration frame. |

X is roll, Y is legacy pitch, and Z is absolute spatial tilt. Apps Script computes relative tilt from X/Y and its own confirmed baseline. [Coordinate conventions](docs/MPU6050_MOUNTING.md)

## Telemetry

The normal transmission period is 30 minutes. The first UART send uses a fresh snapshot. Retries preserve packet identity and suppress angle replay after an IMU interruption. The maintenance Wi-Fi AP shares ADC2 with LM35 and battery measurement. Confirmed AP shutdown restarts both ADC channels and triggers an early telemetry cycle.

## Verification

- [Absolute tilt, fault recovery, and 72-hour replay](tests/BENCHMARK_REPORT.md)
- [Baseline-relative tilt and LoRa quantization](tests/RELATIVE_BENCHMARK_REPORT.md)
- [Field and thermal validation criteria](docs/MPU6050_FIELD_VERIFICATION.md)

Benchmarks use simulated sensor inputs. Production thermal compensation is disabled pending independent physical validation.
