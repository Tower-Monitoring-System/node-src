# Node absolute-orientation regression report

**SIMULATED — NOT EXPERIMENTAL TOPCON GM-55 DATA**

The ESP32 WROOM acquires direct MPU6050 register samples every 20 ms on GPIO18/19 at 400 kHz. The hardware DLPF, six-face accelerometer and stationary gyro calibration, signed mounting `(1, -2, -3)`, filter implementations and Kalman Standalone parameters match the pre-refactor build. The Node publishes current filtered orientation. LoRa v1 uses roll for X, legacy pitch for Y and gyro-relative yaw for Z. The structural baseline and inclination alarms belong to Google Apps Script.

## Compare against the reference and the previous Node

Use a C++17 compiler and the adjacent reference checkout at revision `32a1d6a`. The optional comparison source is a checkout or archive of `node-src` at `cf87ef3`.

~~~sh
python tests/benchmark_node.py --reference-repo ../read-value-mpu6050-sensor --before-repo /path/to/node-src-before
~~~

The executables receive the same timestamped, seeded samples and independently derive accelerometer coefficients and gyro bias. The generator's warm-up and scored measurements are unchanged. All comparisons use absolute orientation. The sweep covers signed and biaxial postures, motion, vibration, temperature, missing reads, injected I²C errors and Euler poles.

| Compared with Node | Frames | Finite values | Maximum difference |
|---|---:|---:|---:|
| Reference, selected roll, pitch and spatial tilt | 85,895 | 255,900 | 0° |
| Previous Node, absolute angles plus legacy pitch and yaw | 85,895 | 426,254 | 0° |

Unavailable values matched as well. The tolerance was 0.000001°. Each comparison includes 12,800 stationary warm-up frames. Spatial tilt is a diagnostic value.

## Accuracy against the synthetic fixture

Selected-stage absolute orientation, 65 static posture pairs per axis.

| Axis | MAE (°) | RMSE (°) | Maximum absolute error (°) |
|---|---:|---:|---:|
| Roll | 0.03305 | 0.03341 | 0.04345 |
| Pitch | 0.00442 | 0.00557 | 0.01815 |
| Spatial tilt | 0.02163 | 0.02519 | 0.04240 |

Pitch meets the 0.010° MAE, 0.015° RMSE and 0.030° maximum-error targets. Roll and spatial tilt exceed them. All three axes pass the ideal static case. Spatial tilt under vibration has 0.09842° MAE, 0.11429° RMSE and 0.22698° maximum error. The clean roll step settles within ±2% in 0.54 s. The noisy ramp does not establish sustained ±2% settling in its five-second window.

## Firmware build and regression coverage

ESP32 Dev Module with Arduino ESP32 Core 3.3.11 and all warnings enabled.

| Resource | Before (`cf87ef3`) | After | Saved |
|---|---:|---:|---:|
| Flash | 394,648 B | 387,800 B | 6,848 B |
| Static RAM | 33,756 B | 32,780 B | 976 B |

The host tests cover the 24 right-handed mappings, direct acquisition and DLPF, signed and biaxial angles, yaw singularities, LoRa v1 parsing and flags, 50 Hz deadline and freshness handling, I²C recovery, calibration persistence and failed-write rollback. The real sketch runs against mocked hardware to exercise OLED button and sleep behavior, LM35, battery and overtemperature relay protection.

The build was tested on the computer. Hardware verification still includes worst-case timing with simultaneous LoRa/OLED/ADC/NVS activity, per-sensor calibration, overtemperature cut-in and recovery, yaw drift, and paired TOPCON reference measurements.

A separate mock run reproduced a pre-existing LM35 behavior in the earlier build. After a prolonged ADC fault, temperature stayed invalid and the relay stayed energized through 2.6 seconds of valid ADC readings. The LM35 processing and relay code are unchanged in this refactor.

The test runner also passed on the host with extensionless executable names. Fixture sources use a separate directory from the executables.
