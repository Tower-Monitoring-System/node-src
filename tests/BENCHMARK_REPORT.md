# MPU6050 production pipeline benchmark

**SIMULATED — NOT EXPERIMENTAL TOPCON GM-55 DATA**

The before build at `7627f4a` publishes Kalman Standalone. The new build publishes the normalized mean of 10 consecutive Kalman gravity vectors. Both use the same 50 Hz acquisition, DLPF CFG 4, mounting `(1, -2, -3)` and calibration. The Kalman source matches companion revision `32a1d6a` where Q = 0.001 and R = 0.03.

## Reproduce

Use a previous Node checkout or source archive and the companion synthetic fixture at `32a1d6a`.

~~~sh
python tests/benchmark_node.py --reference-repo ../read-value-mpu6050-sensor --before-repo /path/to/node-src-before
~~~

The two builds receive the same seeded raw sensor streams and timestamps. The fixture preparation is preserved and treated as ordinary absolute orientation input. The JSON includes per-scenario and common-valid-sample statistics.

## Absolute angle accuracy and stability

Seed `302055`, 65 static posture pairs per axis. Values are in degrees. SD and peak-to-peak describe error against simulated truth.

| Axis | Version | MAE | RMSE | Max absolute | SD | Peak-to-peak |
|---|---|---:|---:|---:|---:|---:|
| Roll | Before | 0.03305 | 0.03341 | 0.04345 | 0.00492 | 0.02494 |
| Roll | After | 0.03299 | 0.03334 | 0.04296 | 0.00488 | 0.02372 |
| Pitch | Before | 0.00442 | 0.00557 | 0.01815 | 0.00554 | 0.02652 |
| Pitch | After | 0.00433 | 0.00541 | 0.01741 | 0.00536 | 0.02553 |
| Spatial tilt | Before | 0.02163 | 0.02519 | 0.04240 | 0.02494 | 0.08206 |
| Spatial tilt | After | 0.02138 | 0.02484 | 0.04276 | 0.02464 | 0.08137 |

Pitch meets the 0.010° MAE, 0.015° RMSE and 0.030° maximum-error targets in both builds. Roll and spatial tilt exceed them in both builds. All three axes meet the targets in the ideal static scenario. The synthetic profile includes cross-axis response, temperature sensitivity and sensor noise. Averaging attenuates variation, while the static roll bias remains about 0.033°. This benchmark does not isolate each modeled effect's contribution to that bias.

| Spatial tilt scenario | Version | MAE | RMSE | Max absolute | SD | Peak-to-peak |
|---|---|---:|---:|---:|---:|---:|
| Vibration | Before | 0.09842 | 0.11429 | 0.22698 | 0.10812 | 0.38189 |
| Vibration | After | 0.03572 | 0.04056 | 0.08887 | 0.02171 | 0.12623 |
| Temperature change | Before | 0.04816 | 0.05206 | 0.11379 | 0.01990 | 0.12858 |
| Temperature change | After | 0.04803 | 0.05081 | 0.09975 | 0.01660 | 0.10592 |
| Noisy ramp | Before | 0.06808 | 0.14841 | 0.90936 | 0.13232 | 0.92029 |
| Noisy ramp | After | 0.05572 | 0.09832 | 0.53597 | 0.08124 | 0.53896 |
| Injected I²C errors | Before | 0.02702 | 0.03345 | 0.12154 | 0.03199 | 0.19040 |
| Injected I²C errors | After | 0.02383 | 0.02864 | 0.09023 | 0.02729 | 0.13552 |

## Response and sample availability

On the clean 0.5° roll ramp, the 90% crossing moves from 0.36 s to 0.46 s and sustained ±2% settling moves from 0.54 s to 0.64 s. The 10-sample average at a 20 ms period has a nominal small-signal delay of 90 ms. Neither build sustains settling within the 5 s noisy ramp.

| Scenario | Scheduled slots | Missing inputs | Injected I²C errors | Spatial tilt unavailable before | Spatial tilt unavailable after |
|---|---:|---:|---:|---:|---:|
| Static | 6,500 | 13 | 0 | 26 | 143 |
| Vibration | 600 | 0 | 0 | 0 | 0 |
| Temperature change | 6,000 | 11 | 0 | 22 | 110 |
| Noisy ramp | 250 | 1 | 0 | 2 | 10 |
| Injected I²C errors | 1,300 | 5 | 126 | 177 | 518 |

After a discontinuity the Node refills its window before publishing. Under injected I²C errors, the previous build retains 13 representative posture pairs. The new build has zero pairs meeting the 80% slot coverage criterion, so the fault accuracy table above uses individual finite samples in both builds.

## Gyro-relative yaw

The yaw fixture rotates at +15°/s about the world vertical for 2 s, which corresponds to −30° in the LoRa convention. Each build reports all 100 measurements. The reference is the prescribed yaw trajectory. Structural baseline-relative inclination is handled by Google Apps Script.

| Build | MAE (°) | RMSE (°) | Max absolute yaw error (°) |
|---|---:|---:|---:|
| Before | 1.05e-06 | 1.55e-06 | 5.30e-06 |
| After | 1.36e-06 | 1.74e-06 | 4.20e-06 |

## Execution time and memory

ESP32 Dev Module with Arduino ESP32 Core 3.3.11 and all warnings enabled.

| Resource | Before | After | Saved |
|---|---:|---:|---:|
| Flash | 387,800 B | 380,128 B | 7,672 B |
| Static RAM | 32,780 B | 32,012 B | 768 B |
| Orientation object, host ABI | 1,056 B | 240 B | 816 B |

The C++17 GCC `-O2` host runner timed each orientation update over 86,795 frames per version. Mean time moved from 1.613 µs to 0.934 µs. The largest observed host times were 196.3 µs and 137.5 µs. These are host elapsed measurements with scheduler effects. ESP32 execution time, jitter and stack high-water mark still need measurement on hardware.

Host tests cover signed mounting, positive and negative biaxial inclination, roll wrapping, window restart, yaw across gaps and singularities, LoRa v1 DATA and ACK parsing, 50 Hz timing, calibration NVS and I²C recovery. The Node loop also runs with mocked OLED, battery, LM35 and relay. Reception by the physical Master, yaw drift and paired TOPCON measurements still require field verification.
