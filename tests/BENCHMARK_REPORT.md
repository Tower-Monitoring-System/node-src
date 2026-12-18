# MPU6050 six-face calibration and I²C recovery benchmark

**SIMULATED — NOT EXPERIMENTAL TOPCON GM-55 DATA**

The comparison uses the Node at `069b83b` and the synthetic fixture from `read-value-mpu6050-sensor` revision `32a1d6a`. Three configurations consume identical raw inputs and timestamps per seed. The original Node and the updated Node with legacy calibration use diagonal coefficients. The updated Node with matrix calibration uses all components of the same six independent calibration-face means.

~~~sh
python tests/benchmark_node.py --reference-repo ../read-value-mpu6050-sensor --before-repo /path/to/node-src-at-069b83b
python tests/benchmark_node.py --reference-repo ../read-value-mpu6050-sensor --before-repo /path/to/node-src-at-069b83b --seed 302056 --out heldout.json
~~~

Each comparison includes 93,120 orientation-update frames per configuration. The matrix is derived from calibration fixtures. The scored postures, vibration, thermal drift and fault streams are evaluated separately. Kalman Q/R, the 10-sample Moving Average, DLPF CFG 4 and the installed axis mapping are unchanged. On the physical unit, the matrix path becomes active after entering the measured six-face means with `IMU ACC6`.

## Absolute-angle accuracy

Seed `302055` and 65 static posture pairs per axis. All measurements are in degrees.

| Angle | Configuration | MAE | RMSE | Max absolute |
|---|---|---:|---:|---:|
| Roll | Original | 0.03299 | 0.03334 | 0.04296 |
| Roll | Updated, legacy calibration | 0.03300 | 0.03335 | 0.04296 |
| Roll | Updated, six-face matrix | 0.00426 | 0.00564 | 0.01823 |
| Pitch | Original | 0.00433 | 0.00541 | 0.01741 |
| Pitch | Updated, legacy calibration | 0.00439 | 0.00554 | 0.01856 |
| Pitch | Updated, six-face matrix | 0.00507 | 0.00608 | 0.01487 |
| Spatial tilt | Original | 0.02138 | 0.02484 | 0.04276 |
| Spatial tilt | Updated, legacy calibration | 0.02144 | 0.02488 | 0.04276 |
| Spatial tilt | Updated, six-face matrix | 0.00522 | 0.00697 | 0.01797 |

With the matrix, both seeds meet the 0.010° MAE, 0.015° RMSE and 0.030° maximum absolute error targets on posture pairs for all three angles. On the second seed, roll MAE/RMSE is 0.00523°/0.00637° and spatial tilt MAE/RMSE is 0.00545°/0.00728°. In the first seed, comparing only the 6,357 valid static slots shared across configurations, matrix roll MAE/RMSE is 0.01121°/0.01395° and spatial tilt is 0.01137°/0.01390°. The per-slot MAE for those two angles still exceeds 0.010° in both seeds.

Across the first seed's 600 vibration slots, spatial tilt RMSE improves from 0.04056° to 0.02182°. Clean-step settling stays at 0.64 s. For the noisy ramp with matrix calibration, time to 90% changes from 0.540 s to 0.601 s and the response has less overshoot. The short prescribed yaw rotation has the same error in the three configurations. That firmware revision carried gyro-relative yaw in LoRa v1 Z. The current revision carries absolute spatial tilt.

## Recovery and sample availability

The replay injects explicit I²C errors and measures the estimator from the first returned healthy frame. Hardware interaction is exercised separately in driver and sampler tests with mocked Wire.

| Simulated fault scenario | Original valid slots | Updated, legacy calibration | Updated, six-face matrix |
|---|---:|---:|---:|
| Periodic I²C errors, seed 302055 | 782/1,300 | 1,169/1,300 | 1,169/1,300 |
| Periodic I²C errors, seed 302056 | 793/1,300 | 1,171/1,300 | 1,171/1,300 |
| Controlled outages, seed 302055 | 727/1,300 | 973/1,300 | 973/1,300 |

Both updated modes resume on the first healthy slot after all one- and three-slot controlled outages in both seeds. Twelve-slot outages still require nine additional healthy slots after the first return. The firmware retains a full window only when the fresh observation is within 100 ms of the previous one and its gravity direction differs by at most 1°. Missing slots carry no angle. In the mocked driver, recovery after three failed polls verifies the acquisition configuration and reads the fresh sample in one transaction. A mismatch or a persistent fault invalidates the session and triggers a retry.

## Build and hardware scope

ESP32 Dev Module, Arduino ESP32 core 3.3.11, all warnings enabled.

| Resource | Before | After |
|---|---:|---:|
| Flash | 380,128 B | 383,152 B |
| Static RAM | 32,012 B | 32,316 B |

Host tests cover the diagonal and matrix NVS records, failed writes and CRC, six-face validation through Serial, the I²C driver and sampler, tilt windows, yaw, LoRa v1 packet parsing and the mocked hardware loop. The timing of the resumed transaction, bias over temperature, paired TOPCON accuracy and real Master reception still require hardware measurements.

## Dashboard baseline regression

The baseline and dashboard build was replayed using seed `302055` and the same fixture and models. All scored orientation, recovery, response and yaw metrics equal the recorded `60c2d35` results. For the matrix path across the 65 simulated static postures, roll MAE/RMSE are 0.00426°/0.00564°, pitch 0.00507°/0.00608° and spatial tilt 0.00522°/0.00697°. These results describe simulated absolute measurements.

Host tests also exercise the 1,500-sample capture with 50 Hz sampling, the ±180° boundary, invalid and duplicate samples, motion and timeout, AP cancellation, NVS failure and restore, and unchanged live angles. Chromium checks the UI in desktop and phone-sized viewports with a mocked HTTP API. Actual AP and ADC2 transitions, ESP32 timing, NVS power-loss recovery and LoRa reception still need verification on the unit.

## Spatial Tilt Z regression

The three-axis replay covered 92,220 frames per configuration. Across the shared scenarios, all absolute orientation, acquisition recovery and response metrics match the previous dashboard benchmark. The Node now exposes the existing absolute spatial tilt on Z. Host tests cover biaxial tilt, pure rotation about vertical, the ±90° pitch singularity, LoRa packet validity and compatibility with older baseline records.
