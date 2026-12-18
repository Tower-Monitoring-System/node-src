# Node MPU6050 pipeline benchmark

**SIMULATED â€” NOT EXPERIMENTAL TOPCON GM-55 DATA**

The same timestamped synthetic acquisitions and separately calibrated sensor coefficients feed both candidates. The compared Kalman Standalone output is the actual intermediate stage of the Node cascade. Both baselines use the same 250 accepted stationary frames. The companion fixture provides independent orientation and gyro motion. The static sets use 13 postures Ã— 5 repetitions, a five-second settling window, and two seconds of observations per representative pair. The reference is mathematical ground truth, with seed 302055. The stress results use sample-level errors. PASS requires 65 valid pairs and strict MAE < 0.010Â°, RMSE < 0.015Â° and Max Error < 0.030Â° on every axis.

| Dataset and spatial angle | Kalman Standalone MAE / RMSE / Max | Node cascade MAE / RMSE / Max |
|---|---:|---:|
| Static with noise, absolute Z | 0.02384Â° / 0.02792Â° / 0.04587Â° Â· FAIL | 0.02801Â° / 0.03269Â° / 0.05398Â° Â· FAIL |
| Static with noise, relative Z | 0.00507Â° / 0.00601Â° / 0.01404Â° Â· PASS | 0.01304Â° / 0.01634Â° / 0.03538Â° Â· FAIL |
| Vibration, relative Z | 0.11752Â° / 0.13198Â° / 0.24295Â° | 0.01169Â° / 0.01309Â° / 0.02454Â° |
| Transition with added linear acceleration, relative Z | 0.05606Â° / 0.19002Â° / 1.13872Â° | 0.03351Â° / 0.05425Â° / 0.26897Â° |

Both algorithms pass the ideal static set. For a clean 0.5Â° roll ramp, the Â±2% settling time from onset is **0.54 s** for Standalone and **2.06 s** for the cascade. The cascade reaches 90% at 0.32 s, compared with 0.36 s for Standalone, and takes longer to converge through the final few percent. With the acceleration pulse and sensor noise, neither traces a sustained final Â±2% band over the five-second window. The cascade trades longer settling for lower sample-level error in the disturbed cases.

The ESP32 Dev Module build used Arduino ESP32 Core 3.3.11 and reported **354,352 bytes of flash (27%)** and **31,380 bytes of static RAM (9%)**. Host coverage included direct registers and IÂ²C recovery, the required filter order, baseline retention, vibration and alarm persistence, an undefined roll/yaw at the pitch pole, v1 packet parsing, skipped slots, stale snapshots, sustained vibration with invalid tilt and recovery from gyro saturation. Hardware jitter under OLED and LoRa load, yaw drift in operation and accuracy against an actual TOPCON reference remain open measurements.

Generate the full XYZ metrics, counts and response diagnostics with `python tests/benchmark_node.py --reference-repo ../read-value-mpu6050-sensor`.
