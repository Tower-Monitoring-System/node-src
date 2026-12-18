# Node reference-pipeline integration

**SIMULATED â€” NOT EXPERIMENTAL TOPCON GM-55 DATA**

The old Node cascade placed Kalman before Complementary, so it did not reproduce either reference fusion output. It used an automatically captured RAM-only baseline and compile-time accelerometer coefficients. Node now publishes a compile-time stage from the reference InclinationPipeline. It keeps its vibration detector, v1 gyro-relative yaw, 50 Hz task and alarm policy around that pipeline. Calibration uses the reference NVS record. The production stage is provisionally **Kalman Standalone** for static measurements. The repository and adjoining datasets identify the available comparison as synthetic, and the telemetry workbook does not provide paired TOPCON raw records with filter identity.

## Reproducible comparison

```sh
python tests/benchmark_node.py --reference-repo ../read-value-mpu6050-sensor
```

Two independently compiled executables receive the same seeded samples, timestamps, six-face and stationary gyro calibration, mounting, filter parameters and baseline conditions. Seed 302055 produced **73,095 compared frames** and **3,470,202 finite angle values** across the seven reference stages and the production output. Finite and unavailable fields matched, with a **0.000000Â° maximum difference** against a **0.000001Â° tolerance**. The comparison covers positive, negative and biaxial static postures, motion, vibration, heating, missing reads, injected IÂ²C errors, inversion and Euler poles. The 65-pair protocol includes 13 postures and five repetitions. Ancillary stress sessions use continuous samples or separate posture sets.

### Static noise, selected stage, 65 pairs per axis

| Mode and axis | MAE (Â°) | RMSE (Â°) | Maximum absolute error (Â°) | Bias (Â°) |
|---|---:|---:|---:|---:|
| Absolute X | 0.036059 | 0.036385 | 0.050507 | +0.036059 |
| Absolute Y | 0.004357 | 0.005454 | 0.017590 | +0.000906 |
| Absolute spatial Z | 0.023846 | 0.027919 | 0.045869 | +0.004911 |
| Relative X | 0.004374 | 0.005154 | 0.011680 | âˆ’0.000465 |
| Relative Y | 0.004779 | 0.006058 | 0.013069 | +0.001320 |
| Relative spatial Z | 0.004739 | 0.005546 | 0.013488 | +0.002015 |

Relative passes the three research thresholds on each axis. Absolute fails on X and spatial Z. Both modes pass the ideal static test. There are 6,474 valid of 6,500 scheduled static samples per axis (99.6% coverage) and every representative pair has enough coverage. The fault-injection session keeps 1,123/1,300 samples for each axis. Relative Z under vibration has **0.13194Â° RMSE**. During heating it has **0.08658Â° RMSE** and 5,978/6,000 valid samples. The clean 0.5Â° roll ramp settles within Â±2% in **0.54 s**. The noisy ramp with added linear acceleration does not establish sustained Â±2% settling in its five-second window.

## Resources and scope

- ESP32 Dev Module on Arduino ESP32 Core 3.3.11, compiled with all warnings enabled. **392,676 bytes flash (29%)**, **33,364 bytes static RAM (10%)**. The previous Node build used 354,352 and 31,380 bytes. The increases are 38,324 and 1,984 bytes.
- Host GCC C++17 `-O2` measured a weighted mean of approximately **0.85 Âµs/update** for Node and **0.73 Âµs/update** for the raw reference pipeline. The Node adapter is 1,544 bytes under the host ABI. These timings cover computation in the benchmark and exclude bus, NVS, FreeRTOS, OLED and LoRa delays.
- The checks exercise calibration CRC and deduplication, revision invalidation, failed write handling, reboot restore and IÂ²C reconnect, skipped deadlines, yaw at singularities and LoRa v1 packet parsing. The companion repository DSP, sensor runtime, dashboard and synthetic benchmark tests also pass.
- Changes are concentrated in `Node/src/Imu` (pipeline, CalibrationStore, baseline storage, sampler and publishing adapter), `Node/src/Sensors/Tower_Sensors.*` (console and snapshot service), `tests` and the README. The earlier independent cascade disappears from the Node adapter. ADC algorithms, transport code and OLED layout use their existing source.
- Required field verification includes IÂ²C timing, jitter and worst-case latency under simultaneous radio, display, ADC and NVS activity, per-device calibration, yaw drift and time-aligned TOPCON measurements. The provisional static selection and research thresholds need that evidence before assigning an experimental validation label.
