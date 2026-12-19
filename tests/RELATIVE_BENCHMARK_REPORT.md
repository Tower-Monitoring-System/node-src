# Baseline-relative tilt benchmark

**Evidence: simulated MPU6050 input.** The fixture provides independent reference poses. Each session uses 2,000 stationary gyro samples, 1,500 baseline samples, and raw acceleration. One paired estimate uses the mean gravity direction over the final two stable seconds. The LoRa path reconstructs direction from quantized Roll X and Legacy Pitch Y. The score is the angle between baseline and current gravity vectors.

## 65 pairs from a level origin

Five repeats at each of 13 poses. The set includes level, ±0.30° and ±1.00° on each axis, and the four ±0.20° biaxial combinations. Results match between `f9d5763` and the recovery revision. Errors are in degrees.

| Seed | Path | MAE | RMSE | Max absolute | Bias | SD | Peak-to-peak |
| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: |
| 302055 | Direct, 65 pairs | 0.00674 | 0.00818 | 0.01792 | 0.00430 | 0.00701 | 0.02917 |
| 302055 | LoRa v1, 65 pairs | 0.00675 | 0.00819 | 0.01846 | 0.00428 | 0.00704 | 0.02961 |
| 302055 | Direct, 6,487 shared frames | 0.01234 | 0.01550 | 0.06050 | 0.00501 | 0.01467 | 0.10031 |
| 302055 | LoRa v1, 6,487 shared frames | 0.01265 | 0.01588 | 0.05959 | 0.00503 | 0.01506 | 0.09945 |
| 302056 | Direct, 65 pairs | 0.00601 | 0.00781 | 0.02533 | 0.00462 | 0.00634 | 0.03178 |
| 302056 | LoRa v1, 65 pairs | 0.00596 | 0.00779 | 0.02527 | 0.00460 | 0.00634 | 0.03109 |
| 302056 | Direct, 6,478 shared frames | 0.01232 | 0.01515 | 0.05270 | 0.00558 | 0.01409 | 0.09366 |
| 302056 | LoRa v1, 6,478 shared frames | 0.01251 | 0.01549 | 0.04980 | 0.00558 | 0.01445 | 0.09244 |

Paired estimates meet the 0.010° MAE, 0.015° RMSE, and 0.030° maximum targets. Individual frames exceed all three thresholds. Fixed-pose heating from 25 to 40 °C produced peaks of 0.17728° and 0.18315° across the two seeds.

## Historical 195-pair comparison

Fifteen sessions × thirteen poses with an off-level origin. The changes preserved static accuracy against `f0aef7c` while rejecting slow motion, short vibration bursts, and acquisition errors during capture.

| Seed | Direct MAE / RMSE / max | LoRa MAE / RMSE / max | Valid frames |
|---|---|---|---|
| 302055 | 0.00644° / 0.00822° / 0.02580° | 0.00643° / 0.00820° / 0.02507° | 19,458/19,500 |
| 302056 | 0.00572° / 0.00751° / 0.02727° | 0.00569° / 0.00747° / 0.02724° | 19,456/19,500 |

The 0.50° step reached 10% in 0.04 s in both seeds and settled within ±2% in 1.58 s and 2.32 s. Per-frame LoRa maximum errors were 0.05823° and 0.05497°.

## Continuous replay

A simulated 72 hours at 50 Hz with thermal cycles, vibration, and motion produced 0.07139° MAE, 0.08256° RMSE, and 0.42635° maximum absolute error. Baseline identity held at the 1, 6, 24, 48, and 72 h checkpoints. [Absolute and environmental benchmark](BENCHMARK_REPORT.md#thermal-and-72-hour-replay)
