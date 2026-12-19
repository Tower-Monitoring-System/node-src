# Absolute tilt and endurance benchmarks

**Evidence: simulated MPU6050 input.** The replays use the companion fixture at `32a1d6a`. Comparisons share raw frames and timestamps.

## Gyro-only validation

Thirteen poses × five repeats using 2,000 stationary gyro samples and raw acceleration. The last two seconds of each hold follow a five-second settle. LoRa results include encoding, CRC validation, and decode. The compared builds shared 6,487 valid frames out of 6,500 for seed 302055 and 6,478 for seed 302056. Seed 302055 errors in degrees:

| Angle and path | MAE | RMSE | Max absolute | Bias | SD | Peak-to-peak |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| Roll X direct, paired | 0.32384 | 0.32387 | 0.33294 | 0.32384 | 0.00477 | 0.02141 |
| Pitch Y direct, paired | 0.46190 | 0.46197 | 0.47827 | 0.46190 | 0.00775 | 0.03519 |
| Spatial Tilt Z direct, paired | 0.34729 | 0.39301 | 0.57407 | 0.26386 | 0.29354 | 0.94149 |
| Roll X LoRa, paired | 0.32385 | 0.32388 | 0.33340 | 0.32385 | 0.00480 | 0.02160 |
| Pitch Y LoRa, paired | 0.46193 | 0.46200 | 0.47880 | 0.46193 | 0.00776 | 0.03530 |
| Spatial Tilt Z LoRa, paired | 0.34724 | 0.39295 | 0.57436 | 0.26388 | 0.29343 | 0.94166 |
| Roll X direct, per frame | 0.32383 | 0.32410 | 0.36260 | 0.32383 | 0.01313 | 0.08342 |
| Pitch Y direct, per frame | 0.46191 | 0.46213 | 0.52094 | 0.46191 | 0.01435 | 0.10729 |
| Spatial Tilt Z direct, per frame | 0.34780 | 0.39320 | 0.59630 | 0.26402 | 0.29140 | 0.98992 |
| Roll X LoRa, per frame | 0.32385 | 0.32413 | 0.36000 | 0.32385 | 0.01356 | 0.08000 |
| Pitch Y LoRa, per frame | 0.46193 | 0.46217 | 0.52000 | 0.46193 | 0.01468 | 0.11000 |
| Spatial Tilt Z LoRa, per frame | 0.34771 | 0.39310 | 0.60000 | 0.26392 | 0.29136 | 0.99000 |

Uncorrected accelerometer bias dominates absolute error. All three absolute angle estimates exceeded the targets. [Baseline-relative results](RELATIVE_BENCHMARK_REPORT.md)

## Historical six-face benchmark

Seed 302055, 65 static pairs per axis.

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

Matrix calibration reduced simulated vibration RMSE for spatial tilt from 0.04056° to 0.02182°. Updated I²C recovery improved valid coverage:

| Simulated fault scenario | Original valid slots | Updated, legacy calibration | Updated, six-face matrix |
|---|---:|---:|---:|
| Periodic I²C errors, seed 302055 | 782/1,300 | 1,169/1,300 | 1,169/1,300 |
| Periodic I²C errors, seed 302056 | 793/1,300 | 1,171/1,300 | 1,171/1,300 |
| Controlled outages, seed 302055 | 727/1,300 | 973/1,300 | 973/1,300 |

One- and three-slot outages resumed on the first healthy slot. Twelve-slot outages needed nine additional slots. In the gyro-only dynamic replay, Complementary reduced spatial tilt RMSE from 0.51936° to 0.51615°. The two filter paths matched during stationary heating and vibration. In the historical matrix-calibrated comparison, Complementary reached 10% of a clean step in 0.14 s versus 0.16 s without Complementary. Both settled within 2% in 0.64 s.

## Thermal and 72-hour replay

| Simulated die temperature | Roll RMSE | Legacy pitch RMSE | Spatial tilt RMSE |
|---|---:|---:|---:|
| 25 °C | 0.32192° | 0.46372° | 0.54339° |
| 30 °C | 0.35320° | 0.50688° | 0.59601° |
| 35 °C | 0.38368° | 0.54567° | 0.64503° |
| 40 °C | 0.41148° | 0.58435° | 0.69211° |

A continuous replay produced 12,955,527 valid outputs over 12,960,000 slots (99.9655%), with 144 injected I²C fault bursts and one simulated reboot. The baseline survived every checkpoint. Recovery lost at most nine healthy slots. A 0.50° step reached 90% in 0.36 s. At matched temperature, slow +0.30°/+0.20° tilt measured +0.30476°/+0.19955°.

## Thermal correction experiment

Seed 302055, same 72-hour replay. The fixture correction uses the synthetic model's known slopes.

| Angle | MAE uncorrected → fixture-corrected | RMSE uncorrected → fixture-corrected | Max uncorrected → fixture-corrected | Peak-to-peak uncorrected → fixture-corrected |
| --- | ---: | ---: | ---: | ---: |
| Roll X | 0.36846 → 0.32459° | 0.36958 → 0.32487° | 0.46963 → 0.39475° | 0.61230 → 0.55203° |
| Pitch Y | 0.52703 → 0.46599° | 0.52838 → 0.46618° | 0.64691 → 0.53125° | 0.23955 → 0.13160° |
| Spatial Tilt Z | 0.60082 → 0.52846° | 0.60293 → 0.52909° | 0.75939 → 0.61223° | 0.63154 → 0.50878° |

Coverage and the 0.36 s step response were preserved. Absolute errors still exceed targets. Production correction remains disabled pending [physical validation](../docs/MPU6050_FIELD_VERIFICATION.md).
