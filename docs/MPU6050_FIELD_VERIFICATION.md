# MPU6050 field validation

| Evaluation | Required evidence |
|---|---|
| Static error | Thirteen poses across five repeats with an independent calibrated reference. Per-pose and per-frame MAE, RMSE, maximum absolute error, bias, dispersion, and coverage for direct and LoRa estimates. |
| Thermal response | Fixed-pose heating and cooling holds near 25, 30, 35, and 40 °C. Die temperature, raw Sensor vectors, filtered angles, and matched-temperature hysteresis. |
| Endurance | Continuous acquisition with 1, 6, 24, 48, and 72 h checkpoints. Baseline identity, drift, step settling, coverage, minimum heap, watchdog events, and sample timing. |
| Recovery and delivery | Power loss during calibration, capture, and persistence, plus MPU6050 reconnection and AP shutdown. Saved baseline identity, first fresh output, and matching LoRa message ID and ACK. |

The UART trace captures at most ten sample groups per second, with boot-relative timestamps, sequence, status, die temperature, and raw and corrected vectors. Host timestamps support joins with stationary reference windows. Acquisition jitter requires instrumented sampling timestamps.

## Thermal profile acceptance

The fitter estimates six linear slopes from separate heating and cooling training sessions in Sensor coordinates. Accelerometer residuals use the independent gravity reference. Gyro residuals use stationary rates. Separate heating and cooling evaluation sessions quantify residual drift and angle error. A candidate profile requires physical data and preservation of filtered accuracy, coverage, and motion response. Profiles are bound to the sensor's calibration and mounting frame.
