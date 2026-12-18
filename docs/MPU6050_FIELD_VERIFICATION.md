# MPU6050 field verification

Record physical measurements on the mounted enclosure with a calibrated independent reference. The host benchmarks are simulated. Use a fixture for deliberate power cuts, sensor disconnects and controlled motion.

## Record the Node and the reference

1. Record the Git revision, board and MPU6050 serials, mount orientation, coefficients source, TOPCON setup and uncertainty, and the temperatures at gyro calibration and baseline. Mark Node X, Y and upward Z. Verify signs using [the mounting procedure](MPU6050_MOUNTING.md). Use the firmware's Roll X and Pitch Y signs when transcribing the instrument.
2. Connect the diagnostic UART at 115200 baud and close Serial Monitor for exclusive port access. Install [pyserial](https://pypi.org/project/pyserial/) for live capture. Start the collector using your port. Duration is in seconds and includes any reconnects.

   ~~~powershell
   python -m pip install pyserial
   python tools/capture_mpu6050.py --port COM6 --seconds 3600 --out captures/field-1h
   ~~~

   - **serial.tsv** preserves timestamped firmware messages, including sample groups, LoRa snapshot and ACK lines, and boot diagnostics. The collector requests the existing mount trace again after several seconds without trace output. It never sends calibration or baseline commands.
   - **imu.csv** has Node uptime, sequence, status, die temperature, temperature at gyro calibration, raw and calibrated Sensor vectors, mounted Node vectors, gyro bias applied, unfiltered angles and final angles. Empty cells are unavailable readings. The UART captures up to 10 groups/s from the 50 Hz sampler. `boot_epoch` identifies a detected boot transition. A sequence gap in this file alone cannot distinguish UART decimation from an acquisition fault. Review the raw log and `IMU STATUS` for sampler diagnostics.
   - The timestamp is when the host received the UART header. Use Node `sample_us` for intervals within one boot. For precision measurement of 50 Hz scheduler jitter, instrument the firmware release and completed I²C read with a timer trace or a hardware logic analyzer. USB receipt spacing cannot measure sampling jitter. Measure free and minimum heap and Watchdog behavior with an ESP32 instrumented build and capture its reset reason. Record this separately from the normal diagnostic run.

3. Synchronize the PC and instrument clocks. Record independent instrument readings and their stable hold intervals in UTC. Leave margins at both ends for fixture settling, instrument integration and reception latency. Export one row per non-overlapping measured hold. Use the reference instrument reading in Node axes rather than only the commanded fixture setting.

   ~~~csv
   label,start_utc,end_utc,roll_x_deg,pitch_y_deg
   rep1_xplus030,2026-12-18T12:00:05Z,2026-12-18T12:00:07Z,0.300,0.000
   ~~~

   The values above show the format only. Replay the original serial log to attach independent references after the session. The script pairs only groups inside each declared interval. Use hardware synchronization before applying a time join to a moving reference.

   ~~~powershell
   python tools/capture_mpu6050.py --input captures/field-1h/serial.tsv --reference survey-windows.csv --out captures/field-1h-paired
   ~~~

4. Log the actual received frames on Master with message ID, arrival time, raw or decoded X/Y/Z, validity flags and CRC result. Use message ID to compare with corresponding Node `SNAP` and `ACK` events. Count duplicate retransmits separately from new messages. Keep the UART log to check that reported angle gaps coincide with invalid samples.

## Hardware test matrix

| Test | Procedure | Record |
|---|---|---|
| 13 poses × 5 repeats | After recording baseline, test (0°, 0°), (±0.30°, 0°), (0°, ±0.30°), (±1.00°, 0°), (0°, ±1.00°) and all four sign combinations of (±0.20°, ±0.20°). Use an independent reference and wait for settling at each pose. | Retain every valid sample in each hold. Compare all valid samples and separately one representative value per hold. Report MAE, RMSE, maximum absolute error, bias, sample standard deviation, peak-to-peak and coverage for each direct and LoRa angle. |
| Thermal plateaus and repeated cycles | Keep the mounting pose fixed and verify it with the instrument throughout. Log stabilized die-temperature plateaus near 25, 30, 35 and 40°C, then reverse the ramp. Repeat the heat/cool cycle. Record ambient temperature separately. | Compare raw gyro mean only during stationary reference holds. Compare changes in calibrated acceleration, unfiltered and filtered angles between holds. At common temperatures, compare heating and cooling legs to identify hysteresis. Keep commissioning conditions and evaluation sessions independent before considering a fitted compensation. |
| Long run | For 1, 6, 24, 48 and 72 h checkpoints include a stationary hold, a mild vibration phase and a slow measured tilt. Track one stable reference throughout. A 72 h capture can supply all five elapsed checkpoints. | For each checkpoint record valid coverage, baseline identity, temperature, drift rate, RMS error and peak deviation. Record prescribed slow-motion start/reference and when live and Master readings reach 90% and then stay within the declared settling band. Record reset logs, minimum free heap and timer trace separately. |
| Power and MPU I²C | On the fixture, record the saved baseline. Power-cycle in normal operation, then separately interrupt a run during gyro collection and another during baseline collection or persistence. Disconnect and reconnect MPU6050 on the fixture. | Record the saved baseline after recovery and first valid fresh output. Verify the previous confirmed baseline survives until a new baseline is confirmed and committed. Verify unconfirmed gyro remains in fallback after reboot or sensor disconnect. Check for stale Master angles and look for discontinuities at the return to valid data. |
| Wi-Fi AP and LoRa | Open and close the maintenance AP using the normal button. Repeat after a reboot. Record `IMU STATUS`, Dashboard state, Node `SNAP`/`ACK` logs and Master arrivals. | Check that the AP can be started manually and battery/LoRa sampling resumes after AP shutdown. Check X/Y/Z validity and the existing LoRa packet version after each reset. |

For relative inclination, compute the angle between independently reconstructed unit vertical vectors at the baseline and at each measured pose using `atan2(|g0 × g|, g0 · g)`. Keep relative angle distinct from absolute Spatial Tilt Z and score against the same two reference poses.
