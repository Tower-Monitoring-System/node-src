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

## Build an MPU6050 thermal profile

Bù nhiệt tắt mặc định. Xác nhận cảm biến và gá dùng để thu log là đúng cụm sẽ triển khai. Nếu thay MPU6050, xóa hồ sơ nhiệt trước khi sử dụng bo thay thế.

1. Thu bốn phiên UART riêng với bù nhiệt tắt, gồm **fit heating**, **fit cooling**, **check heating** và **check cooling**. Dùng các mức die 25/30/35/40°C hoặc vùng vận hành đã đo. Giữ nguyên góc và đối chiếu độc lập bằng TOPCON trong mỗi cửa sổ. Đặt nhãn khác nhau cho từng plateau trong một tệp. Giữ ít nhất 30 bản ghi hợp lệ và tránh thay đổi quá 0,50°C trong cửa sổ dùng để fit. Hai phiên kiểm định phải độc lập với hai phiên fit. Lưu log gốc và CSV ghép tham chiếu theo quy trình ở trên.
2. Chạy công cụ fit với nhiệt độ die tại mốc hiệu chuẩn accelerometer ban đầu. Công cụ fit sáu slope trong hệ Sensor, từ residual của accelerometer so với vector trọng lực tham chiếu và gyro thô khi gá đứng yên. Báo cáo có SHA-256 của bốn CSV và chỉ số trên từng phiên kiểm định. Tham số `--physical-captures` là xác nhận nguồn dữ liệu của người đo.

   ~~~sh
   python tools/fit_imu_temperature.py --sensor TOWER-01 --physical-captures --reference-c 25 --fit-heating fit-heat/imu.csv --fit-cooling fit-cool/imu.csv --check-heating check-heat/imu.csv --check-cooling check-cool/imu.csv --out thermal-candidate.json
   ~~~

3. `commissioning_candidate` chỉ đủ điều kiện để thử nghiệm tiếp. Dùng bản build nghiệm thu riêng với `kEnableTemperatureCompensation = true`, ghi lệnh `IMU THERMAL …` trong báo cáo, rồi khởi động lại và kiểm tra `IMU STATUS` có `thermalProfile=loaded`. Lệnh `IMU THERMAL CLEAR` xóa hồ sơ cho lần boot sau. Mỗi profile chỉ hoạt động với cấu hình accelerometer và trục khớp khi ghi. Hồ sơ không tự sao chép sang bo khác.
4. So sánh đầu ra **sau lọc** khi bật/tắt trên các phiên mới. Chạy tăng và giảm nhiệt khi gá đứng yên ít nhất hai lượt, thử 72 giờ và thử nghiêng chậm lẫn bước nghiêng ở các mức nhiệt giống nhau. So sánh MAE, RMSE, sai số cực đại, độ trôi, độ lệch chuẩn, đỉnh-đỉnh, đáp ứng bước và độ phủ dữ liệu trên cùng tư thế. Giữ bản tắt nếu góc tuyệt đối hoặc đáp ứng chuyển động suy giảm. Hồ sơ accelerometer mới làm baseline cũ không tương thích, nhưng vẫn giữ bản ghi cũ trong NVS cho đến khi bạn chủ động **Clear**.
