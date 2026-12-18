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

## Complementary Filter comparison

The production adapter and the Kalman-only control received the same raw frames, measured intervals and six-face accelerometer coefficients. The synthetic model generates reference poses separately from sensor noise and calibration. Pitch is scored in the same signed convention used on the OLED, Dashboard and LoRa v1. Errors across the ±180° boundary use the shortest angular difference.

```sh
python tests/benchmark_node.py --seed 302055 --out filter-302055.json
python tests/benchmark_node.py --seed 302056 --out filter-302056.json
python tests/benchmark_node.py --seed 302057 --out filter-302057.json
```

The initial replay used upstream α = 0.98 after gyro confirmation on every eligible frame. In seed `302055`, spatial-tilt RMSE during the thermal ramp rose from 0.02328° to 0.19455°. The production adapter uses the same estimator during rotation above 0.50°/s, with the accelerometer-only observation near stationarity. After a missing interval it reseeds from the next valid gravity vector. Dynamic acceleration retains the existing validity policy. The Complementary output carries temporal correlation into Kalman, so the two stages were evaluated together for lag and bias. Both paths share the same Kalman Q/R and the same Moving Average.

Each seed contains 65 static posture estimates for each angle. Both paths reached all three targets on these estimates in all three seeds. Seed `302055` results in degrees:

| Angle | MAE | RMSE | Max absolute |
|---|---:|---:|---:|
| Roll X | 0.00426 | 0.00564 | 0.01823 |
| Pitch Y | 0.00507 | 0.00608 | 0.01487 |
| Spatial Tilt Z | 0.00522 | 0.00697 | 0.01797 |

The same seed's shared valid 50 Hz samples show the limits of the result. Static per-sample MAE is 0.01117°, 0.01074° and 0.01132° for X/Y/Z, respectively, and all three maxima exceed 0.030°. The simulated vibration and thermal runs give identical errors with both paths and exceed some targets. In the dynamic run, Pitch Y RMSE changed from 0.24287° to 0.23820°, Spatial Tilt Z from 0.08837° to 0.08315°, and Roll X from 0.16276° to 0.17018°. Roll RMSE also rose in seed `302056` and fell in seed `302057`. The clean step reached 10% in 0.14 s with Complementary and 0.16 s with the control. Both settled within 2% at 0.64 s.

The synthetic fault and outage runs retained the same valid output counts and recovery metrics. Both paths use fixed storage and one Kalman and Moving Average instance. Timing from the host replay includes OS scheduling and does not establish ESP32 jitter or accuracy on the mounted sensor.

## Kiểm định 65 cặp theo tư thế bài báo

Lần chạy này dùng số đo accelerometer thô và 2.000 mẫu hiệu chuẩn gyro. Các kết quả sáu mặt phía trên thuộc đối chứng lịch sử. Bộ phát mẫu tại revision `32a1d6a` tạo góc tham chiếu độc lập và phát lại cùng mẫu cho mã nguồn trước kiểm định `f9d5763` và worktree. Phương pháp giữ Q/R = 0,001/0,03 và cửa sổ 10 mẫu. Firmware xử lý vector trọng lực, còn bài báo mô tả Kalman vô hướng cho góc nghiêng tổng hợp. Phép thử mô phỏng dùng cùng danh sách 13 tư thế và không thay thế số liệu TOPCON.

Mỗi seed lấy năm lần đo cho 13 tư thế. Tư thế gốc là (0°, 0°). Các tư thế còn lại gồm tám tư thế đơn trục và bốn tổ hợp dấu ±0,20°. Cửa sổ mỗi tư thế giữ lại 2 giây sau 5 giây xác lập. Cả hai phiên bản dùng chung mặt nạ mẫu hợp lệ trong cửa sổ. LoRa v1 được mã hóa, hoàn tất CRC, phát lại từng byte qua PacketParser rồi đọc các cờ hợp lệ. Giá trị theo từng mẫu và theo góc đại diện của mỗi tư thế được ghi riêng.

Seed `302055`. Mọi sai số tính theo độ. Hai phiên bản có cùng 6.487/6.500 mẫu tĩnh hợp lệ.

| Kênh và điểm đo | MAE | RMSE | Cực đại tuyệt đối | Bias | Độ lệch chuẩn | Đỉnh-đỉnh |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| Roll X trực tiếp, theo cặp | 0,32384 | 0,32387 | 0,33294 | 0,32384 | 0,00477 | 0,02141 |
| Pitch Y trực tiếp, theo cặp | 0,46190 | 0,46197 | 0,47827 | 0,46190 | 0,00775 | 0,03519 |
| Spatial Tilt Z trực tiếp, theo cặp | 0,34729 | 0,39301 | 0,57407 | 0,26386 | 0,29354 | 0,94149 |
| Roll X qua LoRa, theo cặp | 0,32385 | 0,32388 | 0,33340 | 0,32385 | 0,00480 | 0,02160 |
| Pitch Y qua LoRa, theo cặp | 0,46193 | 0,46200 | 0,47880 | 0,46193 | 0,00776 | 0,03530 |
| Spatial Tilt Z qua LoRa, theo cặp | 0,34724 | 0,39295 | 0,57436 | 0,26388 | 0,29343 | 0,94166 |
| Roll X trực tiếp, từng mẫu | 0,32383 | 0,32410 | 0,36260 | 0,32383 | 0,01313 | 0,08342 |
| Pitch Y trực tiếp, từng mẫu | 0,46191 | 0,46213 | 0,52094 | 0,46191 | 0,01435 | 0,10729 |
| Spatial Tilt Z trực tiếp, từng mẫu | 0,34780 | 0,39320 | 0,59630 | 0,26402 | 0,29140 | 0,98992 |
| Roll X qua LoRa, từng mẫu | 0,32385 | 0,32413 | 0,36000 | 0,32385 | 0,01356 | 0,08000 |
| Pitch Y qua LoRa, từng mẫu | 0,46193 | 0,46217 | 0,52000 | 0,46193 | 0,01468 | 0,11000 |
| Spatial Tilt Z qua LoRa, từng mẫu | 0,34771 | 0,39310 | 0,60000 | 0,26392 | 0,29136 | 0,99000 |

Hai phiên bản khớp nhau trong cả hai seed. Seed `302056` có 6.478/6.500 mẫu hợp lệ và kết luận tương tự. Ba góc tuyệt đối đều vượt mục tiêu. Bias X/Y lớn trong khi độ phân tán theo cặp nhỏ hơn nhiều. Gain, offset và sai số chéo trục của mô hình tác động trực tiếp lên hướng trọng lực khi chỉ xác nhận gyro. Bộ lọc giữ thành phần trọng lực gần DC nên đổi Kalman hoặc tăng cửa sổ trung bình không loại bỏ được sai số hệ thống. Các phép chạy này giữ nguyên tham số. Dữ liệu lệch do mô hình mô phỏng không được dùng để đặt hệ số hiệu chuẩn cho cảm biến thực.

```sh
python tests/benchmark_relative.py --seed 302055 --out paper-302055.json
python tests/benchmark_relative.py --seed 302056 --out paper-302056.json
python tests/benchmark_node.py --seed 302055 --out filter-gyro-only.json
```

Benchmark filter mặc định dùng dữ liệu accelerometer thô. Nó đo 92.220 khung mỗi luồng và so sánh Kalman + Moving Average với Complementary + Kalman + Moving Average. Trong seed 302055, khi nghiêng động RMSE Z giảm từ 0,51936° còn 0,51615° và sai số cực đại giảm từ 1,05659° còn 1,02376°. Với rung hoặc tăng nhiệt ở tư thế cố định, hai luồng có cùng sai số Z. Chọn `--before-repo` chỉ để tái tạo đối chứng hiệu chuẩn lịch sử.

Báo cáo [góc tương đối](RELATIVE_BENCHMARK_REPORT.md) tách sai số vi sai quanh baseline khỏi sai số góc tuyệt đối.

## Chu kỳ nhiệt và mô phỏng 72 giờ ở 50 Hz

```sh
python tests/benchmark_environment.py --reference-repo ../read-value-mpu6050-sensor --before-repo /path/to/f9d5763 --out environment-results
```

Benchmark phát lại dữ liệu độc lập từ mô hình cảm biến, gồm các đoạn giữ nhiệt, tăng, giảm và lặp lại chu kỳ. Tệp JSON có MAE, RMSE, sai số tuyệt đối lớn nhất, bias, độ lệch chuẩn và đỉnh-đỉnh. CSV giữ nhiệt độ die, thành phần accelerometer, gyro và các góc trước/sau lọc. Bảng dưới ghi lần tăng nhiệt đầu tiên trên gá với tư thế tham chiếu cố định.

| Nhiệt độ die mô phỏng | RMSE Roll X | RMSE Pitch Y | RMSE Spatial Tilt Z |
| ---: | ---: | ---: | ---: |
| 25°C | 0,32192° | 0,46372° | 0,54339° |
| 30°C | 0,35320° | 0,50688° | 0,59601° |
| 35°C | 0,38368° | 0,54567° | 0,64503° |
| 40°C | 0,41148° | 0,58435° | 0,69211° |

Từ 25°C đến 40°C, độ lệch trung bình tăng thêm 0,08957° / 0,12068° / 0,14875° trên X/Y/Z. Sau lượt hạ nhiệt đầu, chênh lệch so với lượt giữ 25°C đầu tiên nằm trong 0,00133°. Mô hình có hệ số nhiệt thuận nghịch, nên kết quả này không định lượng hysteresis của cảm biến thật. Firmware giữ nguyên tham số lọc và không đưa đặc tính nhiệt mô phỏng vào Calibration.

Mỗi bản phát đủ 12.960.000 khung mô phỏng trong 72 giờ. Có 12.955.527 đầu ra hữu hạn (99,9655%). Các mốc 1, 6, 24, 48 và 72 giờ giữ nguyên baseline 1.500 mẫu. Cả hai bản cho cùng kết quả, gồm 144 đợt lỗi I²C giả lập và một lần khởi động lại mô phỏng. Sau gián đoạn, bộ lọc mất tối đa chín khung mẫu khỏe trước khi có đầu ra. Bước nghiêng 0,50° đạt 90% trong 0,36 giây. Thay đổi chậm +0,30°/+0,20° trên X/Y cho mức thay đổi đo được +0,30476°/+0,19955° khi so ở cùng pha nhiệt.

Các bài kiểm thử host riêng mô phỏng mất nguồn trong lúc Calibrate, trong lúc thu baseline và khi lệnh ghi baseline còn nằm trong hàng đợi. Chúng kiểm tra việc ba giá trị tiếp tục có dữ liệu sau khi làm đầy bộ lọc, baseline đã lưu không đổi, và gyro trở về trạng thái chưa xác nhận. Bài tích hợp LoRa kiểm tra cờ hợp lệ khi radio sẵn sàng sau lỗi MPU6050, dừng gửi lại gói mang góc qua một lần gián đoạn, tắt AP, khôi phục ADC2 và nhận ACK. Hai kích thước gói v1 giữ nguyên. Chưa đo RF, jitter, heap hay watchdog trên ESP32 thật. [Quy trình kiểm thử phần cứng](../docs/MPU6050_FIELD_VERIFICATION.md)

### Phạm vi thay đổi

- `MpuSampler.cpp/.h` trở lại luồng gia tốc kế sau khi mất kết nối hoàn toàn và bảo vệ bản ghi baseline đã lưu nếu cấu hình hiệu chuẩn thay đổi. `MaintenanceDashboard.cpp` và `DashboardPage.h` hiển thị trạng thái không tương thích và giữ thao tác Clear có xác nhận.
- `NodeLoRaManager.cpp/.h` chốt snapshot khi AUX cho phép gửi và giữ nguyên nội dung gói trong một giao dịch ACK. Gói mang góc bị bỏ lượt gửi lại sau gián đoạn MPU6050. ACK cũ không thể kết thúc chu kỳ chưa gửi.
- `test_baseline.cpp`, `test_sampler.cpp`, `test_node_loop.cpp` và `test_dashboard.js` kiểm chứng hồi quy trên máy tính. Các `benchmark*.cpp/.py` chạy kiểm định theo cặp, theo từng mẫu và theo thời gian ảo. `tools/capture_mpu6050.py` cùng `test_capture_mpu6050.py` ghi và phát lại log UART để đối chiếu với cửa sổ đo độc lập.

## Kiểm tra đường bù nhiệt tuyến tính

Không tìm thấy chuỗi đo thực nghiệm theo từng trục có thể dùng để fit. Bộ CSV trong thư mục bài báo do `generate_supplement.py` tạo và chỉ chứa góc. Bản build mặc định giữ `kEnableTemperatureCompensation = false`. Hồ sơ chỉ được thử bằng các phiên đo thật độc lập theo [hướng dẫn thu log](../docs/MPU6050_FIELD_VERIFICATION.md#build-an-mpu6050-thermal-profile).

~~~sh
python tests/benchmark_environment.py --before-repo /path/to/9109e0d --simulate-compensation --out thermal-results
~~~

Seed `302055`, 12.960.000 vị trí mẫu trong 72 giờ cho mỗi biến thể. Bản tắt bù nhiệt cho tất cả chỉ số và thời điểm phục hồi giống `9109e0d`. Chỉ nhánh `fixture_compensated` trong chương trình benchmark dùng các slope đã biết của mô hình tổng hợp, nhờ vậy kiểm tra được đúng dấu và đúng tham chiếu nhiệt độ. Những slope này không được ghi vào firmware hoặc NVS thiết bị.

| Góc | MAE trước → mô phỏng có bù | RMSE trước → mô phỏng có bù | Max trước → mô phỏng có bù | Đỉnh–đỉnh trước → mô phỏng có bù |
| --- | ---: | ---: | ---: | ---: |
| Roll X | 0,36846 → 0,32459° | 0,36958 → 0,32487° | 0,46963 → 0,39475° | 0,61230 → 0,55203° |
| Pitch Y | 0,52703 → 0,46599° | 0,52838 → 0,46618° | 0,64691 → 0,53125° | 0,23955 → 0,13160° |
| Spatial Tilt Z | 0,60082 → 0,52846° | 0,60293 → 0,52909° | 0,75939 → 0,61223° | 0,63154 → 0,50878° |

Trong lượt làm nóng thứ hai, RMSE X/Y/Z giảm từ 0,36867°/0,52590°/0,62047° xuống 0,32431°/0,46392°/0,54522°. Trong lượt hạ nhiệt thứ hai, RMSE giảm từ 0,36916°/0,52826°/0,62248° xuống 0,32456°/0,46600°/0,54685°. Báo cáo JSON chứa MAE, RMSE, cực đại và slope theo giờ cho từng pha tăng, giảm và mốc vận hành. Đỉnh–đỉnh toàn phiên bao gồm cả chuyển động được đưa vào mô hình, còn so sánh riêng pha nhiệt dùng tư thế cố định.

Bước nghiêng 0,50° vẫn đạt 90% sau 0,36 giây. Thay đổi chậm 0,30° trên X và 0,20° trên Y cho 0,30475°/0,19955° ở bản tắt và 0,30466°/0,19949° ở nhánh bù mô phỏng, đo tại cùng nhiệt độ. Hai nhánh giữ 99,9655% đầu ra hữu hạn, baseline 1.500 mẫu và cùng số khung khôi phục. Sai số tuyệt đối vẫn vượt cả ba mục tiêu. Chưa có căn cứ xác nhận bù nhiệt trên bo thật.
