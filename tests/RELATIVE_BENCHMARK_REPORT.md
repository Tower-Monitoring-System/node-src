# Nghiệm thu phần mềm cho baseline và góc nghiêng tương đối

## Phương pháp

`benchmark_relative.py --historical` so sánh firmware trước (`f0aef7c`) và bản tối ưu trên cùng dữ liệu đầu vào. Bộ phát mẫu mô phỏng ở commit `32a1d6a45f3e95bae4abb4e0786056368b80b769` của repo `read-value-mpu6050-sensor` tạo 15 phiên độc lập, mỗi phiên 13 cặp gồm baseline và một tư thế tĩnh. Mỗi phiên hiệu chuẩn gyro tại tư thế đầu bằng 2.000 mẫu. Accelerometer dùng dữ liệu thô, có sai số gain, offset, nhiễu và lượng tử hóa theo fixture. Cả hai bản dùng cùng 1.500 mẫu để thu baseline yên tĩnh. Bản tối ưu kiểm tra độ phân tán mỗi 50 mẫu và giới hạn góc giữa vector trung bình của các đoạn với đoạn đầu ở khoảng 0,10°.

Mỗi sai số theo cặp dùng vector trung bình của 2 giây ổn định, tương ứng tối đa 100 mẫu. Góc tham chiếu là góc giữa hai vector tư thế mô phỏng độc lập. Sai số mỗi mẫu 50 Hz cũng được báo cáo. Nhánh LoRa dùng hàm mã hóa của firmware và tái tạo vector từ Roll/Legacy Pitch theo công thức Apps Script. Nhánh đó đo tác động của lượng tử hóa góc 0,01°, trong khi lỗi truyền vô tuyến có phạm vi kiểm thử riêng.

## So sánh trên 195 cặp tĩnh mỗi seed

| Seed | Chỉ số | Trước | Sau |
| :--- | :--- | ---: | ---: |
| 302055 | MAE theo cặp | 0,00644° | 0,00644° |
| 302055 | RMSE theo cặp | 0,00822° | 0,00822° |
| 302055 | Sai số tuyệt đối lớn nhất theo cặp | 0,02580° | 0,02580° |
| 302055 | Tỷ lệ đầu ra hợp lệ | 19.458/19.500 (99,78%) | 19.458/19.500 (99,78%) |
| 302056 | MAE theo cặp | 0,00572° | 0,00572° |
| 302056 | RMSE theo cặp | 0,00751° | 0,00751° |
| 302056 | Sai số tuyệt đối lớn nhất theo cặp | 0,02727° | 0,02727° |
| 302056 | Tỷ lệ đầu ra hợp lệ | 19.456/19.500 (99,77%) | 19.456/19.500 (99,77%) |

Cả hai bản đạt mục tiêu theo cặp trong mô phỏng. Theo từng mẫu trước LoRa, MAE 0,01162–0,01165°, RMSE 0,01452–0,01465° và sai số cực đại 0,05291–0,05620°. Hai seed cho thời gian đạt 10% bước 0,5° là 0,04 s. Thời gian đến khi các mẫu còn lại nằm trong ±2% là 1,58 s và 2,32 s. Tỷ lệ hợp lệ và thời gian đáp ứng khớp trước và sau.

Từ gói LoRa, MAE / RMSE / sai số tuyệt đối lớn nhất theo cặp là **0,00643° / 0,00820° / 0,02507°** (302055) và **0,00569° / 0,00747° / 0,02724°** (302056), bằng nhau trước và sau. Theo từng mẫu sau lượng tử hóa, hai seed lần lượt cho 0,01188° / 0,01494° / 0,05823° và 0,01186° / 0,01480° / 0,05497°. Tiêu chí sai số theo từng mẫu chưa đạt MAE và sai số tuyệt đối lớn nhất.

## Baseline, nhiệt độ và thời gian dài

| Kịch bản mô phỏng | Trước | Sau |
| :--- | :--- | :--- |
| Nghiêng chậm 0,30° trong cửa sổ thu baseline | Lưu baseline | Từ chối do chuyển động |
| Rung theo trục dọc 0,012 g, 12 Hz trong một giây | Lưu baseline | Từ chối do phân tán trong đoạn |
| Một lỗi I²C giữa cửa sổ | Vẫn lưu baseline | Từ chối mẫu gián đoạn |
| Tăng khoảng 1 °C trong cửa sổ khi gá cố định | Lưu baseline | Lưu baseline và nhiệt độ |
| Gá cố định, tăng từ 25 °C lên 40 °C trong 120 s | Góc tương đối cực đại 0,178–0,183° | 0,178–0,183° |
| Gá cố định, phát lại các đoạn mẫu trong 72 giờ với chu kỳ nhiệt độ và khôi phục NVS ở giờ 36 | 6.643/7.300 mẫu hợp lệ, 9 slot làm đầy sau khôi phục | Cùng kết quả, baseline không đổi |

Với seed 302055, chênh lệch đầu–cuối giữa hai đoạn 50 mẫu ở bài tăng nhiệt là khoảng 14,88 °C. Accelerometer X/Y/Z dịch khoảng +0,00190/−0,00157/+0,00124 g. Gyro X/Y/Z dịch khoảng +0,251/−0,196/+0,138°/s. Góc đầu ra vẫn dịch khi gá đứng yên. Đây là kết quả của mô hình thử, không phải hệ số cảm biến thật. Firmware ghi nhiệt độ để phục vụ phân tích và không tự động bù góc, cập nhật baseline hay gán nhãn chuyển động là trôi nhiệt.

Kiểm thử host còn đọc lại bản ghi NVS có CRC bằng đối tượng mới, đọc định dạng cũ, mô phỏng lỗi ghi và mất kết nối MPU6050, xác nhận baseline và góc trực tiếp sau khi kết nối lại. Phép thử 72 giờ phát lại các đoạn mẫu cách nhau một giờ, với khoảng trống giữa các đoạn. NVS được mô phỏng trên host.

## Tái hiện và giới hạn nghiệm thu

```sh
arduino-cli compile --fqbn esp32:esp32:esp32 --warnings all Node
python tests/run_tests.py
node tests/test_dashboard.js /path/to/chromium
python tests/benchmark_relative.py --historical --seed 302055
python tests/benchmark_relative.py --historical --seed 302056
```

Build ESP32 WROOM (Arduino-ESP32 3.3.11) dùng 1.041.144 byte flash và 56.048 byte RAM tĩnh. Kiểm thử dashboard Chrome headless đạt ở viewport desktop và mobile. Các ngưỡng của yêu cầu được đối chiếu trên fixture mô phỏng. Các CSV nhiệt độ, rung và trôi 72 giờ bên ngoài repo được ghi chú là dữ liệu tổng hợp, nên không được dùng để hiệu chỉnh hệ số nhiệt. Nghiệm thu trên Tower cần log MPU6050 đồng bộ với tư thế tham chiếu đã đo, gá giữ ổn định, chu kỳ nhiệt có lặp lại, thử rung và cắt nguồn vật lý. Phép đo nhiệt cần tách giai đoạn giữ tư thế cố định với giai đoạn tác động góc có kiểm soát trước khi có thể đánh giá mô hình bù nhiệt.

## Kiểm định 65 cặp với tư thế gốc (0°, 0°)

**Dữ liệu mô phỏng.** Kết quả 195 cặp ở trên là đối chứng lịch sử với tư thế gốc khác. Kiểm định này chạy 13 tư thế × 5 lần, dùng đúng gyro 2.000 mẫu, baseline 1.500 mẫu và dữ liệu accelerometer thô. Cặp đứng yên dùng vector trung bình của những mẫu chung hợp lệ trong hai giây cuối. Nhánh LoRa tái tạo vector từ Roll X/Pitch Y đã giải mã, tương đương đầu vào tính góc tương đối của Apps Script. Spatial Tilt Z truyền trong gói là góc tuyệt đối nên không thay cho góc tương đối giữa hai hướng trọng lực.

| Seed | Điểm đo | MAE | RMSE | Cực đại tuyệt đối | Bias | Độ lệch chuẩn | Đỉnh-đỉnh |
| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: |
| 302055 | Trực tiếp, 65 cặp | 0,00674 | 0,00818 | 0,01792 | 0,00430 | 0,00701 | 0,02917 |
| 302055 | LoRa v1, 65 cặp | 0,00675 | 0,00819 | 0,01846 | 0,00428 | 0,00704 | 0,02961 |
| 302055 | Trực tiếp, 6.487 mẫu chung | 0,01234 | 0,01550 | 0,06050 | 0,00501 | 0,01467 | 0,10031 |
| 302055 | LoRa v1, 6.487 mẫu chung | 0,01265 | 0,01588 | 0,05959 | 0,00503 | 0,01506 | 0,09945 |
| 302056 | Trực tiếp, 65 cặp | 0,00601 | 0,00781 | 0,02533 | 0,00462 | 0,00634 | 0,03178 |
| 302056 | LoRa v1, 65 cặp | 0,00596 | 0,00779 | 0,02527 | 0,00460 | 0,00634 | 0,03109 |
| 302056 | Trực tiếp, 6.478 mẫu chung | 0,01232 | 0,01515 | 0,05270 | 0,00558 | 0,01409 | 0,09366 |
| 302056 | LoRa v1, 6.478 mẫu chung | 0,01251 | 0,01549 | 0,04980 | 0,00558 | 0,01445 | 0,09244 |

Các số trong bảng là độ và khớp giữa `f9d5763` và worktree. Chỉ kết quả theo cặp đạt đủ ba mục tiêu. Khi giữ cùng tư thế và tăng nhiệt từ 25°C lên 40°C, sai lệch góc tương đối cực đại ở hai seed là 0,17728° và 0,18315°. Hai phiên bản đều từ chối lưu baseline trong các kịch bản chuyển động chậm, rung và mất mẫu giữa cửa sổ. Bộ kiểm thử điện và thời gian chạy liên tục trên bo cần dữ liệu phần cứng.

Xem [kết quả góc tuyệt đối và lệnh tái hiện](BENCHMARK_REPORT.md#kiểm-định-65-cặp-theo-tư-thế-bài-báo). Thêm `--historical` vào lệnh `benchmark_relative.py` để dùng gốc và số phiên của báo cáo cũ.

## Phát lại liên tục ở 50 Hz

Benchmark môi trường mới giữ đủ 12.960.000 vị trí lấy mẫu trên mỗi bản trong 72 giờ, thay cho việc chỉ lấy đoạn ngắn cách nhau một giờ. Trên chuỗi tính chung cả chu kỳ nhiệt, rung và dịch chuyển, góc tương đối có MAE 0,07139°, RMSE 0,08256° và sai số tuyệt đối lớn nhất 0,42635°. Các số liệu này vượt mục tiêu. Baseline lưu lại vẫn giữ nguyên tại mốc 1, 6, 24, 48 và 72 giờ. Chi tiết về các pha nhiệt, phản hồi và cách chạy nằm trong [báo cáo tuyệt đối](BENCHMARK_REPORT.md#chu-kỳ-nhiệt-và-mô-phỏng-72-giờ-ở-50-hz).
