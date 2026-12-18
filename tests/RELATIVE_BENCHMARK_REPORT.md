# Nghiệm thu phần mềm cho baseline và góc nghiêng tương đối

## Phương pháp

`benchmark_relative.py` so sánh firmware trước (`f0aef7c`) và bản tối ưu trên cùng dữ liệu đầu vào. Bộ phát mẫu mô phỏng ở commit `32a1d6a45f3e95bae4abb4e0786056368b80b769` của repo `read-value-mpu6050-sensor` tạo 15 phiên độc lập, mỗi phiên 13 cặp gồm baseline và một tư thế tĩnh. Mỗi phiên hiệu chuẩn gyro tại tư thế đầu bằng 2.000 mẫu. Accelerometer dùng dữ liệu thô, có sai số gain, offset, nhiễu và lượng tử hóa theo fixture. Cả hai bản dùng cùng 1.500 mẫu để thu baseline yên tĩnh. Bản tối ưu kiểm tra độ phân tán mỗi 50 mẫu và giới hạn góc giữa vector trung bình của các đoạn với đoạn đầu ở khoảng 0,10°.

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
python tests/benchmark_relative.py --seed 302055
python tests/benchmark_relative.py --seed 302056
```

Build ESP32 WROOM (Arduino-ESP32 3.3.11) dùng 1.041.144 byte flash và 56.048 byte RAM tĩnh. Kiểm thử dashboard Chrome headless đạt ở viewport desktop và mobile. Các ngưỡng của yêu cầu được đối chiếu trên fixture mô phỏng. Các CSV nhiệt độ, rung và trôi 72 giờ bên ngoài repo được ghi chú là dữ liệu tổng hợp, nên không được dùng để hiệu chỉnh hệ số nhiệt. Nghiệm thu trên Tower cần log MPU6050 đồng bộ với tư thế tham chiếu đã đo, gá giữ ổn định, chu kỳ nhiệt có lặp lại, thử rung và cắt nguồn vật lý. Phép đo nhiệt cần tách giai đoạn giữ tư thế cố định với giai đoạn tác động góc có kiểm soát trước khi có thể đánh giá mô hình bù nhiệt.
