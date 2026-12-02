# Kiểm chứng boresight và scale DVL trên MATLAB/Simulink

Hai ca cơ động đạt chỉ tiêu trong 200/200 lượt trên MATLAB R2025b. Thời gian tính từ lúc bắt đầu cơ động, sau 5 giây đứng yên. Một lượt đạt khi cả ba thành phần sai số quay trên SO(3) nhỏ hơn 0,6° theo trị tuyệt đối và sai số scale nhỏ hơn 1,0 điểm phần trăm trong suốt 5 giây cuối. Thời điểm trong bảng là lúc bắt đầu khoảng liên tục đạt ngưỡng tới hết giây 30, xác định hồi cứu từ toàn bộ log.

| Sai lệch chèn vào | Đạt | Trung vị thời điểm đạt cả bốn | P95 thời điểm đạt cả bốn | P95 sai số tuyệt đối ở giây 30, theo thứ tự roll / pitch / yaw / scale |
|---|---:|---:|---:|---|
| [+1,5°, −2°, +3°], +1,5% | 100/100 | 4,2 s | 5,6 s | 0,218° / 0,036° / 0,183° / 0,055 điểm % |
| [−1,5°, +2°, −3°], −1,5% | 100/100 | 4,4 s | 6,0 s | 0,216° / 0,038° / 0,182° / 0,054 điểm % |

Ở ca danh định, P95 thời điểm ổn định riêng của roll, pitch, yaw và scale lần lượt là 5,6 s, 1,2 s, 1,2 s và 1,6 s. Các seed độc lập từ 2026 đến 2125 thay đổi nhiễu và bias cảm biến trên cùng một quỹ đạo động học định trước. Kết quả mô tả quỹ đạo, hai bộ sai lệch và mô hình nhiễu này. [Bảng tổng hợp](summary.csv) · [Các mốc 5–30 giây](checkpoints.csv)

## Kết quả đối chứng

- **Chạy thẳng đều.** Chỉ 1/10 seed nằm trong cả bốn ngưỡng ở cuối hành trình. Vận tốc tại đầu DVL của quỹ đạo thẳng chỉ có một phương trong hệ thân. Quay quanh phương đó giữ nguyên phép đo lý tưởng. P95 sai số roll cuối đạt 4,98°. Việc một seed đi vào ngưỡng chưa chứng minh nhận dạng được roll.
- **Bias DVL.** Chèn +0,02 m/s dọc trục x của DVL làm sai số scale cuối có trung vị +0,897 điểm phần trăm. Cả 10 seed vẫn đạt ngưỡng scale của dự án. Cần đọc cả giá trị sai số khi diễn giải kết quả đạt.
- **Khóa và qua ngưỡng độ sâu.** Khi khóa từ đầu, các trạng thái hiệu chuẩn giữ ở 0 trong cả 10 lượt. Trong ca độ sâu thay đổi quanh 0,5 m, cả 10 lượt đã vào ngưỡng trước lúc kết thúc. Cột `FirstLock_s` cho biết lúc bộ lọc thực sự kích hoạt khóa. Ca lắp đúng từ đầu có 10/10 lượt kết thúc trong ngưỡng. [Kết quả từng lượt và seed](runs.csv)
- **Trước và sau sửa.** Trên cùng gói cảm biến đã loại yaw GNSS giả, cả hai phiên bản lõi đều đạt 100/100 ở mỗi ca chính. Khi kiểm tra riêng Jacobian vận tốc bằng sai phân trung tâm, sai lệch lớn nhất giảm từ 8,47e−8 xuống 3,34e−16. Ba dạng từ kế không xác định được hướng, đường dự phòng sang nguồn heading hợp lệ và phép đo yaw GNSS một ăng-ten đều tái hiện được lỗi trước sửa. Tổng số phép kiểm đạt tăng từ 4/10 lên 10/10. [Trước sửa](before/logic.csv) · [Sau sửa](logic.csv) · [Chênh lệch khi phát lại](comparison.csv)
- **Nguồn heading.** Với cùng lõi lọc và cùng mẫu nhiễu ở seed 2026, ca danh định ước lượng yaw 3,165° từ các phép đo thô. Khi thay từ kế bằng yaw thật cộng nhiễu 0,075° tại các epoch GNSS có tốc độ từ 1 m/s, kết quả là 3,046°. Thí nghiệm phụ chỉ thay kênh heading và cờ từ kế, với yaw thật 3°. [Hai ca kiểm tra nguồn heading](heading_sensitivity_seed2026.csv)

## Cấu hình phép thử

ES-EKF nhận IMU 100 Hz cùng các phép đo GNSS, DVL, độ sâu và từ kế 5 Hz. VN-210-S cung cấp vị trí và vận tốc trong kênh GNSS đơn ăng-ten. Heading động trong datasheet là đầu ra INS hợp nhất. A125 được giả lập trong chế độ bám đáy, hệ trục tiến–phải–xuống, offset nội bộ bằng 0 và cánh tay đòn IMU đến gốc đo [0,5; −0,1; 0,2] m. Các hệ số nhiễu ngẫu nhiên DVL và profile cơ động là giả thiết mô phỏng của dự án. Bar10XT dùng mô hình áp suất có bias và nhiễu. [VectorNav VN-210-S](https://www.vectornav.com/docs/default-source/product-brief/vn-210-s-product-brief.pdf) · [Hệ trục Water Linked](https://docs.waterlinked.com/dvl/axes/) · [Blue Robotics BarXT](https://bluerobotics.com/store/sensors-cameras/sensors/barxt-extended-submersion-depth-pressure-sensors/)

Cơ sở chọn ca chạy thẳng là điều kiện quan sát khi kích thích cùng phương trong phân tích của Pan và Wu. Các phép thử quay, scale và bias hằng kiểm tra riêng hướng và độ lớn vận tốc. [Pan và Wu, arXiv](https://arxiv.org/abs/1509.02054) · [IEEE Sensors Journal, hiệu chuẩn quaternion](https://doi.org/10.1109/JSEN.2020.2988500) · [IEEE Sensors Journal, bias và quỹ đạo hiệu chuẩn](https://doi.org/10.1109/JSEN.2025.3629669)

## Chạy lại

Từ thư mục gốc của dự án, dùng lệnh MATLAB sau. Có thể truyền thư mục kết quả mới làm đối số để lưu riêng từng lần chạy.

```matlab
addpath('TEST')
run_dvl_calibration
```

Mô hình [dvl_calibration_replay.slx](../dvl_calibration_replay.slx) có sẵn dữ liệu danh định của seed 2026. Batch phát lại seed này cho cả bảy ca và so sánh toàn bộ 3.501 mẫu mỗi ca giữa MATLAB và Simulink. [Đối chiếu Simulink](simulink_parity.csv) · [Đồ thị ca danh định](nominal_errors.png) · [Đồ thị chạy thẳng](straight_errors.png)

Trong các bảng CSV, hậu tố 1–4 tương ứng với roll, pitch, yaw và scale. Hậu tố 5 trong các cột thời gian là thời điểm cả bốn cùng ổn định. Giá trị `Inf` biểu thị chưa xác nhận hội tụ trong cửa sổ. Ba sai số góc dùng vector `−log(R_est' * R_true)` đổi sang độ. Sai số scale là `100 * (s_est − s_true)`. Trace trước sửa chưa có cờ khóa do lõi lọc xuất ra, nên dùng trace sau sửa để đọc cờ này.
