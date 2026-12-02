# UUV · Hiệu chuẩn góc lắp và hệ số tỷ lệ DVL

Dự án dùng bộ lọc sai số ES-EKF 19 trạng thái để ước lượng ba góc lệch lắp DVL so với thân UUV (*boresight*) và hệ số tỷ lệ vận tốc DVL. Quy trình dưới đây chạy trên máy tính, đã kiểm tra bằng MATLAB R2025b trên Windows. UUV dùng GNSS **một ăng-ten**. Bộ lọc dùng vị trí và vận tốc GNSS, còn góc hướng lúc căn chỉnh lấy từ từ kế. Mục tiêu nghiệm thu là độ chính xác và thời gian hội tụ của bốn tham số.

## 1. Tải về máy mới

Trong PowerShell hoặc terminal có Git, chạy

```sh
git clone --branch main --single-branch https://github.com/conmeomaucam/UUV_possionning.git
cd UUV_possionning
git submodule update --init -- AUV_simulation/MSS
git submodule status -- AUV_simulation/MSS
```

Lệnh cuối hiển thị commit MSS đang dùng. Bản bàn giao này ghim `9559293`, gồm động lực học REMUS 100 và bộ điều khiển đã dùng khi kiểm thử. Khi cập nhật `main`, chạy lại lệnh `git submodule update` ở trên.

Nếu tải bằng trình duyệt, giải nén ZIP dự án trước. Sau đó chép **nội dung bên trong** thư mục gốc của ZIP MSS vào `AUV_simulation/MSS/`. Kiểm tra có tệp `AUV_simulation/MSS/CRAFT/AUV/models/remus100.m`. [Tải ZIP dự án](https://github.com/conmeomaucam/UUV_possionning/archive/refs/heads/main.zip) · [Tải đúng phiên bản MSS](https://github.com/conmeomaucam/UUV_possionning/archive/95592938a859466cdaddc33c543443843cdd8af4.zip)

## 2. Kiểm tra nhanh trên MATLAB

Đặt **Current Folder** tại thư mục chứa README này. Chạy trong **Command Window**:

```matlab
addpath('TEST')
test_esekf19_regression_sync
```

Kết quả mong đợi là `ES-EKF regression checks passed.`. Bài này kiểm tra căn chỉnh, tiếp nhận phép đo qua cổng NIS và khóa hiệu chuẩn. Chỉ cần mã nguồn để chạy bài này.

Để kiểm tra hội tụ trên dữ liệu cảm biến tổng hợp, chạy lệnh dưới đây. Hàm tự tạo dữ liệu và xuất bảng, hình cùng các vệt cảm biến vào thư mục chỉ định. Nếu có Simulink và giấy phép tương ứng, hàm còn phát lại các vệt qua mô hình Simulink để đối chiếu.

```matlab
calibDir = fullfile(pwd,'TEST','lan_chay_moi','calibration');
run_dvl_calibration(calibDir);
```

## 3. Chạy hai hành trình vòng kín và so với C2000

Hai log C2000 gốc là đầu vào của bài này. Git bỏ qua các tệp `.mat`. Trên máy cũ, lấy hai tệp **ở thư mục gốc** của dự án hoặc dùng gói chuyển máy `du_lieu_doi_chieu_C2000.zip` được bàn giao riêng. Trên máy mới, đặt hai tệp cạnh README. Các bản trùng tên trong thư mục con có thể thuộc lượt chạy khác.

| Tệp | Hành trình | SHA-256 |
|---|---|---|
| `ket_qua_hil_c2000_vong_kin.mat` | 12 điểm | `DDF4961BBCBC4CC0C8C00B6B5F29164BE1E79CB9A8E0241DF52A9B66D5EB23B9` |
| `ket_qua_kich_ban_2.mat` | Kịch bản 2, 29 điểm | `287B7CB5927DBE48BB215B420F6228C3527D3769CB1E3DB4AEE6A2C00C7B6646` |

Từ thư mục gốc trong PowerShell, có thể giải nén và kiểm tra dữ liệu bằng

```powershell
Expand-Archive -LiteralPath .\du_lieu_doi_chieu_C2000.zip -DestinationPath .
Get-FileHash -Algorithm SHA256 -Path .\ket_qua_hil_c2000_vong_kin.mat,.\ket_qua_kich_ban_2.mat
```

Trong MATLAB, chạy

```matlab
addpath('TEST')
seed = 2026;
out = fullfile(pwd,'TEST','lan_chay_moi',sprintf('seed_%d',seed));
comparison = run_matlab_mission_comparison(out,seed);
disp(comparison)
```

Hàm này tự chọn backend MATLAB và chạy cả hai hành trình. Đổi `seed` thành `2027` và chạy lại ba dòng từ `seed` trở xuống để đối chiếu mẫu nhiễu thứ hai, hoặc đặt lại `out` tương ứng. Bảng nằm ở `so_sanh_vong_kin.csv`; các hình `*_pos.png`, `*_vel.png` và `*_calib.png` mở được bằng trình xem ảnh. Trong hình đối chiếu, C2000 ở bên trái và MATLAB ở bên phải. Log C2000 12 điểm chỉ có dữ liệu vị trí để đối chiếu sai số dẫn đường.

Để mở lại các đồ thị từ lượt vừa chạy, dùng `show_matlab_mission_comparison(out,false)`. Hàm cần hai log gốc và các tệp kết quả MATLAB trong `out`. Để xem ngay các kết quả đã xuất trong bản bàn giao, mở các thư mục [mẫu 2026](TEST/mission_comparison_results/sau_sua_pitch_2026) và [mẫu 2027](TEST/mission_comparison_results/sau_sua_pitch_2027).

## 4. Kết quả mốc và vấn đề còn mở

Một lượt đạt hội tụ khi từng góc boresight sai dưới **0,6°** và hệ số tỷ lệ sai dưới **1 điểm phần trăm**, đồng thời duy trì tới cuối lượt ít nhất 5 giây. Cột `CalibrationStableFrom_s` tính từ lúc xuất phát. `FinalEstimateError_m` là khoảng cách giữa vị trí thật và vị trí ước lượng ở mẫu cuối. Khoảng cách từ UUV thật đến điểm đích nằm ở cột riêng `DistanceToGoal_m`.

| Hành trình | Mẫu nhiễu | Cả bốn tham số ổn định từ | Sai số định vị cuối |
|---|---:|---:|---:|
| 12 điểm | 2026 | Chưa đạt | 72,48 m |
| 12 điểm | 2027 | 44,19 s | 8,02 m |
| Kịch bản 2 | 2026 | 37,59 s | 19,74 m |
| Kịch bản 2 | 2027 | 37,19 s | 24,98 m |

Trong hai giây căn chỉnh đầu, mã dùng gia tốc kế và sự thay đổi vận tốc ngang GNSS để chọn độ bất định ban đầu của góc chúi. Khi đo được chuyển động ổn định, độ lệch chuẩn là 0,5°. Khi tàu tăng tốc hoặc thiếu dữ liệu xác nhận ổn định, giá trị là 3°. Cả bốn lượt có sai số định vị dưới 1 cm ở giây 30. Ca cần điều tra tiếp là hành trình 12 điểm, mẫu 2026. Sai số góc lệch lắp quanh trục hướng đạt 0,756° lúc bắt đầu lặn và giữ mức đó tới cuối lượt. [Hình hiệu chuẩn của lượt này](TEST/mission_comparison_results/sau_sua_pitch_2026/matlab_12_waypoints_calib.png)

## 5. Điểm vào cho người hoặc agent tiếp quản

| Công việc | Tệp hoặc thư mục |
|---|---|
| Căn chỉnh ban đầu và khởi tạo hiệp phương sai | [algo/esekf19_align.m](algo/esekf19_align.m) |
| Dự đoán, cập nhật và cổng NIS | [algo/esekf19_step.m](algo/esekf19_step.m) |
| Mô hình đo DVL, boresight và hệ số tỷ lệ | [algo/esekf19_dvl_model.m](algo/esekf19_dvl_model.m) |
| Cảm biến và kịch bản chuyển động | [Sensor](Sensor) · [MISSION_PLANNER](MISSION_PLANNER) |
| Mô phỏng vòng kín trên PC | [Trình chạy ở thư mục gốc](run_matlab_c2000_hil_closed_loop.m) · [Hàm chạy và chấm hai hành trình](TEST/run_matlab_mission_comparison.m) |
| Phát lại trên Simulink | [Mô hình](TEST/dvl_calibration_replay.slx) · [Hàm đối chiếu với MATLAB](TEST/verify_calibration_simulink.m) |
| Sinh mã C cho C2000 | [Cấu hình MATLAB Coder](C2000_ESEKF19/build_c2000_codegen.m) |

Khi so sánh thay đổi, dùng cùng log gốc và cùng `seed`. Giữ nhãn hình bằng tiếng Việt, cùng đơn vị và quy ước sai số **giá trị thật trừ ước lượng**. Lượt nghiệm thu bên trên chạy trên PC. Hàm căn chỉnh đã biên dịch được bằng công cụ TI. Bước liên kết toàn bộ firmware CPU2 còn lỗi vùng `.TI.ramfunc` vượt dung lượng `RAMGS_EXEC`, đã tái hiện khi dùng lại đối tượng căn chỉnh cũ.
