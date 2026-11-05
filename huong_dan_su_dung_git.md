# CẨM NANG HƯỚNG DẪN SỬ DỤNG GIT & GITHUB QUẢN LÝ DỰ ÁN CODE HIỆU QUẢ

Tài liệu này được biên soạn ngắn gọn, dễ hiểu và thực chiến, giúp bạn làm chủ Git để quản lý mã nguồn thuật toán, mô phỏng MATLAB và đồng bộ an toàn lên GitHub.

---

## I. NGUYÊN LÝ HOẠT ĐỘNG CỦA GIT (3 TẦNG LÀM VIỆC)

Để không bao giờ bị nhầm lẫn giữa `commit` và `push`, bạn chỉ cần nhớ chu trình 3 tầng:

```
[Thư mục làm việc]  ---> (git add) --->  [Vùng chờ Staging]  ---> (git commit) --->  [Kho lưu trữ Cục bộ]  ---> (git push) --->  [GitHub Đám mây]
 (Working Directory)                       (Index/Staging)                            (Local Repo trên máy)                         (Remote Repo)
```

1. **Thư mục làm việc (Working Dir):** Nơi bạn viết code, chỉnh sửa các file `.m`, `.md`.
2. **Vùng chờ (Staging Area):** Nơi bạn chọn lọc những file đã sẵn sàng để đóng gói (`git add`).
3. **Kho lưu trữ trên máy (Local Repo):** Nơi gói code được đóng dấu lưu trữ vĩnh viễn trên máy tính của bạn (`git commit`).
4. **Kho lưu trữ GitHub (Remote Repo):** Nơi đẩy bản sao lên mạng Internet để bảo vệ dữ liệu và chia sẻ (`git push`).

---

## II. QUY TRÌNH 4 BƯỚC THẦN THÁNH HÀNG NGÀY

Bất cứ khi nào bạn viết xong một tính năng hoặc sửa xong một lỗi, hãy thực hiện theo đúng 4 bước sau:

### Bước 1: Kiểm tra trạng thái thay đổi
Trước khi làm bất cứ việc gì, hãy xem mình đã sửa những file nào:
```bash
git status
```
* File màu đỏ: File đã sửa nhưng chưa đưa vào vùng chờ.
* File màu xanh: File đã sẵn sàng để commit.

### Bước 2: Đưa các file đã sửa vào vùng chờ
* Nếu muốn đưa toàn bộ các file thay đổi vào:
  ```bash
  git add .
  ```
* Nếu chỉ muốn chọn một file cụ thể:
  ```bash
  git add Sensor/Bar_10XT.m
  ```

### Bước 3: Đóng gói và ghi chú nội dung thay đổi (Commit)
Ghi một câu ngắn gọn mô tả bạn vừa làm gì:
```bash
git commit -m "hoàn thiện mô hình cảm biến Bar10XT và tách bạch tham số"
```
*(Lúc này code đã được lưu an toàn 100% trong lịch sử máy tính của bạn).*

### Bước 4: Đẩy lên GitHub
Đẩy các commit trên máy lên kho GitHub:
```bash
git push origin main
```
*(hoặc gõ ngắn gọn `git push`)*

---

## III. CÁCH ĐẶT TÊN COMMIT CHUẨN KỸ SƯ (CONVENTIONAL COMMITS)

Để lịch sử code nhìn chuyên nghiệp và dễ tìm lại sau này, hãy thêm tiền tố ngắn ở đầu commit:

* **feat:** Thêm tính năng mới hoặc cảm biến mới.
  * Ví dụ: `git commit -m "feat: thêm mô hình cảm biến đo sâu Bar10XT"`
* **fix:** Sửa lỗi thuật toán hoặc lỗi cú pháp.
  * Ví dụ: `git commit -m "fix: sửa lỗi trôi bias trong hàm bar10xt_step"`
* **refactor:** Tái cấu trúc, dọn dẹp code sạch hơn nhưng không đổi tính năng.
  * Ví dụ: `git commit -m "refactor: tách hàm DVL_A125 ra file riêng biệt"`
* **docs:** Thêm hoặc sửa file tài liệu `.md`, hướng dẫn.
  * Ví dụ: `git commit -m "docs: cập nhật tài liệu phản biện Bar10XT"`
* **test:** Viết thêm file test hoặc kịch bản mô phỏng kiểm thử.
  * Ví dụ: `git commit -m "test: chạy kiểm thử Monte Carlo 200 lượt cho ES-EKF"`

---

## IV. CÁC LỆNH "CỨU NGUY" KHI GẶP SỰ CỐ THƯỜNG GẶP

### 1. Lỡ sửa code linh tinh, muốn khôi phục lại file gốc chưa sửa
Nếu bạn nghịch thử file mà bị lỗi, muốn quay lại trạng thái lưu gần nhất:
```bash
git restore Sensor/Bar_10XT.m
```

### 2. Lỡ gõ `git add .` nhầm một file không muốn
Nếu bạn muốn bỏ một file ra khỏi danh sách chuẩn bị commit:
```bash
git restore --staged <tên_file>
```

### 3. Xem chi tiết mình vừa sửa những dòng nào so với bản cũ
```bash
git diff
```

### 4. Xem lại lịch sử các commit gần đây
```bash
git log --oneline -n 5
```
*(Hiển thị 5 commit gần nhất trên một dòng ngắn gọn).*

### 5. Cập nhật code mới nhất từ GitHub về máy
Khi bạn sửa code trên web GitHub hoặc làm việc trên máy khác, muốn kéo code mới nhất về:
```bash
git pull origin main
```

---

## V. ĐẶC THÙ KHI QUẢN LÝ DỰ ÁN MATLAB VỚI GIT

### 1. Tránh đẩy file rác của MATLAB lên GitHub (`.gitignore`)
MATLAB tự động tạo ra rất nhiều file tạm và cache. Đảm bảo file `.gitignore` trong thư mục dự án có chứa các dòng sau:
```gitignore
# File sao lưu tự động của MATLAB
*.asv
*.m~

# Thư mục cache Simulink và bộ dịch
slprj/
*.slxc

# File kết quả mô phỏng quá nặng (nếu không cần lưu lên git)
*.mat
```

### 2. Xử lý Submodule thư mục `AUV_simulation/MSS`
Trong dự án của bạn, thư mục `AUV_simulation/MSS` là một Git Submodule (kho code con của GS. Fossen). Khi bạn chạy lệnh `git status`, thỉnh thoảng sẽ thấy dòng:
```
modified:   AUV_simulation/MSS (modified content, untracked content)
```
* **Lý do:** Bạn có chỉnh sửa file hoặc sinh ra file rác bên trong thư mục `MSS`.
* **Cách xử lý:** 
  - Nếu chỉ sửa các file ở ngoài (như `Sensor/`, `TEST/`, `algo/`), bạn không cần quan tâm đến cảnh báo này.
  - Khi commit chỉ cần chỉ định các file mình làm việc:
    ```bash
    git add Sensor/ algo/ TEST/ *.m *.md
    git commit -m "nội dung commit"
    git push
    ```

---

## VI. BẢNG TRA CỨU NHANH (CHEAT SHEET)

| Thao tác | Câu lệnh Git | Ghi chú |
| :--- | :--- | :--- |
| **Kiểm tra trạng thái** | `git status` | Nên gõ đầu tiên trước mỗi thao tác |
| **Đưa tất cả vào hàng chờ** | `git add .` | Chuẩn bị đóng gói toàn bộ thay đổi |
| **Đưa 1 file vào hàng chờ** | `git add <đường_dẫn_file>` | Chỉ đóng gói file chỉ định |
| **Lưu đóng gói trên máy** | `git commit -m "mô tả"` | Lưu trữ vào lịch sử cục bộ |
| **Đẩy lên GitHub** | `git push origin main` | Đồng bộ bản lưu lên đám mây |
| **Kéo từ GitHub về máy** | `git pull origin main` | Cập nhật thay đổi mới nhất từ mạng |
| **Xem lịch sử ngắn gọn** | `git log --oneline -n 5` | Hiển thị 5 commit gần nhất |
| **Hủy sửa đổi ở file** | `git restore <file>` | Khôi phục file về trạng thái commit trước |



Ke Hoach Quy Trinh Terminal Clean Build Flash C2000
KẾ HOẠCH & HƯỚNG DẪN CHI TIẾT: CLEAN, BUILD VÀ FLASH CODE C2000 BẰNG TERMINAL

Mục tiêu: Cung cấp đầy đủ cú pháp lệnh dòng lệnh (Terminal / Command Prompt / PowerShell) để thực hiện toàn bộ quy trình:

Dọn dẹp sạch (clean) môi trường build.
Biên dịch song song (build) cả 2 nhân CPU1 Master và CPU2 ES-EKF.
Nạp firmware (flash) vào On-Chip Flash của TMS320F28379D qua JTAG XDS100v2 (DSLite).
Xác nhận LED nháy và kiểm tra giao tiếp UART.
Chạy mô phỏng HIL vòng kín không GUI (Headless mode) đảm bảo tốc độ thời gian thực 1:1 không còn bị lag GUI 272%.
1. THÔNG SỐ VÀ ĐƯỜNG DẪN CÔNG CỤ DÒNG LỆNH

Tất cả các lệnh Terminal được thực thi từ thư mục firmware:

Thư mục làm việc: C:\Users\Thinkpad\Desktop\BORESIGHT_ES_EKF\C2000_ESEKF19\c2000_firmware
Compiler C2000: C:\ti\ccs2101\ccs\tools\compiler\ti-cgt-c2000_25.11.1.LTS\bin\cl2000.exe
Make Tool: C:\ti\ccs2101\ccs\utils\bin\gmake.exe
JTAG Flash Programmer: C:\ti\ccs2101\ccs\ccs_base\DebugServer\bin\DSLite.exe
Cấu hình Target JTAG: target_config\TMS320F28379D_XDS100v2.ccxml
Cổng COM kết nối: COM17 (Baudrate 921600 bps, 8-N-1)
2. QUY TRÌNH THỰC THI (CÁCH 1: KHUYÊN DÙNG - BATCH SCRIPTS)

Đây là cách ngắn gọn và tiện lợi nhất, các script đã tự động trỏ đúng đường dẫn CCS v21 và thiết lập môi trường.

Mở PowerShell hoặc Command Prompt (cmd) tại thư mục dự án và chuyển vào thư mục firmware:

powershell
cd C:\Users\Thinkpad\Desktop\BORESIGHT_ES_EKF\C2000_ESEKF19\c2000_firmware
Bước 1: Clean sạch sẽ các file biên dịch cũ

Xóa toàn bộ các tệp trung gian (.obj, .pp, .out, .map) trong thư mục build/:

powershell
.\make.bat clean

(Hoặc trong CMD: make.bat clean)

Bước 2: Biên dịch cả hai nhân (CPU1 và CPU2)

Biên dịch CPU1 (EABI, SCIA 921600, VCU2 CRC) và CPU2 (COFF ABI, FPU32, ES-EKF chạy từ RAM GS):

powershell
.\make.bat all

Kết quả: Sinh ra 2 tệp nhị phân hoàn chỉnh:

build\bin\cpu1_master.out (Core 0)
build\bin\cpu2_esekf.out (Core 2)

(Gợi ý: Có thể chỉ biên dịch từng nhân riêng nếu muốn: .\make.bat cpu1 hoặc .\make.bat cpu2)

Bước 3: Nạp Flash JTAG xuống LaunchPad C2000

Nạp CPU2 vào Flash Bank 1 (Core 2), sau đó nạp CPU1 vào Flash Bank 0 (Core 0) kèm lệnh Reset & Run:

powershell
.\flash_c2000.bat

(Hoặc dùng lệnh make: .\make.bat flash)

TIP

Lệnh "1 PHÁT ĂN NGAY" (Clean + Build + Flash liên hoàn): Bạn có thể copy paste đúng 1 dòng này vào Terminal, hệ thống sẽ tự động dọn dẹp, biên dịch 2 nhân và nạp thẳng xuống mạch:

powershell
.\make.bat clean; .\make.bat all; .\flash_c2000.bat

(Trong CMD: make.bat clean && make.bat all && flash_c2000.bat)

3. QUY TRÌNH THỰC THI (CÁCH 2: GỌI TRỰC TIẾP LỆNH GMAKE & DSLITE)

Nếu muốn đưa vào pipeline tự động hoặc gọi tường minh từng công cụ TI CCS không thông qua batch file:

Trong PowerShell:
powershell
# 1. Chuyển thư mục
cd C:\Users\Thinkpad\Desktop\BORESIGHT_ES_EKF\C2000_ESEKF19\c2000_firmware
# 2. Clean
& "C:\ti\ccs2101\ccs\utils\bin\gmake.exe" -f Makefile clean
# 3. Biên dịch CPU1 và CPU2
& "C:\ti\ccs2101\ccs\utils\bin\gmake.exe" -f Makefile all
# 4. Nạp CPU2 vào Flash (Core 2: C28xx_CPU2)
& "C:\ti\ccs2101\ccs\ccs_base\DebugServer\bin\DSLite.exe" flash -c target_config/TMS320F28379D_XDS100v2.ccxml -n 2 -e build/bin/cpu2_esekf.out
# 5. Nạp CPU1 vào Flash (Core 0: C28xx_CPU1) và kích hoạt Reset Run
& "C:\ti\ccs2101\ccs\ccs_base\DebugServer\bin\DSLite.exe" flash -c target_config/TMS320F28379D_XDS100v2.ccxml -n 0 -e -r 1 -u build/bin/cpu1_master.out
4. QUY TRÌNH KIỂM TRA PHẦN CỨNG & CHẠY MÔ PHỎNG TỪ TERMINAL

Sau khi flash xong, bạn không cần mở giao diện MATLAB nặng nề mà có thể chạy kiểm thử hoàn toàn từ dòng lệnh:

Bước 4: Kiểm tra nhanh tín hiệu LED và bắt tay UART COM17

Quan sát trên bo mạch LAUNCHXL-F28379D:

Ngay sau khi nạp: 2 đèn LED LD2 (Xanh lá) và LD3 (Đỏ) sẽ nhấp nháy đồng thời đúng 6 lần trong ~1.2 giây để báo hiệu On-Chip Flash Bootloader & IPC Dual-Core đã sẵn sàng.
Sau đó: Đèn xanh LD2 chuyển sang nhịp tim Heartbeat 1 Hz (500ms Sáng / 500ms Tắt).
Chạy script xác thực UART nhanh từ Terminal:
powershell
cd C:\Users\Thinkpad\Desktop\BORESIGHT_ES_EKF
matlab -batch "flash_and_verify_c2000('COM17')"
Bước 5: Chạy Mô Phỏng HIL Vòng Kín Không GUI (Headless Mode)

Chế độ này đã tắt hoàn toàn giao diện 3D nặng gây lag 26.1ms, thay thế bằng log terminal gọn gàng mỗi 1 giây và bộ đồng bộ Zero-Drift Pacer:

Chạy chuẩn 1:1 Thời gian thực (100 Hz, tỷ số vận tốc 1.00x, thời gian thực tế = thời gian mô phỏng):

powershell
cd C:\Users\Thinkpad\Desktop\BORESIGHT_ES_EKF
matlab -batch "run_matlab_c2000_hil_closed_loop('SERIAL_C2000', 'COM17', 0.5);"

Chạy chế độ TURBO (Chạy hết tốc độ xử lý phần cứng, không trễ, hoàn thành 45 phút mô phỏng trong vài phút):

powershell
cd C:\Users\Thinkpad\Desktop\BORESIGHT_ES_EKF
matlab -batch "run_matlab_c2000_hil_closed_loop('SERIAL_C2000', 'COM17', 0.5, 'turbo');"

Sau khi mô phỏng kết thúc: MATLAB sẽ tự động xuất toàn bộ 7 Figure phân tích:

Figure 1: Đồ thị quỹ đạo 3D NED vòng kín và 12 Waypoints.
Figure 2: Hội tụ Boresight 3 trục (Roll, Pitch, Yaw) và Scale Factor DVL.
Figure 3: Sai số vị trí 3D so với Ground Truth của mô hình Fossen.
Figure Tab 7: Bảng tổng hợp chi tiết và biểu đồ phân bổ thời gian chiếm dụng (Execution Breakdown) của từng thành phần trong 1 chu kỳ 10ms (Fossen, Sensor, Controller, UART TX/RX, C2000 và Thời gian rỗi Idle).
5. BẢNG TỔNG HỢP TRA CỨU NHANH CÁC LỆNH (CHEAT SHEET)
Mục đích	Lệnh thực hiện (PowerShell / CMD)
Clean toàn bộ	.\make.bat clean
Biên dịch 2 nhân	.\make.bat all
Flash 2 nhân vào chip	.\flash_c2000.bat
Clean + Build + Flash	.\make.bat clean; .\make.bat all; .\flash_c2000.bat
Kiểm tra UART COM17	matlab -batch "flash_and_verify_c2000('COM17')"
Chạy HIL 1:1 (Real-Time)	matlab -batch "run_matlab_c2000_hil_closed_loop('SERIAL_C2000', 'COM17', 0.5);"
Chạy HIL Turbo	matlab -batch "run_matlab_c2000_hil_closed_loop('SERIAL_C2000', 'COM17', 0.5, 'turbo');"
6. KẾ HOẠCH BƯỚC TIẾP THEO
Xác nhận bạn muốn thực hiện chạy thử nghiệm ngay từ Terminal hay cần tùy chỉnh thêm tham số nào trong kịch bản.
Bạn có thể mở Terminal và thực hiện ngay lệnh nạp hoặc tôi có thể hỗ trợ chạy lệnh trực tiếp từ đây.