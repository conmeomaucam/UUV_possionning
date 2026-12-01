# HỒ SƠ DỮ LIỆU & BỐI CẢNH KỸ THUẬT TOÀN DIỆN (FULL CONTEXT FOR TECHNICAL REPORT)
**Đề tài:** Nghiên cứu, thiết kế và triển khai hệ thống dẫn đường tích hợp INS/DVL/GNSS/Từ kế/Áp kế sử dụng bộ lọc ES-EKF 19 trạng thái tự hiệu chuẩn trực tuyến sai số lắp đặt Boresight DVL & Scale Factor cho tàu ngầm tự hành AUV REMUS 100 trên vi điều khiển DSP Texas Instruments TMS320F28379D.

---

## 1. BỐI CẢNH ĐỀ TÀI & KIẾN TRÚC PHẦN CỨNG THỰC TẾ TRÊN TÀU AUV

### 1.1. Bài toán thực tiễn
Khi tàu ngầm tự hành (AUV REMUS 100) lặn sâu dưới mặt nước (mất hoàn toàn tín hiệu vệ tinh GNSS RTK trong thời gian dài 35–45 phút trên quãng đường > 5.6 km), hệ thống dẫn đường quán tính tích hợp cảm biến đo vận tốc Doppler bám đáy (INS/DVL Dead-Reckoning) là phương tiện định vị chủ đạo. Tuy nhiên, sai số lắp đặt cơ khí giữa hệ trục cảm biến DVL và hệ trục thân tàu (** góc lệch Boresight 3 trục Roll, Pitch, Yaw**) cùng sai số hệ số tỉ lệ (**Scale Factor**) của DVL sẽ gây ra thành phần vận tốc lệch ngang giả tạo. Khi tích phân theo thời gian trên quãng đường dài, chỉ cần lệch góc Boresight Yaw $+3.0^\circ$ và Scale Factor $+1.5\%$ sẽ làm vị trí ước lượng bị trôi dạt hàng trăm mét (vượt xa ngưỡng chuẩn hàng hải quốc tế $< 1.0\%\text{ DT}$ - Distance Traveled).

### 1.2. Kiến trúc phần cứng phân tán 2 tầng trên tàu AUV (Distributed Avionics Architecture)
Hệ thống điện tử hàng hải thực tế của tàu AUV được thiết kế theo kiến trúc phân tán gồm 2 tầng xử lý độc lập giao tiếp qua bus nối tiếp tốc độ cao:
1. **Tầng Tự hành & Điều khiển (Autopilot & Mission Computer - Triển khai trên bo mạch SOM - System-on-Module):**
   - Chạy hệ điều hành thời gian thực (Linux PREEMPT_RT / RTOS).
   - Đảm nhiệm: Quản lý kịch bản nhiệm vụ (Mission Planner 12 Waypoints), thuật toán dẫn đường thích nghi 3 chiều **ALOS3D (Adaptive Line-of-Sight 3D)**, và **Bộ điều khiển mặt trượt tích phân (Integral Sliding Mode Control - ISMC)** tính toán góc bẻ vây lái ($\delta_r, \delta_s$) và tốc độ vòng tua chân vịt ($n_p$).
2. **Tầng Định vị Dẫn đường Chính xác cao (Navigation Co-processor - Triển khai trên DSP TI C2000 TMS320F28379D Dual-Core):**
   - Thực thi thời gian thực cứng (Hard Real-Time) ở tần số cố định **100.00 Hz** ($\Delta t = 10,000\text{ }\mu\text{s}$).
   - Đảm nhiệm: Hợp nhất dữ liệu đa cảm biến (IMU 100 Hz, DVL 5 Hz, Áp kế 5 Hz, Từ kế 5 Hz, GNSS RTK 5 Hz khi nổi) bằng thuật toán **ES-EKF 19 trạng thái (Error-State Extended Kalman Filter)**, tự động ước lượng và bù trực tuyến góc lệch Boresight 3 trục và Scale Factor của DVL.

### 1.3. Bản chất kỹ thuật của hệ thống thử nghiệm HIL đã xây dựng
- Theo phân loại chuẩn công nghiệp (AIAA / IEEE / NASA), hệ thống thử nghiệm đã hoàn thiện thuộc cấp độ **Controller-in-the-Loop (C-HIL) / Processor-in-the-Loop (PIL) thời gian thực cho Bộ xử lý dẫn đường (Real-Time Navigation Co-processor HIL)**.
- **Bo mạch TI C2000 (LAUNCHXL-F28379D) là phần cứng thật 100%**, chạy mã máy C/FPU32 nạp trên bộ nhớ Flash/RAM của chip, tuyệt đối không dùng giả lập phần mềm trên PC (Zero PC Fallback).
- **Máy tính Host PC (MATLAB)** đóng đồng thời 2 vai trò trong vòng lặp khép kín 100 Hz:
  1. Mô phỏng môi trường biển và động lực học phi tuyến **Fossen 6 bậc tự do (6-DOF)** của tàu REMUS 100 (tích phân số Runge-Kutta bậc 4 - RK4) cùng mô hình vật lý của các cảm biến.
  2. Đóng vai trò **giả lập bo mạch SOM** (chạy thuật toán dẫn đường ALOS3D và điều khiển trượt SMC) nhận nghiệm ước lượng từ C2000 trả về qua cáp UART 921,600 bps để tính lệnh điều khiển khép vòng cho bước tiếp theo.

---

## 2. KIẾN TRÚC FIRMWARE TI C2000, GIAO THỨC NHỊ PHÂN & THUẬT TOÁN ES-EKF 19

### 2.1. Phân chia đa nhân trên DSP TI TMS320F28379D (200 MHz Dual-Core C28x + FPU32/TMU)
- **CPU1 (Master I/O Core - 200 MHz):**
  - Quản lý ngoại vi UART SCI-A ở tốc độ **921,600 bps** (sử dụng FIFO phần cứng).
  - Nhận gói tin cảm biến 104-byte từ Host, kiểm tra mã vòng **CRC16-CCITT** (đa thức `0x1021`, khởi tạo `0xFFFF`), giải mã các trường float32 và chuyển sang bộ nhớ chia sẻ liên nhân (**IPC Shared RAM**: `CPU1_TO_CPU2_MSG_RAM` và `CPU2_TO_CPU1_MSG_RAM`).
  - Nhận nghiệm ước lượng từ CPU2, đóng gói thành khung phản hồi 104-byte kèm thông số chẩn đoán thời gian thực (`t_calc_us`, `max_calc_us`, `overrun_count`, `crc_err_count`) và truyền trả về Host.
- **CPU2 (Dedicated EKF Co-processor - 200 MHz + FPU32 + TMU):**
  - Chạy độc lập hoàn toàn không bị gián đoạn bởi ngắt truyền thông.
  - Thực thi thuật toán căn chỉnh thô ban đầu (Coarse Alignment) và vòng lặp dự đoán - cập nhật của bộ lọc **ES-EKF 19 trạng thái** bằng số thực dấu phẩy động đơn chuẩn IEEE-754 (`float32`), tối ưu hóa bằng tập lệnh phần cứng FPU32 và Trigonometric Math Unit (TMU).
  - Sử dụng bộ đếm phần cứng `CPUTimer1` (độ phân giải $5\text{ ns}$ ở xung nhịp $200\text{ MHz}$) để đo chính xác thời gian thực thi $T_{\text{calc}}$ của từng bước lặp Kalman.

### 2.2. Cấu trúc khung truyền thông nhị phân 104-Byte (UART 921,600 bps, 8N1)
- **Khung truyền xuống C2000 (TX Frame - 104 Bytes):**
  - `Bytes 0..1` (2B): Header đồng bộ `0xAA55` (Little-Endian).
  - `Bytes 2..5` (4B): `step_idx` (`uint32`) - Chỉ số bước thời gian 100 Hz.
  - `Byte 6` (1B): `sensor_flags` (`uint8`) - Cờ báo cảm biến có dữ liệu mới (Bit 0: GNSS, Bit 1: Baro, Bit 2: DVL, Bit 3: Mag, Bit 4: Cờ kích hoạt bơm lỗi hướng khi lặn).
  - `Byte 7` (1B): `config_cmd` (`uint8`) - Lệnh cấu hình chế độ lọc (Bit 4 = `0x10`: Khóa cứng Boresight & Scale về 0 cho kịch bản đối chứng).
  - `Bytes 8..19` (12B): `accel_meas[3]` (`3 x float32`) - Gia tốc đo hệ thân $[f_x, f_y, f_z]^T\text{ (m/s}^2)$.
  - `Bytes 20..31` (12B): `gyro_meas[3]` (`3 x float32`) - Vận tốc góc hệ thân $[\omega_x, \omega_y, \omega_z]^T\text{ (rad/s)}$.
  - `Bytes 32..43` (12B): `dvl_meas[3]` (`3 x float32`) - Vận tốc DVL đo trong hệ tọa độ DVL $[v_{dx}, v_{dy}, v_{dz}]^T\text{ (m/s)}$.
  - `Bytes 44..71` (28B): `gnss_meas[7]` (`7 x float32`) - Gói GNSS $[p_N, p_E, p_D, v_N, v_E, v_D, \psi_{\text{gnss}}]^T$.
  - `Bytes 72..83` (12B): `mag_meas[3]` (`3 x float32`) - Từ trường đo hệ thân $[m_x, m_y, m_z]^T$.
  - `Bytes 84..87` (4B): `depth_meas` (`float32`) - Độ sâu áp kế $z_{\text{baro}}\text{ (m)}$.
  - `Bytes 88..99` (12B): Tham số phụ (`dt`, `lat_rad`, `injected_yaw_rad`).
  - `Bytes 100..101` (2B): Dự phòng.
  - `Bytes 102..103` (2B): `crc16` (`uint16`) - Mã kiểm tra CRC16-CCITT.

- **Khung phản hồi từ C2000 về Host (RX Frame - 104 Bytes):**
  - `Bytes 0..1` (2B): Header phản hồi `0x55AA`.
  - `Bytes 2..5` (4B): `step_idx` (`uint32`).
  - `Byte 6` (1B): `align_done` (`uint8`) - Trạng thái hoàn tất căn chỉnh ban đầu.
  - `Byte 7` (1B): `update_status_mask` (`uint8`) - Mặt nạ trạng thái cập nhật Kalman.
  - `Bytes 8..87` (80B): `state_est[20]` (`20 x float32`) - Vector trạng thái danh định 20 phần tử.
  - `Bytes 88..91` (4B): `t_calc_us` (`float32`) - Thời gian CPU2 tính toán bước hiện tại ($\mu\text{s}$).
  - `Bytes 92..95` (4B): `max_calc_us` (`float32`) - Thời gian tính toán cực đại tích lũy ($\mu\text{s}$).
  - `Bytes 96..99` (4B): `overrun_count` (`uint32`) - Số chu kỳ vượt quá $10,000\text{ }\mu\text{s}$.
  - `Bytes 100..101` (2B): `crc_err_count` (`uint16`) - Số lỗi CRC16 phát hiện được.
  - `Bytes 102..103` (2B): `crc16` (`uint16`).

### 2.3. Vector trạng thái của bộ lọc ES-EKF 19
- **Vector trạng thái danh định (Nominal State Vector $\mathbf{x} \in \mathbb{R}^{20}$):**
  $$\mathbf{x} = \begin{bmatrix} \mathbf{p}^n_{3\times 1} & \mathbf{v}^n_{3\times 1} & \mathbf{q}^n_{b, 4\times 1} & \mathbf{b}_{a, 3\times 1} & \mathbf{b}_{g, 3\times 1} & s_{\text{dvl}, 1\times 1} & \boldsymbol{\gamma}_{\text{bs}, 3\times 1} \end{bmatrix}^T$$
  Trong đó:
  - `state_est[1..3]`: Vị trí hệ tọa độ địa phương NED $\mathbf{p}^n = [p_N, p_E, p_D]^T\text{ (m)}$.
  - `state_est[4..6]`: Vận tốc hệ NED $\mathbf{v}^n = [v_N, v_E, v_D]^T\text{ (m/s)}$.
  - `state_est[7..10]`: Quaternion tư thế $\mathbf{q}_b^n = [q_w, q_x, q_y, q_z]^T$.
  - `state_est[11..13]`: Trôi gia tốc kế (Accelerometer bias) $\mathbf{b}_a\text{ (m/s}^2)$.
  - `state_est[14..16]`: Trôi con quay hồi chuyển (Gyroscope bias) $\mathbf{b}_g\text{ (rad/s)}$.
  - `state_est[17]`: Hệ số tỉ lệ DVL (Scale factor) $s_{\text{dvl}}$.
  - `state_est[18..20]`: Góc lệch lắp đặt Boresight DVL 3 trục $\boldsymbol{\gamma}_{\text{bs}} = [\phi_{\text{bs}}, \theta_{\text{bs}}, \psi_{\text{bs}}]^T\text{ (rad)}$.
- **Vector trạng thái sai số (Error-State Vector $\delta\mathbf{x} \in \mathbb{R}^{19}$):**
  $$\delta\mathbf{x} = \begin{bmatrix} \delta\mathbf{p}^n_{3\times 1} & \delta\mathbf{v}^n_{3\times 1} & \delta\boldsymbol{\theta}_{3\times 1} & \delta\mathbf{b}_{a, 3\times 1} & \delta\mathbf{b}_{g, 3\times 1} & \delta s_{\text{dvl}, 1\times 1} & \delta\boldsymbol{\gamma}_{\text{bs}, 3\times 1} \end{bmatrix}^T$$
- **Phương trình đo vận tốc DVL có hiệu ứng cánh tay đòn (Lever-arm), Boresight và Scale Factor:**
  $$\tilde{\mathbf{v}}_{\text{dvl}} = (1 + s_{\text{dvl}}) \cdot \mathbf{C}_b^d(\boldsymbol{\gamma}_{\text{bs}}) \cdot (\mathbf{v}^b + \boldsymbol{\omega}_{ib}^b \times \mathbf{l}_{\text{dvl}}^b) + \boldsymbol{\eta}_{\text{dvl}}$$

---

## 3. THÔNG SỐ CẢM BIẾN & KỊCH BẢN HÀNH TRÌNH 12 WAYPOINTS

### 3.1. Thông số kỹ thuật các cảm biến trong mô phỏng HIL
1. **Hệ thống IMU/AHRS/GNSS VectorNav VN-210-S (Tactical Grade - Tần số IMU 100 Hz, Từ kế 5 Hz, GNSS 5 Hz):**
   - **Con quay hồi chuyển (Gyroscope):**
     - Mật độ nhiễu góc (ARW): $5.0^\circ/\text{hr}/\sqrt{\text{Hz}}$.
     - Độ bất ổn định trôi trong quá trình chạy (In-run Bias Instability): $0.6^\circ/\text{hr}$, thời hằng Gauss-Markov $\tau_g = 3600\text{ s}$.
   - **Gia tốc kế (Accelerometer):**
     - Mật độ nhiễu vận tốc (VRW): $0.04\text{ mg}/\sqrt{\text{Hz}}$.
     - Độ bất ổn định trôi (In-run Bias Instability): $< 10\text{ }\mu\text{g}$, thời hằng Gauss-Markov $\tau_a = 1800\text{ s}$.
   - **Từ kế 3 trục (Magnetometer - 5 Hz):**
     - Độ chính xác góc hướng từ trường tổng hợp (sau hiệu chuẩn Hard/Soft Iron dư và nhiễu biến thiên Gauss-Markov dưới nước): $\sigma_{\psi,\text{mag}} = 2.0^\circ\text{ RMS}$ (đồng bộ chuẩn Datasheet VN-210-S).
   - **Bộ thu GNSS RTK (5 Hz - Chỉ hoạt động khi tàu nổi trên mặt nước):**
     - Sai số vị trí ngang: $\sigma_{p,h} = 0.015\text{ m RMS}$, vị trí đứng: $\sigma_{p,v} = 0.020\text{ m RMS}$.
     - Sai số vận tốc GNSS Doppler: $\sigma_{v,\text{gnss}} = 0.05\text{ m/s}$.
     - **Ngắt hoàn toàn (GNSS Cut-off)** khi tàu bắt đầu lặn xuống độ sâu $z > 0.5\text{ m}$ sau thời điểm $t \ge 410\text{ s}$.
2. **Cảm biến đo vận tốc Doppler DVL Water Linked A125 (5 Hz):**
   - Nhiễu sàn vận tốc (Noise floor): $0.002\text{ m/s}$ ($2\text{ mm/s}$).
   - Độ dốc nhiễu theo vận tốc (Noise slope): $0.15\%$ ($0.0015 \times \|\mathbf{v}\|$).
   - Cánh tay đòn lắp đặt (Lever-arm từ tâm IMU tới DVL): $\mathbf{l}_{\text{dvl}}^b = [0.5, -0.1, 0.2]^T\text{ m}$.
   - **Sai số lắp đặt thực tế đưa vào mô hình (Ground Truth Faults):**
     - **Góc lệch Boresight thật:** $\boldsymbol{\gamma}_{\text{bs,true}} = [+1.5^\circ, -2.0^\circ, +3.0^\circ]^T$ (Roll $= +1.5^\circ$, Pitch $= -2.0^\circ$, Yaw $= +3.0^\circ$).
     - **Hệ số tỉ lệ Scale Factor thật:** $s_{\text{true}} = +1.50\%$ ($0.015$).
3. **Cảm biến áp suất đo độ sâu Bar10XT / Bar30 (5 Hz):**
   - Nhiễu đo độ sâu danh định: $\sigma_z = 0.02\text{ m}$.

### 3.2. Bảng tọa độ 12 Waypoints nhiệm vụ (Có cơ động chữ S và chạy ngược chiều trên mặt nước để kích thích khả năng quan sát Boresight trước khi lặn)
- **Tọa độ gốc địa lý WGS-84 (WP1):** Vĩ độ $\text{Lat}_0 = 20.720000^\circ\text{ N}$, Kinh độ $\text{Lon}_0 = 107.090000^\circ\text{ E}$.
- **Sai số góc hướng khởi tạo ban đầu:** $+1.00^\circ$.
- **Tổng thời gian chạy thực nghiệm:** $2,668.00\text{ giây}$ ($44.47\text{ phút} = 266,801\text{ chu kỳ @ 100 Hz}$).

| Waypoint | North $x$ (m) | East $y$ (m) | Độ sâu Down $z$ (m) | Tốc độ đặt (m/s) | Giai đoạn hoạt động & Ý nghĩa kỹ thuật |
|:---:|:---:|:---:|:---:|:---:|:---|
| **WP1** | $0.0$ | $0.0$ | $0.0$ | $3.00$ | Điểm xuất phát trên mặt nước (Khởi tạo & Căn chỉnh tĩnh) |
| **WP2** | $0.0$ | $120.0$ | $0.0$ | $3.00$ | Chạy thẳng mặt nước hướng Đông (Có GNSS RTK) |
| **WP3** | $-30.0$ | $270.0$ | $0.0$ | $3.00$ | Cơ động chữ S mặt nước (Kích thích quan sát liên trục) |
| **WP4** | $30.0$ | $420.0$ | $0.0$ | $3.00$ | Cơ động chữ S mặt nước |
| **WP5** | $40.0$ | $180.0$ | $0.0$ | $3.00$ | **Chặng quay ngược chiều (Reciprocal track)** tách Boresight khỏi bias từ kế |
| **WP6** | $-30.0$ | $570.0$ | $0.0$ | $3.00$ | Quay lại hành trình chính trên mặt nước, hoàn tất hội tụ Boresight |
| **WP7** | $0.0$ | $720.0$ | $0.0$ | $3.00$ | Điểm chuẩn bị lặn (Tại $t \approx 587.69\text{ s}$, tàu vượt $z > 0.5\text{ m}$ -> **CẮT GNSS**) |
| **WP8** | $3.6$ | $1500.4$ | $50.0$ | $2.50$ | **Lặn ngầm sâu $50\text{ m}$** (Mất GNSS hoàn toàn - INS/DVL Dead Reckoning) |
| **WP9** | $56.9$ | $2582.1$ | $50.0$ | $2.50$ | Hành trình tuần tra ngầm ở độ sâu $50\text{ m}$ |
| **WP10** | $-23.0$ | $2928.6$ | $30.0$ | $1.50$ | Chuyển tầng độ sâu lên $30\text{ m}$ |
| **WP11** | $-0.8$ | $4379.2$ | $30.0$ | $3.00$ | Hành trình ngầm cự ly dài ở độ sâu $30\text{ m}$ |
| **WP12** | $14.7$ | $6446.6$ | $0.0$ | $3.50$ | Điểm đích nhiệm vụ (Nổi lên kết thúc hành trình ở $t = 2,668.0\text{ s}$) |

---

## 4. SỐ LIỆU ĐỐI CHỨNG ĐỊNH LƯỢNG TRÍCH XUẤT CHÍNH XÁC TỪ 2 FILE `.MAT`

Dữ liệu dưới đây được trích xuất **chính xác 100% đến từng chữ số thập phân** từ 2 file log phần cứng thực tế:
1. **File 1 (Kịch bản CÓ ước lượng Boresight - ES-EKF 19):** `ket_qua_hil_c2000_vong_kin.mat`
   - Dung lượng: `25,809,312 bytes` (~25.8 MB), tạo lúc `Sat Nov 7 16:48:59 2026`.
   - Tổng số mẫu: `N = 266,801` mẫu ($\Delta t = 0.01\text{ s}$, thời gian $2,668.00\text{ s}$).
   - Tổng quãng đường tàu chạy thực tế: `total_dist = 7,175.1123 m` ($7.18\text{ km}$).
   - Thời điểm bắt đầu lặn ngầm cắt GNSS: `t_dive = 587.69 s` (Mẫu thứ `58,770`).
   - Quãng đường chạy mặt nước: `dist_surface = 1,503.4690 m` (`N_surf = 58,770` mẫu).
   - Quãng đường chạy lặn ngầm không có GNSS: `dist_dive = 5,671.6433 m` (`N_dive = 208,031` mẫu, kéo dài $2,080.31\text{ s} \approx 34.67\text{ phút}$).

2. **File 2 (Kịch bản KHÔNG ước lượng Boresight - Khóa Boresight = 0, Scale = 0):** `ket_qua_hil_c2000_khong_boresight.mat`
   - Dung lượng: `25,719,439 bytes` (~25.7 MB), tạo lúc `Sat Nov 7 17:41:41 2026`.
   - Tổng số mẫu: `N = 266,801` mẫu ($\Delta t = 0.01\text{ s}$, thời gian $2,668.00\text{ s}$).
   - Tổng quãng đường tàu chạy thực tế: `total_dist = 7,283.0550 m` (dài hơn do quỹ đạo ước lượng bị lệch kéo tàu đi vòng).
   - Thời điểm bắt đầu lặn ngầm cắt GNSS: `t_dive = 496.74 s`.
   - Quãng đường chạy mặt nước: `dist_surface = 1,255.8146 m`.
   - Quãng đường chạy lặn ngầm: `dist_dive = 6,027.2404 m`.

### 4.1. Bảng tổng hợp đối chứng 25 chỉ số kỹ thuật (Có Boresight vs Không Boresight)

| STT | Nhóm Chỉ Số | Tên Tham Số Đánh Giá Định Lượng | KHÔNG Ước Lượng BS (Khóa $0^\circ, 0\%$) | CÓ Ước Lượng BS (ES-EKF 19 C2000) | Độ Giảm Sai Lệch / Cải Thiện | Đánh Giá Chuẩn Kỹ Thuật |
|:---:|:---|:---|:---:|:---:|:---:|:---|
| **1** | **VỊ TRÍ (CUỐI)** | **Sai số vị trí 3D cuối hành trình ($\text{m}$)** | **$424.9578\text{ m}$** | **$13.2263\text{ m}$** | **Giảm $411.7315\text{ m}$ ($-96.89\%$)** | **Khử trôi dạt vượt trội** |
| **2** | | **Tỷ lệ trôi dạt theo cự ly lặn ($\%\text{ DT}$)** | **$7.0506\%\text{ DT}$** | **$0.2332\%\text{ DT}$** | **Giảm $96.69\%$ tỷ lệ dạt** | **Đạt chuẩn quốc tế ($<1.0\%$)** |
| **3** | | Sai số vị trí cuối trục North $e_N(T)$ ($\text{m}$) | $-336.5664\text{ m}$ | $+3.7502\text{ m}$ | Giảm $332.8162\text{ m}$ ($-98.89\%$) | Triệt tiêu dạt ngang |
| **4** | | Sai số vị trí cuối trục East $e_E(T)$ ($\text{m}$) | $-108.8900\text{ m}$ | $+12.6835\text{ m}$ | Giảm $96.2065\text{ m}$ ($-88.35\%$) | Triệt tiêu dạt dọc |
| **5** | | Sai số vị trí cuối trục Down $e_D(T)$ ($\text{m}$) | $+235.4892\text{ m}$ | $-0.0153\text{ m}$ | Giảm $235.4739\text{ m}$ ($-99.99\%$) | Bám chặt độ sâu áp kế |
| **6** | | Sai số vị trí 3D cực đại $\max \|e_p\|$ ($\text{m}$) | $424.9590\text{ m}$ | $13.2263\text{ m}$ | Giảm $411.7327\text{ m}$ ($-96.89\%$) | Luôn giới hạn $< 13.3\text{ m}$ |
| **7** | **RMSE VỊ TRÍ** | **RMSE Vị trí 3D giai đoạn lặn ($\text{m}$)** | **$250.7329\text{ m}$** | **$5.7175\text{ m}$** | **Giảm $245.0154\text{ m}$ ($-97.72\%$)** | **Độ chính xác rất cao** |
| **8** | **(KHI LẶN)** | RMSE Vị trí trục North khi lặn ($\text{m}$) | $199.9906\text{ m}$ | $3.0369\text{ m}$ | Giảm $196.9537\text{ m}$ ($-98.48\%$) | Khử hoàn toàn lệch chéo |
| **9** | | RMSE Vị trí trục East khi lặn ($\text{m}$) | $61.2847\text{ m}$ | $4.8443\text{ m}$ | Giảm $56.4404\text{ m}$ ($-92.10\%$) | Khử hoàn toàn lỗi Scale |
| **10** | | RMSE Vị trí trục Down khi lặn ($\text{m}$) | $138.2567\text{ m}$ | $0.0106\text{ m}$ | Giảm $138.2461\text{ m}$ ($-99.99\%$) | Độ sâu chính xác cỡ cm |
| **11** | **RMSE VỊ TRÍ** | **RMSE Vị trí 3D toàn hành trình ($\text{m}$)** | **$221.4103\text{ m}$** | **$5.0502\text{ m}$** | **Giảm $216.3601\text{ m}$ ($-97.72\%$)** | **$0.0704\%\text{ tổng cự ly}$** |
| **12** | **(TOÀN BỘ)** | RMSE Vị trí mặt phẳng ngang 2D ($\text{m}$) | $184.7080\text{ m}$ | $5.0502\text{ m}$ | Giảm $179.6578\text{ m}$ ($-97.27\%$) | Bám sát mặt bằng 2D |
| **13** | | RMSE Vị trí 3D giai đoạn mặt nước ($\text{m}$) | $4.0779\text{ m}$ | $0.2603\text{ m}$ | Giảm $3.8176\text{ m}$ ($-93.62\%$) | Không còn xung đột GNSS/DVL|
| **14** | **RMSE VẬN TỐC**| **RMSE Vận tốc 3D khi lặn (Lọc mịn 0.5s)** | **$0.1973\text{ m/s}$** | **$0.0225\text{ m/s}$** | **Giảm $0.1748\text{ m/s}$ ($-88.60\%$)** | **Từ $19.7\text{ cm/s}$ xuống $2.3\text{ cm/s}$** |
| **15** | **(KHI LẶN)** | RMSE Vận tốc North $v_N$ khi lặn ($\text{m/s}$) | $0.1561\text{ m/s}$ | $0.0191\text{ m/s}$ | Giảm $0.1370\text{ m/s}$ ($-87.76\%$) | Khử vận tốc dạt ngang |
| **16** | | RMSE Vận tốc East $v_E$ khi lặn ($\text{m/s}$) | $0.0527\text{ m/s}$ | $0.0110\text{ m/s}$ | Giảm $0.0417\text{ m/s}$ ($-79.13\%$) | Khử vận tốc dạt dọc |
| **17** | | RMSE Vận tốc Down $v_D$ khi lặn ($\text{m/s}$) | $0.1086\text{ m/s}$ | $0.0043\text{ m/s}$ | Giảm $0.1043\text{ m/s}$ ($-96.04\%$) | Khử vận tốc trôi đứng |
| *14b* | *(Đạo hàm thô)* | *RMSE Vận tốc 3D khi lặn (Raw gradient)* | *$0.2097\text{ m/s}$* | *$0.0697\text{ m/s}$* | *Giảm $0.1400\text{ m/s}$ ($-66.76\%$)* | *Số liệu hiển thị trên Fig 6 cũ*|
| *15b* | *(Đạo hàm thô)* | *RMSE Vận tốc $[v_N, v_E, v_D]$ (Raw gradient)*| *$[0.1692, 0.0562, 0.1105]$*| *$[0.0622, 0.0217, 0.0226]$*| *Giảm $[63.2\%, 61.4\%, 79.5\%]$* | *Tương ứng các subplot Fig 6* |
| **18** | **BORESIGHT** | **Boresight Roll ước lượng cuối ($\phi_{\text{bs}}$)**| $0.0000^\circ$ (Khóa) | **$+1.4704^\circ$** | Sai số $0.0296^\circ$ (Giảm $98.03\%$) | Thật: $+1.5000^\circ$ (KPI $<0.6^\circ$)|
| **19** | **& SCALE DVL** | **Boresight Pitch ước lượng cuối ($\theta_{\text{bs}}$)**| $0.0000^\circ$ (Khóa) | **$-2.0071^\circ$** | Sai số $0.0071^\circ$ (Giảm $99.64\%$) | Thật: $-2.0000^\circ$ (KPI $<0.6^\circ$)|
| **20** | | **Boresight Yaw ước lượng cuối ($\psi_{\text{bs}}$)** | $0.0000^\circ$ (Khóa) | **$+3.0110^\circ$** | Sai số $0.0110^\circ$ (Giảm $99.63\%$) | Thật: $+3.0000^\circ$ (KPI $<0.6^\circ$)|
| **21** | | **RMSE Boresight 3D tổng hợp khi lặn** | **$3.9051^\circ$** | **$0.0324^\circ$** | **Giảm $3.8727^\circ$ ($-99.17\%$)** | **Hội tụ chính xác tuyệt đối** |
| **22** | | **Scale Factor DVL ước lượng cuối ($s_{\text{dvl}}$)**| $0.0000\%$ (Khóa) | **$+1.4931\%$** | Sai số $0.0069\%$ (Giảm $99.54\%$) | Thật: $+1.5000\%$ (KPI $<1.0\%$)|
| **23** | **TƯ THẾ EULER**| **RMSE Góc hướng Yaw / Heading ($\psi$)** | **$0.3728^\circ$** | **$0.1670^\circ$** | **Cải thiện $0.2058^\circ$ ($-55.20\%$)** | **Bám sát hướng thật (< $0.4^\circ$)**|
| **24** | | RMSE Góc chúi Pitch ($\theta$) | $0.0614^\circ$ | $0.0597^\circ$ | Cải thiện $0.0017^\circ$ | Chuẩn xác theo AHRS |
| **25** | | RMSE Góc nghiêng Roll ($\phi$) | $0.0642^\circ$ | $0.0640^\circ$ | Cải thiện $0.0002^\circ$ | Chuẩn xác theo AHRS |

---

### 4.2. Giải thích bản chất vật lý hàng hải (Điểm nhấn quan trọng để viết lập luận trong báo cáo)
**Câu hỏi phản biện thường gặp:** *"Tại sao góc hướng Yaw của tàu ở cả 2 trường hợp đều rất nhỏ ($\text{RMSE} = 0.3728^\circ$ khi không có Boresight và $0.1670^\circ$ khi có Boresight), tức là mũi tàu không hề bị lệch hướng, nhưng quỹ đạo vị trí của trường hợp Không Boresight lại bị trôi dạt tới $424.96\text{ m}$?"*

**Luận giải vật lý chính xác:**
1. **Phân biệt góc hướng thân tàu (Vehicle Body Heading $\psi$) và góc lắp đặt cảm biến DVL (DVL Boresight $\boldsymbol{\gamma}_{\text{bs}}$):**
   - Góc hướng thân tàu $\psi$ được đo trực tiếp bởi con quay hồi chuyển Gyroscope (100 Hz) và Từ kế 3 trục VN-210-S (5 Hz) gắn cố định trên vỏ tàu. Do đó, ở cả hai kịch bản, bộ lọc đều xác định đúng hướng mũi tàu đang trỏ về đâu trong hệ tọa độ Bắc-Đông-Xuống (NED) với sai số rất nhỏ ($< 0.38^\circ$).
2. **Cơ chế sinh vận tốc ảo do lệch trục cơ khí DVL Boresight $[+1.5^\circ, -2.0^\circ, +3.0^\circ]$:**
   - Đầu đo DVL bị lắp lệch cơ khí so với trục dọc thân tàu một góc Yaw $\psi_{\text{bs}} = +3.0^\circ$ và góc Pitch $\theta_{\text{bs}} = -2.0^\circ$.
   - Khi tàu AUV di chuyển dọc theo hành trình hướng Đông với vận tốc trung bình $U \approx 2.5 - 3.0\text{ m/s}$:
     - Góc lệch Boresight Yaw $+3.0^\circ$ làm chùm tia DVL chiếu lệch sang ngang, tạo ra thành phần vận tốc ngang giả tạo (trục North):
       $$v_{\text{cross},N} \approx -U \cdot \sin(3.0^\circ) \approx -0.156\text{ m/s}\text{ (tương ứng }\text{RMSE } v_N = 0.1561\text{ m/s)}$$
     - Góc lệch Boresight Pitch $-2.0^\circ$ chiếu vận tốc dọc của tàu vào trục đứng của DVL, tạo ra vận tốc đứng giả tạo $v_D \approx U \cdot \sin(-2.0^\circ) \approx -0.105\text{ m/s}$ (tương ứng $\text{RMSE } v_D = 0.1086\text{ m/s}$).
     - Sai số Scale Factor $+1.5\%$ làm vận tốc dọc trục East bị dư thêm $\approx 0.05\text{ m/s}$ ($\text{RMSE } v_E = 0.0527\text{ m/s}$).
3. **Sự tích lũy sai số khi tích phân Dead-Reckoning trên cự ly lặn $\approx 6,000\text{ m}$:**
   - Khi **KHÔNG ước lượng Boresight**, bộ lọc giả định ma trận lắp đặt DVL là ma trận đơn vị ($\mathbf{C}_b^d = \mathbf{I}_3$). Toàn bộ vận tốc lệch chéo $[-0.156, +0.053, -0.109]\text{ m/s}$ bị bộ lọc hiểu nhầm là tàu đang bị dòng hải lưu đẩy trôi ngang và chìm xuống.
   - Tích phân liên tục sai số vận tốc này trong suốt $2,080\text{ giây}$ lặn ngầm ($D_{\text{dive}} \approx 6,027\text{ m}$):
     - Trôi dạt ngang trục North: $\Delta P_N \approx -6,027 \times \sin(3.0^\circ) \approx \mathbf{-315.4\text{ m}}$ (thực tế đo trong log: **$-336.57\text{ m}$**).
     - Trôi dạt dọc trục East do Scale Factor $+1.5\%$: $\Delta P_E \approx -6,027 \times 0.015 \approx \mathbf{-90.4\text{ m}}$ (thực tế đo trong log: **$-108.89\text{ m}$**).
     - Trôi dạt đứng trục Down do Boresight Pitch $-2.0^\circ$ xung đột với áp kế: **$-235.49\text{ m}$**.
     - Tổng hợp sai số 3D cuối hành trình lên tới:
       $$\|e_{\text{pos}}(T)\|_2 = \sqrt{(-336.57)^2 + (-108.89)^2 + (235.49)^2} = \mathbf{424.96\text{ m}}\text{ (tương đương }7.05\%\text{ DT)}$$
   - Khi **CÓ ước lượng Boresight (ES-EKF 19 trên C2000)**, ngay trong giai đoạn chạy mặt nước có cơ động chữ S và chạy ngược chiều (WP1 $\to$ WP7), bộ lọc đã nhận diện chính xác $\hat{\boldsymbol{\gamma}}_{\text{bs}} = [+1.4704^\circ, -2.0071^\circ, +3.0110^\circ]$ và $\hat{s} = +1.4931\%$. Khi lặn xuống ngầm, ma trận quay $\mathbf{C}_b^d(\hat{\boldsymbol{\gamma}}_{\text{bs}})$ xoay ngược vector vận tốc DVL về đúng trục thân tàu, khử sạch $96.89\%$ sai số vị trí, giữ sai số đích chỉ còn **$13.23\text{ m}$ ($0.233\%\text{ DT}$)**.

---

## 5. SỐ LIỆU PHÂN TÍCH CHUỖI THỜI GIAN THỰC THI 100 HZ & ĐỘ ỔN ĐỊNH THỜI GIAN THỰC

Dữ liệu đo kiểm thời gian thực thi từng thành phần trong mỗi chu kỳ $10,000\text{ }\mu\text{s}$ ($100.00\text{ Hz}$) trích xuất từ `ket_qua_hil_c2000_vong_kin.mat` trên mẫu thống kê `266,787` chu kỳ ổn định (bỏ qua 14 chu kỳ khởi tạo đầu tiên):

### 5.1. Bảng phân bổ thời gian thực thi chi tiết trong 1 chu kỳ $10,000\text{ }\mu\text{s}$

| STT | Thành Phần Chức Năng Trong Chu Kỳ Khép Vòng | Nơi Thực Thi | Trung Bình ($\mu\text{s}$) | Phân Vị $P_{99.9}$ ($\mu\text{s}$) | Cực Đại ($\mu\text{s}$) | Tỷ Lệ Chu Kỳ (%) | Đánh Giá Kỹ Thuật |
|:---:|:---|:---:|:---:|:---:|:---:|:---:|:---|
| **1** | Động lực học Fossen 6-DOF (Tích phân RK4 `remus100`) | Host PC | $637.1\text{ }\mu\text{s}$ | $1,930.7\text{ }\mu\text{s}$ | $4,612.9\text{ }\mu\text{s}$ | $6.4\%$ | Xuất sắc, cực nhẹ |
| **2** | Sinh dữ liệu cảm biến vật lý & Đóng gói Frame TX (104B)| Host PC | $105.0\text{ }\mu\text{s}$ | $276.2\text{ }\mu\text{s}$ | $4,570.2\text{ }\mu\text{s}$ | $1.0\%$ | Tức thời |
| **3** | **Khứ hồi phần cứng (Đóng gói xong $\to$ CPU2 $\to$ Giải mã RX)**| **UART + C2000** | **$3,694.3\text{ }\mu\text{s}$**| **$6,263.9\text{ }\mu\text{s}$**| **$13,834.7\text{ }\mu\text{s}$**| **$36.9\%$** | **Ổn định 921.6 kbps**|
| *3a* | *├─ Truyền cáp vật lý UART lý thuyết (104B TX + 104B RX)*| Cáp nối tiếp | $2,256.9\text{ }\mu\text{s}$ | $2,256.9\text{ }\mu\text{s}$ | $2,256.9\text{ }\mu\text{s}$ | $22.6\%$ | Vật lý cố định 921.6k|
| *3b* | *├─ **Thuật toán ES-EKF 19 trên DSP TI C2000 (CPU2)*** | **DSP CPU2** | **$394.5\text{ }\mu\text{s}$** | **$2,580.4\text{ }\mu\text{s}$**| **$2,647.7\text{ }\mu\text{s}$**| **$3.9\%$** | **FPU32 200MHz tối ưu**|
| *3c* | *└─ Độ trễ đệm chip USB-UART FTDI FT2232H & Giải mã* | Chip FT2232H | $1,042.9\text{ }\mu\text{s}$ | $1,938.1\text{ }\mu\text{s}$ | $11,262.9\text{ }\mu\text{s}$ | $10.4\%$ | USB Polling Latency |
| **4** | Dẫn đường ALOS3D & Điều khiển mặt trượt SMC | Host PC (SOM)| $66.6\text{ }\mu\text{s}$ | $201.3\text{ }\mu\text{s}$ | $11,941.5\text{ }\mu\text{s}$ | $0.7\%$ | Tức thời |
| **[KQ]**| **TỔNG XỬ LÝ THỰC TẾ (1 + 2 + 3 + 4, chưa tính chờ)** | **Toàn vòng lặp**| **$4,503.1\text{ }\mu\text{s}$**| **$7,262.7\text{ }\mu\text{s}$**| **$16,426.0\text{ }\mu\text{s}$**| **$45.0\%$** | **Dư $55.0\%$ chu kỳ**|
| **5** | Nhàn rỗi / Chờ đồng bộ nhịp 100 Hz (Pacing Idle) | Zero-Drift Pacer| $5,465.3\text{ }\mu\text{s}$ | $6,470.5\text{ }\mu\text{s}$ | $7,568.7\text{ }\mu\text{s}$ | $54.7\%$ | Dự trữ an toàn lớn |
| **[TỔNG]**| **TOÀN BỘ 1 CHU KỲ HOÀN CHỈNH (100.00 HZ)** | **Hệ thống HIL** | **$9,999.5\text{ }\mu\text{s}$**| **$10,036.9\text{ }\mu\text{s}$**| **$17,904.1\text{ }\mu\text{s}$**| **$100.0\%$**| **Chuẩn 100.00 Hz** |

*(Lưu ý đối chiếu: Ở kịch bản Không Boresight, thời gian tính toán trên DSP C2000 CPU2 trung bình là $357.55\text{ }\mu\text{s}$ và cực đại là $1,761.90\text{ }\mu\text{s}$, tức là việc ước lượng thêm 4 trạng thái Boresight & Scale Factor trên C2000 chỉ làm tăng thời gian trung bình thêm $37\text{ }\mu\text{s}$ — một chi phí tính toán cực nhỏ đổi lại việc giảm $96.9\%$ sai số vị trí!).*

### 5.2. Bảng thống kê và giải trình hiện tượng vượt ngưỡng chu kỳ (Overrun Analysis)

| Chỉ Tiêu Kiểm Định Độ Trễ Chu Kỳ ($> 10,000\text{ }\mu\text{s}$) | Bộ Phận Kiểm Định | Số Chu Kỳ Vượt Ngưỡng | Tỷ Lệ Vượt (%) | Độ Tin Cậy Đạt Được (%) | Kết Luận Nghiệm Thu |
|:---|:---:|:---:|:---:|:---:|:---|
| **1. Thời gian tính toán ES-EKF 19 trên DSP** | **Chip TI C2000 (CPU2)**| **$0 / 266,787$** | **$0.0000\%$** | **$100.0000\%$** | **Thời gian thực cứng tuyệt đối (Hard Real-Time)** |
| **2. Thời gian khứ hồi giao tiếp (Roundtrip)** | Cáp UART + Đệm USB | $1 / 266,787$ | $0.0004\%$ | $99.9996\%$ | Do trễ đệm USB FTDI trên Windows |
| **3. Tổng thời gian xử lý thực tế (1+2+3+4)** | Toàn hệ thống PC + C2000| **$3 / 266,787$** | **$0.0011\%$** | **$99.9989\%$** | **Do ngắt đa nhiệm của HĐH Windows trên PC** |

**Luận giải kỹ thuật về con số "3 / 266,787 chu kỳ" trên PC và "0 / 266,787 chu kỳ" trên C2000:**
1. **Trên vi điều khiển TI C2000 (CPU2):** Số chu kỳ trễ là **$0$ tuyệt đối ($0.0000\%$)**. Ở các bước chỉ dự đoán quán tính IMU (95% số bước), CPU2 chỉ mất $\approx 260\text{ }\mu\text{s}$. Ở các bước cập nhật đồng thời toàn bộ cảm biến 5 Hz (mỗi 20 bước), CPU2 mất tối đa $2,647.7\text{ }\mu\text{s}$, chỉ bằng $26.5\%$ giới hạn $10,000\text{ }\mu\text{s}$ (dự trữ an toàn trên chip đạt $> 73.5\%$).
2. **Nguồn gốc của 3 chu kỳ vượt $10\text{ ms}$ trên máy tính Host PC ($0.0011\%$):**
   - Máy tính PC chạy hệ điều hành Windows (phi thời gian thực - Non-RTOS). Trong $44.5\text{ phút}$ chạy liên tục, có đúng 3 thời điểm tiến trình nền của Windows (DPC Interrupt / USB Host Controller Buffer Stall trên chip cầu nối USB-UART FTDI FT2232H) giữ gói tin hoặc tạm ngắt luồng MATLAB trong khoảng $4 - 6\text{ ms}$, làm tổng thời gian bước đó nhô lên $16.4\text{ ms}$.
   - **Không gây ảnh hưởng đến điều khiển tàu:** Tỷ lệ này chỉ chiếm $0.0011\%$ ($99.9989\%$ số bước hoàn hảo). Hơn nữa, tàu ngầm REMUS 100 nặng $45\text{ kg}$ có hằng số thời gian quán tính thủy động lực học lớn ($\tau \approx 0.5 - 1.0\text{ s} = 500 - 1,000\text{ ms}$), nên 3 nhịp trễ $6\text{ ms}$ rải rác trong 45 phút hoàn toàn bị triệt tiêu bởi quán tính cơ học và được bộ định thời **Zero-Drift Pacer** bù lại ngay ở chu kỳ kế tiếp (giữ trung bình toàn cục chuẩn $9,999.5\text{ }\mu\text{s}$).
   - **Khi triển khai thực tế lên tàu:** Khi nối trực tiếp chân UART/SPI vật lý của TI C2000 sang bo mạch **SOM chạy Linux PREEMPT_RT** (loại bỏ cáp chuyển đổi USB ảo FTDI và HĐH Windows), hiện tượng trễ đệm USB này sẽ biến mất hoàn toàn, đạt độ tất định $100.000\%$ trên toàn chuỗi.

---

## 6. DANH MỤC VÀ MÔ TẢ CHI TIẾT CÁC ĐỒ THỊ (FIGURES) TRONG BÁO CÁO

### Nhóm A: Bộ 6 Đồ thị Đối chứng Định lượng (Có Boresight vs Không Boresight)
*(Được xuất tự động bởi script `so_sanh_co_va_khong_boresight.m` từ 2 file `.mat`)*

1. **Hình 1 (`fig_rmse_vi_tri_3_truc.png`) - Sai số vị trí 3 trục NED và Tổng 3D theo thời gian:**
   - Gồm 4 subplot: Sai số trục North ($e_N$), trục East ($e_E$), trục Down ($e_D$) và Tổng sai số 3D ($\|e_p\|$).
   - Trước vạch tím $t_{\text{dive}} = 588\text{ s}$ (Mặt nước có GNSS): Cả hai đường đều nhỏ, nhưng đường Không Boresight (màu đỏ) bị rung giật răng cưa ($\text{RMSE} = 4.08\text{ m}$) do xung đột giữa vận tốc DVL bị lệch và vị trí GNSS RTK; trong khi đường Có Boresight (màu xanh lá) phẳng mượt ($\text{RMSE} = 0.26\text{ m}$).
   - Sau vạch tím $588\text{ s}$ (Lặn ngầm cắt GNSS): Đường màu đỏ (Không Boresight) phân kỳ tăng vọt tuyến tính lên $424.96\text{ m}$ ($\text{RMSE lặn} = 250.73\text{ m}$). Đường màu xanh lá (Có Boresight) nằm sát trục 0 trong suốt 35 phút lặn ngầm, kết thúc ở $13.23\text{ m}$ ($\text{RMSE lặn} = 5.72\text{ m}$).

2. **Hình 2 (`fig_rmse_goc_tu_the_euler.png`) - Sai số góc tư thế Euler (Roll, Pitch, Yaw):**
   - Gồm 3 subplot biểu diễn sai số góc Roll, Pitch, Yaw của hai kịch bản, kèm đường giới hạn tiêu chuẩn $\pm 2.0^\circ$ của cảm biến AHRS VN-210-S.
   - Minh chứng rõ: Sai số Roll ($\approx 0.064^\circ$) và Pitch ($\approx 0.060^\circ$) gần như trùng khít nhau. Sai số góc hướng Yaw của kịch bản Có Boresight đạt $\text{RMSE} = 0.167^\circ$, tốt hơn kịch bản Không Boresight ($\text{RMSE} = 0.373^\circ$). Cả hai đều nằm sâu trong ngưỡng an toàn $\pm 2.0^\circ$, khẳng định việc trôi quỹ đạo 425 m là do Boresight DVL chứ không phải do hỏng cảm biến góc hướng.

3. **Hình 3 (`fig_rmse_quy_dao_va_mat_bang_2d_3d.png`) - Đối chứng Quỹ đạo mặt bằng 2D và Không gian 3D:**
   - Subplot trái (Mặt bằng 2D East-North): Thể hiện rõ sau khi lặn ở mốc East $= 720\text{ m}$, quỹ đạo ước lượng Không Boresight (đường đứt nét đỏ) bị bẻ lệch chéo lên phía Bắc tới hơn $336\text{ m}$ so với quỹ đạo thực (đường đen), trong khi quỹ đạo Có Boresight (đường xanh lá) bám khít hoàn hảo quỹ đạo thực qua toàn bộ 12 Waypoints.
   - Subplot phải (Không gian 3D): Thể hiện quỹ đạo lặn xuống tầng độ sâu $50\text{ m}$ và $30\text{ m}$ rồi nổi lên ở đích đến $6,446.6\text{ m}$ East.

4. **Hình 4 (`fig_rmse_bieu_do_cot_tong_hop.png`) - Biểu đồ cột tổng hợp 3 nhóm chỉ số RMSE khi lặn:**
   - Chia làm 3 khung độc lập có thang đo chuẩn hóa riêng:
     - **Khung [A] RMSE Vị trí khi lặn ($\text{m}$):** So sánh cột Đỏ vs Xanh cho 3D ($250.7\text{ m} \to 5.7\text{ m}$, giảm $97.7\%$), North ($200.0\text{ m} \to 3.0\text{ m}$, giảm $98.5\%$), East ($61.3\text{ m} \to 4.8\text{ m}$, giảm $92.1\%$), Down ($138.3\text{ m} \to 0.01\text{ m}$, giảm $100\%$).
     - **Khung [B] RMSE Vận tốc khi lặn ($\text{cm/s}$):** So sánh $v_{3D}$ ($19.73\text{ cm/s} \to 2.25\text{ cm/s}$, giảm $88.6\%$), $v_N$ ($15.61\text{ cm/s} \to 1.91\text{ cm/s}$), $v_E$ ($5.27\text{ cm/s} \to 1.10\text{ cm/s}$), $v_D$ ($10.86\text{ cm/s} \to 0.43\text{ cm/s}$).
     - **Khung [C] RMSE Boresight ($^\circ$) & Scale Factor ($\%$):** Boresight 3D ($3.91^\circ \to 0.03^\circ$, giảm $99.2\%$), Boresight Yaw ($3.00^\circ \to 0.01^\circ$), Boresight Pitch ($2.00^\circ \to 0.01^\circ$), Scale Factor ($1.50\% \to 0.01\%$).

5. **Hình 5 (`fig_rmse_boresight_va_scale_factor.png`) - Đánh giá hội tụ Boresight 3 trục & Scale Factor so với KPI:**
   - Gồm 4 subplot vẽ sai số tuyệt đối của Boresight Roll, Pitch, Yaw (đối chiếu vạch ngưỡng KPI $0.6^\circ$) và Scale Factor (đối chiếu vạch ngưỡng KPI $1.0\%$).
   - Kịch bản Có Boresight hội tụ nhanh chóng từ mức sai số ban đầu xuống sát $0^\circ$ ngay trong 300 giây đầu tiên trên mặt nước và khóa giữ ổn định suốt toàn bộ quá trình lặn.

6. **Hình 6 (`fig_rmse_van_toc_3_truc.png`) - Sai số vận tốc 3 trục NED ($v_N, v_E, v_D$) và Tổng 3D ($\|e_v\|$):**
   - Gồm 4 subplot hiển thị trực tiếp sai số vận tốc trong dải vật lý $[-0.25, +0.25]\text{ m/s}$.
   - Chỉ rõ ở giai đoạn lặn ngầm, đường Không Boresight bị treo lệch một khoảng hằng số (bias vận tốc ngang $\approx 0.16\text{ m/s}$ và đứng $\approx 0.11\text{ m/s}$), còn đường Có Boresight dao động nhỏ quanh 0.

### Nhóm B: Bộ Đồ thị Riêng của Ca chạy Có Boresight (`ket_qua_hil_c2000_vong_kin.mat`)
*(Mở bằng lệnh `xem_ket_qua_co_boresight`)*
- `fig1_hil_quy_dao_3d.png`: Quỹ đạo 3D của tàu REMUS 100 bám 12 Waypoints với đường thực tế Fossen 6-DOF và đường ước lượng C2000 ES-EKF trùng khít nhau.
- `fig2_hil_boresight.png`: Đường hội tụ trực tiếp của 3 góc Boresight từ $[0^\circ, 0^\circ, 0^\circ]$ về đúng $[+1.47^\circ, -2.01^\circ, +3.01^\circ]$ (bám sát 3 đường đứt nét giá trị thật $[+1.5^\circ, -2.0^\circ, +3.0^\circ]$).
- `fig3_hil_scale_factor.png`: Đường hội tụ trực tiếp của Scale Factor từ $0\%$ lên $+1.493\%$ (bám sát đường đứt nét $+1.50\%$).
- `fig4_hil_sai_so_dinh_vi.png`: Diễn biến sai số vị trí 3 trục North, East, Down của ca chạy Có Boresight.
- `fig5_hil_c2000_timing_overrun.png`: Đồ thị thời gian tính toán $T_{\text{calc}}(k)$ từng chu kỳ so với vạch đỏ Deadline $10,000\text{ }\mu\text{s}$ và biểu đồ tần suất Histogram.
- `fig6_hil_hoi_tu_heading.png`: Quá trình bám góc hướng Yaw của tàu qua các góc cua Waypoints.
- `fig7_hil_thoi_gian_chiem_dung_chu_ky.png`: Biểu đồ phân bổ phần trăm thời gian xử lý từng khâu trong chu kỳ $10\text{ ms}$.

---

## 7. MẪU PROMPT ĐỂ BẠN COPY GỬI CHO AI KHÁC VIẾT BÁO CÁO

> **Hướng dẫn:** Bạn chỉ cần đính kèm file `CONTEXT_BAO_CAO_HIL_TOAN_DIEN.md` này và dán đoạn Prompt dưới đây vào AI viết báo cáo:
>
> *"Tôi đang viết báo cáo kỹ thuật / luận văn về đề tài: **Triển khai thuật toán lọc ES-EKF 19 trạng thái tự hiệu chuẩn trực tuyến sai số lắp đặt Boresight DVL và Scale Factor cho tàu ngầm AUV REMUS 100 trên vi điều khiển DSP TI C2000 TMS320F28379D**. Toàn bộ bối cảnh kiến trúc hệ thống (2 tầng SOM + DSP C2000), giao thức truyền thông nhị phân 104-byte @ 921,600 bps, thông số cảm biến, kịch bản 12 Waypoints và toàn bộ số liệu thực nghiệm chính xác trích xuất từ 2 file `.mat` (Có Boresight vs Không Boresight) cùng bảng đo kiểm thời gian thực thi 100 Hz đã được cung cấp đầy đủ trong file `CONTEXT_BAO_CAO_HIL_TOAN_DIEN.md` đính kèm.*
>
> *Dựa tuyệt đối vào các con số thực tế trong file đính kèm (không tự bịa số liệu), hãy viết giúp tôi một Chương Thực Nghiệm / Báo Cáo Kỹ Thuật hoàn chỉnh, văn phong học thuật chuẩn mực, mạch lạc, sâu sắc, bao gồm các mục:*
> *1. Giới thiệu kiến trúc phân tán trên tàu AUV (Tầng điều khiển trượt SMC trên bo mạch SOM và Tầng dẫn đường ES-EKF 19 trên DSP TI C2000) cùng cấu trúc hệ thống thử nghiệm Controller-HIL 100 Hz.*
> *2. Thiết lập kịch bản thực nghiệm (Thông số cảm biến VN-210-S, DVL A125, Baro, GNSS RTK và bảng hành trình 12 Waypoints).*
> *3. Đánh giá hiệu năng thời gian thực trên phần cứng TI C2000 (Phân tích bảng thời gian chiếm dụng chu kỳ $10,000\text{ }\mu\text{s}$, tải CPU2 trung bình $394.5\text{ }\mu\text{s}$, dự trữ an toàn $55\%$, và giải trình rõ vì sao trên C2000 đạt $0/266,787$ chu kỳ trễ trong khi trên PC Windows có $3/266,787$ chu kỳ trễ do đệm USB).*
> *4. Phân tích đối chứng kết quả định vị dẫn đường giữa hai kịch bản Có và Không ước lượng Boresight (Phân tích chi tiết bảng 25 chỉ số: Vị trí, Vận tốc 3 trục, sự hội tụ Boresight $[+1.5^\circ, -2.0^\circ, +3.0^\circ]$ & Scale Factor $+1.5\%$, góc Euler, và giải thích bản chất vật lý vì sao góc Yaw không lệch nhiều nhưng vị trí không Boresight lại trôi tới $424.96\text{ m}$ trong khi có Boresight chỉ lệch $13.23\text{ m}$ - giảm $96.89\%$, đạt chuẩn quốc tế $0.233\%\text{ DT} < 1.0\%\text{ DT}$).*
> *5. Mô tả và bình luận chi tiết cho 6 hình vẽ đồ thị đối chứng.*
> *6. Kết luận và hướng phát triển tích hợp trực tiếp C2000 với bo mạch SOM thật."*

