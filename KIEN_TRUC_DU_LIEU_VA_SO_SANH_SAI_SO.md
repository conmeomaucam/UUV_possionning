# BẢN ĐỒ KIẾN TRÚC HỆ THỐNG MÔ PHỎNG HIL: NGUỒN GỐC DỮ LIỆU & SO SÁNH SAI SỐ

Tài liệu này giải thích trực quan bằng sơ đồ mã ASCII:
1. **Dữ liệu định vị lấy từ đâu ra?**
2. **Cái gì là của người ta (MSS Toolbox - GS. Fossen)?**
3. **Cái gì là của bạn (Thuật toán ES-EKF 19 trạng thái trên chip TI C2000)?**
4. **Sai số được tính toán và so sánh ở đâu?**

---

## 1. SƠ ĐỒ MÃ ASCII TOÀN BỘ LUỒNG DỮ LIỆU (DATAFLOW)

```text
====================================================================================================
                        MÁY TÍNH (PC) - MÔ PHỎNG MATLAB & MSS TOOLBOX
====================================================================================================

  +----------------------------------------------------------------------------------------------+
  | [TẦNG 1] CỦA NGƯỜI TA: MSS TOOLBOX (GS. THOR I. FOSSEN)                                      |
  |          Đóng vai trò: "CON TÀU THẬT & ĐẠI DƯƠNG THẬT"                                       |
  |                                                                                              |
  |   * Tàu ngầm tự hành REMUS 100 (Phương trình vi phân 6 bậc tự do 6-DOF).                     |
  |   * Môi trường biển: Dòng hải lưu Vc = 0.5 m/s, lực đẩy chân vịt, lực cản vỏ tàu.           |
  |   * Tích phân số học Runge-Kutta 4 (RK4) ở tần số 100 Hz.                                    |
  |                                                                                              |
  |   ==> ĐẦU RA LÀ "CHÂN LÝ VẬT LÝ TUYỆT ĐỐI" (GROUND TRUTH):                                   |
  |       - p_true   = [x_true; y_true; z_true]   : Tọa độ vị trí thực (m)                       |
  |       - v_true   = [u_true; v_true; w_true]   : Vận tốc thực trong thân tàu (m/s)            |
  |       - ang_true = [phi; theta; psi]          : Góc Roll, Pitch, Yaw thực                    |
  |       - acc_true = [ax; ay; az]               : Gia tốc tịnh tiến thực                       |
  |       - omg_true = [p; q; r]                  : Tốc độ góc thực                              |
  +----------------------------------------------------------------------------------------------+
                                                |
                                                | (Truyền giá trị thật Ground Truth)
                                                v
  +----------------------------------------------------------------------------------------------+
  | [TẦNG 2] BỘ GIẢ LẬP CẢM BIẾN (SENSOR EMULATOR)                                               |
  |          Đóng vai trò: "BẺ CONG & LÀM BẨN" GIÁ TRỊ THẬT THÀNH TÍN HIỆU ĐO THỰC TẾ             |
  |                                                                                              |
  |   1. IMU (Gia tốc kế) = acc_true - Trọng lực g + Đòn bẩy w x (w x r) + BIAS + NHIỄU TRẮNG   |
  |   2. IMU (Con quay)   = omg_true + Vận tốc quay Trái Đất + BIAS TRÔI + NHIỄU TRẮNG           |
  |   3. DVL (Vận tốc đáy)= XOAY LỆCH GÓC BORESIGHT 3° x (1 + SCALE 1.5%) + NHIỄU ÂM HỌC        |
  |   4. GNSS RTK         = p_true + v_true + Nhiễu RTK 1.5cm  ==> [CẮT HẲN KHI LẶN z > 0.5m]   |
  |   5. ÁP SUẤT ĐỘ SÂU   = z_true + Nhiễu đo sâu Bar10XT 8cm                                    |
  |   6. TỪ KẾ (La bàn)   = ang_true -> Từ trường Trái Đất + TỪ DƯ VỎ SẮT TÀU (Hard-Iron 1.2°)   |
  +----------------------------------------------------------------------------------------------+
                                                |
                                                | Đóng gói KHUNG UART 104-BYTE (AA 55 ... CRC16)
                                                | (Chỉ chứa các số đo thô bị nhiễu và sai lệch)
                                                v
================================================|===================================================
                       ĐƯỜNG TRUYỀN PHẦN CỨNG THẬT: CÁP COM17 (921,600 bps)
================================================|===================================================
                                                v
  +----------------------------------------------------------------------------------------------+
  | [TẦNG 3] CỦA BẠN: BỘ LỌC ES-EKF 19 TRẠNG THÁI TRÊN CHIP TI C2000 (TMS320F28379D)             |
  |          Đóng vai trò: "BỘ NÃO ĐỊNH VỊ THÔNG MINH"                                           |
  |          (CHỈ NHÌN THẤY SỐ ĐO THÔ - HOÀN TOÀN KHÔNG ĐƯỢC BIẾT GIÁ TRỊ THẬT)                  |
  |                                                                                              |
  |   * Tầng dự đoán INS (Quán tính thuần):                                                      |
  |       - Lấy số đo IMU tích phân vị trí, vận tốc và xoay Quaternion trên nhóm Lie SO(3).      |
  |                                                                                              |
  |   * Tầng cập nhật Kalman (Cắt lọc nhiễu & Bù sai số):                                        |
  |       - Lấy số đo DVL, Độ sâu, Từ kế để tính phần dư đo lường (Residual).                    |
  |       - Kiểm tra cổng thống kê Chi-Square NIS (ngưỡng 11.34) để chống số đo rác.             |
  |                                                                                              |
  |   * ĐÓNG GÓP KHOA HỌC ĐỘC QUYỀN CỦA BẠN:                                                     |
  |       - Mở rộng thêm 4 biến trạng thái để TỰ ƯỚC LƯỢNG ONLINE:                               |
  |           [ s : Hệ số co giãn DVL (+1.5%) ]                                                  |
  |           [ alpha, beta, gamma : 3 góc lệch lắp đặt Boresight (1.5°, -2.0°, 3.0°) ]          |
  |       - Căn chỉnh ban đầu Alignment 2 pha (Coarse + Fine) bằng nghiệm TRIAD.                 |
  |       - Tự động bù sạch góc lệch Boresight trước khi tàu lặn sâu.                            |
  |                                                                                              |
  |   ==> ĐẦU RA CỦA BẠN LÀ "TỌA ĐỘ ƯỚC LƯỢNG":                                                  |
  |       - p_hat = [x_hat; y_hat; z_hat] : Vị trí mà bộ lọc tính ra (m)                         |
  |       - v_hat = [u_hat; v_hat; w_hat] : Vận tốc mà bộ lọc tính ra (m/s)                      |
  |       - q_hat = [q0; q1; q2; q3]      : Góc hướng Euler ước lượng                            |
  +----------------------------------------------------------------------------------------------+
                                                |
                                                | Gửi ngược KHUNG UART PHẢN HỒI 104-BYTE (55 AA)
                                                | (Chứa p_hat, v_hat, q_hat, thời gian tính CPU2)
                                                v
================================================|===================================================
                       ĐƯỜNG TRUYỀN PHẦN CỨNG THẬT: CÁP COM17 (921,600 bps)
================================================|===================================================
                                                v
====================================================================================================
                        MÁY TÍNH (PC) - THỰC THI SO SÁNH & ĐIỀU KHIỂN
====================================================================================================

  +----------------------------------------------------------------------------------------------+
  | [TẦNG 4] SO SÁNH SAI SỐ ĐỊNH VỊ (ERROR COMPARISON)                                           |
  |                                                                                              |
  |   Lấy "CHÂN LÝ THẬT" của GS. FOSSEN trừ đi "TỌA ĐỘ BỘ LỌC TÍNH" của BẠN:                     |
  |                                                                                              |
  |             SaiSo3D(t) = || p_true(t) [FOSSEN]  -  p_hat(t) [BẠN] ||                         |
  |                                                                                              |
  |   * TRƯỜNG HỢP 1: CÓ BORESIGHT (Đóng góp của bạn)                                            |
  |       - Bộ lọc ước lượng đúng góc 3.0° ==> Bù sạch sai số vận tốc DVL.                       |
  |       - Sai số định vị cuối hành trình lặn 5 km:  SaiSo3D < 10 mét (< 0.15% DT).             |
  |                                                                                              |
  |   * TRƯỜNG HỢP 2: KHÔNG CÓ BORESIGHT (Bộ lọc truyền thống)                                   |
  |       - Bộ lọc khóa cứng góc lệch = 0° ==> Bị trôi hình học L x sin(3.0°).                   |
  |       - Sai số định vị trôi dạt:                 SaiSo3D ~ 100 mét - 300 mét.                |
  +----------------------------------------------------------------------------------------------+
                                                |
                                                | Truyền p_hat [CỦA BẠN]
                                                v
  +----------------------------------------------------------------------------------------------+
  | [TẦNG 5] ĐIỀU KHIỂN DẪN ĐƯỜNG KHÉP VÒNG (ALOS3D - CỦA GS. FOSSEN)                           |
  |                                                                                              |
  |   * So sánh p_hat [CỦA BẠN] với các điểm Waypoint định sẵn [W1, W2, ..., W12].               |
  |   * Tính góc bẻ lái bánh lái (delta_r, delta_s) và vòng quay chân vịt n_p.                   |
  |   * Bơm lệnh điều khiển quay ngược trở lại [TẦNG 1] để lái con tàu REMUS 100!                |
  +----------------------------------------------------------------------------------------------+
```

---

## 2. BẢNG PHÂN ĐỊNH CHI TIẾT TỪNG PHẦN TỬ

| Khối chức năng | Thuộc về ai? | Chạy ở đâu? | Nhiệm vụ cụ thể |
| :--- | :--- | :--- | :--- |
| **Mô hình Remus 100 6-DOF** | **GS. Thor I. Fossen (MSS)** | MATLAB (PC) | Tạo ra con tàu ảo di chuyển trong nước, sinh ra giá trị thật Ground Truth. |
| **Dòng hải lưu & Thủy động** | **GS. Thor I. Fossen (MSS)** | MATLAB (PC) | Gây lực đẩy, lực cản và dòng nước trôi $0.5\text{ m/s}$. |
| **Dẫn đường ALOS3D** | **GS. Thor I. Fossen (MSS)** | MATLAB (PC) | Lấy tọa độ do bộ lọc ước lượng để bẻ lái tàu hướng vào Waypoint. |
| **Mô phỏng cảm biến (Nhiễu, Bias)** | **Kịch bản HIL** | MATLAB (PC) | Làm méo tín hiệu thật, áp góc lệch Boresight $3^\circ$, cắt GNSS khi ngập nước. |
| **Truyền nhận UART 104-byte** | **Hệ thống HIL** | Cáp COM17 | Cầu nối phần cứng truyền số đo thô sang DSP và nhận kết quả lọc về PC. |
| **Bộ lọc ES-EKF 19 trạng thái** | **CỦA BẠN (Cốt lõi đề tài)** | **Chip TI C2000 (DSP)** | **Khối óc định vị: Tự khử nhiễu, tự tính ra tọa độ và vận tốc của tàu.** |
| **Thuật toán ước lượng Boresight** | **CỦA BẠN (Độc quyền)** | **Chip TI C2000 (DSP)** | **Tự tìm ra góc lệch cơ khí $[1.5^\circ; -2.0^\circ; 3.0^\circ]$ và Scale $+1.5\%$.** |
| **Căn chỉnh ban đầu (Alignment)** | **CỦA BẠN** | **Chip TI C2000 (DSP)** | Tìm góc tư thế ban đầu từ trọng trường và từ trường trước khi chạy. |
| **Bộ kiểm định Chi-Square (NIS)** | **CỦA BẠN** | **Chip TI C2000 (DSP)** | Soi số đo DVL; nếu bất thường hoặc bị sốc thì xử lý chống nổ bộ lọc. |
| **Tính toán sai số định vị** | **Toán học kiểm chứng** | MATLAB (PC) | Lấy tọa độ thật của Fossen trừ đi tọa độ của bạn để vẽ đồ thị so sánh. |

---

## 3. CÂU TRẢ LỜI NGẮN GỌN NHẤT ĐỂ TRẢ LỜI THẦY CÔ / HỘI ĐỒNG

* **Câu hỏi 1: Dữ liệu định vị lấy từ đâu?**
  > *"Thưa thầy/cô, dữ liệu định vị được sinh ra theo thời gian thực từ mô hình thủy động học 6-DOF REMUS 100 trong bộ công cụ MSS của GS. Thor I. Fossen. Sau đó mô hình cảm biến bơm thêm nhiễu trắng, độ trôi bias, góc lệch cơ khí Boresight thật và đóng gói gửi sang bo mạch TI C2000 qua UART."*

* **Câu hỏi 2: Cái gì là của người ta (Fossen), cái gì là của em?**
  > *"Thưa thầy/cô:*  
  > *- **Của GS. Fossen** là con tàu Remus 100 vật lý và thuật toán lái ALOS3D.*  
  > *- **Của em** là toàn bộ bộ lọc định vị quán tính tích hợp ES-EKF 19 trạng thái nhúng trên vi điều khiển TI C2000, với đóng góp mới là thuật toán tự động ước lượng trực tuyến 3 góc lệch cơ khí Boresight và hệ số DVL Scale Factor."*

* **Câu hỏi 3: Sai số được so sánh như thế nào?**
  > *"Thưa thầy/cô, sai số định vị được tính bằng khoảng cách Euclid giữa **vị trí thực tuyệt đối do mô hình Fossen sinh ra** và **vị trí do thuật toán ES-EKF trên chip C2000 ước lượng**. Khi có ước lượng Boresight của em, sai số giảm từ hàng trăm mét xuống dưới 10 mét!"*

