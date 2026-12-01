/*
 * Trial License - for use to evaluate programs for possible purchase as
 * an end-user only.
 *
 * esekf19_init.c
 *
 * Code generation for function 'esekf19_init'
 *
 */

/* Include files */
#include "esekf19_init.h"
#include "diag.h"
#include "esekf19_align_data.h"
#include <math.h>
#include <string.h>

/* Function Definitions */
void esekf19_init(const double initial_rpy[3], double gravity,
                  const double noise_cfg[8], double x[20], double P[361],
                  double Q[361])
{
  double dv[19];
  double b_Q[9];
  double b_x_tmp;
  double c_x_tmp;
  double cp;
  double cr;
  double cy;
  double sp;
  double sr;
  double sy;
  double x_tmp;
  int Q_tmp;
  int i;
  signed char i1;
  /* ESEKF19_INIT Khởi tạo trạng thái danh định (20x1), ma trận hiệp phương sai
   * sai số P (19x19) */
  /*    và ma trận hiệp phương sai nhiễu quá trình Q (19x19) cho bộ lọc ES-EKF.
   */
  /*  */
  /*    Cú pháp: */
  /*        [x, P, Q] = esekf19_init(initial_rpy, gravity, noise_cfg) */
  /*  */
  /*    Đầu vào: */
  /*        initial_rpy - Vector góc Euler ban đầu [roll; pitch; yaw] (rad) */
  /*        gravity     - Gia tốc trọng trường chuẩn g (m/s^2) */
  /*        noise_cfg   - Vector cấu hình nhiễu IMU và tham số hệ thống (8x1):
   */
  /*                      (1) acc_vrw: Nhiễu ngẫu nhiên vận tốc gia tốc kế (VRW
   * - m/s/sqrt(s)) */
  /*                      (2) gyro_arw: Nhiễu ngẫu nhiên góc con quay FOG (ARW -
   * rad/sqrt(s)) */
  /*                      (3) acc_bias_sigma: Độ ổn định bias in-run của gia tốc
   * kế (m/s^2) */
  /*                      (4) acc_bias_tau: Thời gian tương quan Gauss-Markov
   * của gia tốc kế (s) */
  /*                      (5) gyro_bias_rw: Tốc độ trôi ngẫu nhiên bias con quay
   * (rad/s/sqrt(s)) */
  /*                      (6) scale_rw: Tốc độ trôi hệ số tỉ lệ DVL s
   * (1/sqrt(s)) */
  /*                      (7) boresight_rw: Tốc độ rung động cơ học góc
   * Boresight DVL (rad/sqrt(s)) */
  /*                      (8) dt: Chu kỳ trích mẫu của IMU (s), ví dụ 1/400 =
   * 0.0025 s */
  /*  */
  /*    Đầu ra: */
  /*        x - Vector trạng thái danh định 20 chiều (Nominal State): */
  /*            x(1:3)   : Vị trí trong hệ tọa độ NED [p_N, p_E, p_D] (m) */
  /*            x(4:6)   : Vận tốc trong hệ tọa độ NED [v_N, v_E, v_D] (m/s) */
  /*            x(7:10)  : Quaternion biểu diễn tư thế UUV [q_w, q_x, q_y, q_z]
   */
  /*            x(11:13) : Bias gia tốc kế khung thân [b_ax, b_ay, b_az] (m/s^2)
   */
  /*            x(14:16) : Bias con quay khung thân [b_gx, b_gy, b_gz] (rad/s)
   */
  /*            x(17)    : Hệ số tỉ lệ co giãn DVL scale factor s (không thứ
   * nguyên) */
  /*            x(18:20) : 3 góc lệch lắp đặt cơ khí Boresight [alpha, beta,
   * gamma] (rad) */
  /*  */
  /*        P - Ma trận hiệp phương sai sai số 19x19 (Error-state Covariance):
   */
  /*            Ứng với vector sai số delta_x = [delta_p(3), delta_v(3),
   * delta_theta(3), */
  /*            delta_ba(3), delta_bg(3), delta_s(1), delta_boresight(3)]. */
  /*            Lưu ý: Dùng vector sai số góc quay tối thiểu delta_theta (3
   * chiều) thay vì */
  /*            4 chiều của quaternion để tránh suy biến số học và giữ ma trận P
   * luôn xác định dương. */
  /*  */
  /*        Q - Ma trận hiệp phương sai nhiễu quá trình 19x19 (Process Noise
   * Covariance). */
  /*  =========================================================================
   */
  /*  1. CHUYỂN ĐỔI GÓC EULER BAN ĐẦU SANG QUADTERNION (THEO THỨ TỰ Z-Y-X) */
  /*  =========================================================================
   */
  /*  Tính nửa góc lượng giác cho phép quay Euler Z-Y-X */
  sy = initial_rpy[0] / 2.0;
  cr = cos(sy);
  sr = sin(sy);
  sy = initial_rpy[1] / 2.0;
  cp = cos(sy);
  sp = sin(sy);
  sy = initial_rpy[2] / 2.0;
  cy = cos(sy);
  sy = sin(sy);
  /*  =========================================================================
   */
  /*  2. THIẾT LẬP VECTOR TRẠNG THÁI DANH ĐỊNH BAN ĐẦU x (20x1) */
  /*  =========================================================================
   */
  memset(&x[0], 0, 20U * sizeof(double));
  /*  Vị trí ban đầu x(1:3) = [0; 0; 0] m (xuất phát tại gốc tọa độ NED) */
  /*  Vận tốc ban đầu x(4:6) = [0; 0; 0] m/s (xuất phát từ trạng thái đứng yên)
   */
  /*  Quaternion ban đầu x(7:10) = [q_w; q_x; q_y; q_z] */
  x_tmp = cy * cp;
  b_x_tmp = sy * sp;
  x[6] = x_tmp * cr + b_x_tmp * sr;
  x[7] = x_tmp * sr - b_x_tmp * cr;
  c_x_tmp = sy * cp;
  sy = cy * sp;
  x[8] = sy * cr + c_x_tmp * sr;
  x[9] = c_x_tmp * cr - sy * sr;
  /*  x(11:13): Bias gia tốc kế ban đầu = [0; 0; 0] m/s^2 (chưa biết, bộ lọc tự
   * ước lượng) */
  /*  x(14:16): Bias con quay ban đầu = [0; 0; 0] rad/s (chưa biết, bộ lọc tự
   * ước lượng) */
  /*  x(17)   : Hệ số tỉ lệ DVL scale s ban đầu = 0 (chưa có thông tin sai lệch
   * âm học) */
  /*  x(18:20): 3 góc Boresight ban đầu = [0; 0; 0] rad (chưa hiệu chuẩn cơ khí)
   */
  /*  =========================================================================
   */
  /*  3. KHỞI TẠO MA TRẬN HIỆP PHƯƠNG SAI SAI SỐ P (19x19) */
  /*  =========================================================================
   */
  /*  Giá trị khởi tạo thể hiện độ bất định ban đầu (độ lệch chuẩn 1-sigma) của
   * từng biến: */
  /*  - Vị trí   : 0.02 m (tương ứng độ chính xác GNSS RTK tại mặt nước trước
   * khi lặn) */
  /*  - Vận tốc  : 0.05 m/s */
  /*  - Tư thế   : 0.5° = 0.5 * pi / 180 rad (độ lệch góc nghiêng ban đầu) */
  /*  - Bias acc : 0.5 mg = 0.5e-3 * g (m/s^2) */
  /*  - Bias gyro: 0.5 °/giờ = 0.5 * pi / 180 / 3600 rad/s (chuẩn con quay FOG)
   */
  /*  - DVL scale: 0.02 (tương ứng độ bất định tỉ lệ co giãn 2%) */
  /*  - Boresight: 1.5° = 1.5 * pi / 180 rad (dung sai sai lệch cơ khí khi lắp
   * ráp DVL) */
  sy = 0.0005 * gravity;
  sy *= sy;
  dv[15] = 0.0004;
  dv[0] = 0.0004;
  dv[3] = 0.0025000000000000005;
  dv[6] = 7.615435494667714E-5;
  dv[9] = sy;
  dv[12] = 5.876107634774471E-12;
  dv[16] = 0.0006853891945200943;
  dv[1] = 0.0004;
  dv[4] = 0.0025000000000000005;
  dv[7] = 7.615435494667714E-5;
  dv[10] = sy;
  dv[13] = 5.876107634774471E-12;
  dv[17] = 0.0006853891945200943;
  dv[2] = 0.0004;
  dv[5] = 0.0025000000000000005;
  dv[8] = 7.615435494667714E-5;
  dv[11] = sy;
  dv[14] = 5.876107634774471E-12;
  dv[18] = 0.0006853891945200943;
  diag(dv, P);
  /*  =========================================================================
   */
  /*  4. THIẾT LẬP MA TRẬN HIỆP PHƯƠNG SAI NHIỄU QUÁ TRÌNH Q (19x19) */
  /*  =========================================================================
   */
  /*  Q mô tả mức độ bất định được tích lũy vào hệ thống sau mỗi chu kỳ trích
   * mẫu dt. */
  /*  Rời rạc hóa giải tích Van Loan từ mô hình nhiễu trắng liên tục của cảm
   * biến: */
  memset(&Q[0], 0, 361U * sizeof(double));
  /*  Nhiễu ngẫu nhiên vận tốc gia tốc kế (VRW - m/s/sqrt(s)) */
  /*  Nhiễu ngẫu nhiên góc con quay (ARW - rad/sqrt(s)) */
  /*  Khối Vị trí - Vận tốc: Tích phân kép nhiễu trắng gia tốc (Van Loan rời rạc
   * hóa chuẩn) */
  /*  Q_pp = (1/3) * sigma_a^2 * dt^3 */
  /*  Q_pv = (1/2) * sigma_a^2 * dt^2 */
  /*  Q_vv = sigma_a^2 * dt */
  sy = noise_cfg[0] * noise_cfg[0];
  c_x_tmp = 0.3333333333333333 * sy * pow(noise_cfg[7], 3.0);
  x_tmp = 0.5 * sy * (noise_cfg[7] * noise_cfg[7]);
  for (i = 0; i < 3; i++) {
    i1 = iv[3 * i];
    Q[19 * i] = c_x_tmp * (double)i1;
    Q_tmp = 19 * (i + 3);
    Q[Q_tmp] = x_tmp * (double)i1;
    i1 = iv[3 * i + 1];
    Q[19 * i + 1] = c_x_tmp * (double)i1;
    Q[Q_tmp + 1] = x_tmp * (double)i1;
    i1 = iv[3 * i + 2];
    Q[19 * i + 2] = c_x_tmp * (double)i1;
    Q[Q_tmp + 2] = x_tmp * (double)i1;
  }
  for (i = 0; i < 3; i++) {
    b_Q[3 * i] = Q[i + 57];
    b_Q[3 * i + 1] = Q[i + 76];
    b_Q[3 * i + 2] = Q[i + 95];
  }
  sy *= noise_cfg[7];
  /*  Sai số góc tư thế: Gây ra bởi nhiễu ngẫu nhiên góc (ARW) của con quay */
  c_x_tmp = noise_cfg[1] * noise_cfg[1] * noise_cfg[7];
  /*  Biến thiên bias gia tốc kế: Mô hình Gauss-Markov bậc 1 với thời gian tương
   * quan tau */
  /*  Phương sai trạng thái rời rạc: 2 * sigma_ba^2 / tau_ba * dt */
  x_tmp = noise_cfg[2] * noise_cfg[2] * (2.0 * noise_cfg[7] / noise_cfg[3]);
  /*  Biến thiên bias con quay: Mô hình Random Walk (bước đi ngẫu nhiên theo
   * thời gian) */
  b_x_tmp = noise_cfg[4] * noise_cfg[4] * noise_cfg[7];
  /*  Biến thiên hệ số tỉ lệ DVL: Mô hình Random Walk do biến đổi nhiệt độ/độ
   * mặn nước */
  Q[300] = noise_cfg[5] * noise_cfg[5] * noise_cfg[7];
  /*  Biến thiên góc Boresight: Mô hình Random Walk do rung động cơ học */
  cp = noise_cfg[6] * noise_cfg[6] * noise_cfg[7];
  for (i = 0; i < 3; i++) {
    int b_Q_tmp;
    int c_Q_tmp;
    int d_Q_tmp;
    int e_Q_tmp;
    int f_Q_tmp;
    Q[19 * i + 3] = b_Q[3 * i];
    i1 = iv[3 * i];
    b_Q_tmp = 19 * (i + 3);
    Q[b_Q_tmp + 3] = sy * (double)i1;
    c_Q_tmp = 19 * (i + 6);
    Q[c_Q_tmp + 6] = c_x_tmp * (double)i1;
    d_Q_tmp = 19 * (i + 9);
    Q[d_Q_tmp + 9] = x_tmp * (double)i1;
    e_Q_tmp = 19 * (i + 12);
    Q[e_Q_tmp + 12] = b_x_tmp * (double)i1;
    f_Q_tmp = 19 * (i + 16);
    Q[f_Q_tmp + 16] = cp * (double)i1;
    Q_tmp = 3 * i + 1;
    Q[19 * i + 4] = b_Q[Q_tmp];
    i1 = iv[Q_tmp];
    Q[b_Q_tmp + 4] = sy * (double)i1;
    Q[c_Q_tmp + 7] = c_x_tmp * (double)i1;
    Q[d_Q_tmp + 10] = x_tmp * (double)i1;
    Q[e_Q_tmp + 13] = b_x_tmp * (double)i1;
    Q[f_Q_tmp + 17] = cp * (double)i1;
    Q_tmp = 3 * i + 2;
    Q[19 * i + 5] = b_Q[Q_tmp];
    i1 = iv[Q_tmp];
    Q[b_Q_tmp + 5] = sy * (double)i1;
    Q[c_Q_tmp + 8] = c_x_tmp * (double)i1;
    Q[d_Q_tmp + 11] = x_tmp * (double)i1;
    Q[e_Q_tmp + 14] = b_x_tmp * (double)i1;
    Q[f_Q_tmp + 18] = cp * (double)i1;
  }
}

/* End of code generation (esekf19_init.c) */
