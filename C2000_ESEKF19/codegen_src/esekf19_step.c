/*
 * File: esekf19_step.c
 *
 * MATLAB Coder version            : 25.2
 * C/C++ source code generated on  : 01-Dec-2026 15:47:55
 */

/* Include Files */
#include "esekf19_step.h"
#include "diag.h"
#include "esekf19_dvl_model.h"
#include "esekf19_inject_error.h"
#include "eye.h"
#include "mldivide.h"
#include "mrdivide_helper.h"
#include "norm.h"
#include <math.h>
#include <string.h>

/* Function Declarations */
static double magnetic_residual(const double quaternion[4],
                                const double mag_meas[3], double declination);

static double update_depth(double covariance[361], const double H[19],
                           double residual, double variance,
                           boolean_T lock_calib, double delta_state[19],
                           double *nis);

/* Function Definitions */
/*
 * Arguments    : const double quaternion[4]
 *                const double mag_meas[3]
 *                double declination
 * Return Type  : double
 */
static double magnetic_residual(const double quaternion[4],
                                const double mag_meas[3], double declination)
{
  double b_cp[9];
  double c_cp[9];
  double dv[9];
  double m_level[3];
  double cp;
  double cr;
  double quaternion_idx_0;
  double quaternion_idx_1;
  double quaternion_idx_2;
  double quaternion_idx_3;
  double residual;
  double roll_tmp;
  double sr;
  double x;
  int i;
  int i1;
  /* QUAT_TO_CBN Chuyển đổi quaternion [w; x; y; z] sang ma trận xoay Cbn (Body
   * sang NED). */
  residual = b_norm(quaternion);
  quaternion_idx_0 = quaternion[0] / residual;
  quaternion_idx_1 = quaternion[1] / residual;
  quaternion_idx_2 = quaternion[2] / residual;
  quaternion_idx_3 = quaternion[3] / residual;
  roll_tmp = quaternion_idx_2 * quaternion_idx_2;
  residual =
      atan2(2.0 * (quaternion_idx_2 * quaternion_idx_3 +
                   quaternion_idx_0 * quaternion_idx_1),
            1.0 - 2.0 * (quaternion_idx_1 * quaternion_idx_1 + roll_tmp));
  x = asin(fmax(fmin(2.0 * (quaternion_idx_1 * quaternion_idx_3 -
                            quaternion_idx_0 * quaternion_idx_2),
                     1.0),
                -1.0));
  cr = cos(residual);
  sr = sin(residual);
  cp = cos(-x);
  residual = sin(-x);
  b_cp[0] = cp;
  b_cp[3] = 0.0;
  b_cp[6] = residual;
  b_cp[2] = -residual;
  b_cp[5] = 0.0;
  b_cp[8] = cp;
  b_cp[1] = 0.0;
  dv[0] = 1.0;
  b_cp[4] = 1.0;
  dv[3] = 0.0;
  b_cp[7] = 0.0;
  dv[6] = 0.0;
  dv[1] = 0.0;
  dv[4] = cr;
  dv[7] = -sr;
  dv[2] = 0.0;
  dv[5] = sr;
  dv[8] = cr;
  memset(&c_cp[0], 0, 9U * sizeof(double));
  memset(&m_level[0], 0, 3U * sizeof(double));
  for (i = 0; i < 3; i++) {
    int b_cp_tmp;
    int cp_tmp;
    x = c_cp[3 * i];
    cp_tmp = 3 * i + 1;
    b_cp_tmp = 3 * i + 2;
    for (i1 = 0; i1 < 3; i1++) {
      residual = dv[i1 + 3 * i];
      x += b_cp[3 * i1] * residual;
      c_cp[cp_tmp] += b_cp[3 * i1 + 1] * residual;
      c_cp[b_cp_tmp] += b_cp[3 * i1 + 2] * residual;
    }
    c_cp[3 * i] = x;
    residual = mag_meas[i];
    m_level[0] += x * residual;
    m_level[1] += c_cp[3 * i + 1] * residual;
  }
  residual =
      (atan2(-m_level[1], m_level[0]) + declination) -
      atan2(2.0 * (quaternion_idx_1 * quaternion_idx_2 +
                   quaternion_idx_0 * quaternion_idx_3),
            1.0 - 2.0 * (roll_tmp + quaternion_idx_3 * quaternion_idx_3));
  return atan2(sin(residual), cos(residual));
}

/*
 * UPDATE_DEPTH Cập nhật Kalman cho cảm biến vô hướng 1 bậc tự do (Độ sâu / Từ
 * kế).
 *
 * Arguments    : double covariance[361]
 *                const double H[19]
 *                double residual
 *                double variance
 *                boolean_T lock_calib
 *                double delta_state[19]
 *                double *nis
 * Return Type  : double
 */
static double update_depth(double covariance[361], const double H[19],
                           double residual, double variance,
                           boolean_T lock_calib, double delta_state[19],
                           double *nis)
{
  double b_AP[361];
  double AP[19];
  double HP[19];
  double S_val;
  double accepted;
  double d;
  int b_i;
  int i;
  memset(&HP[0], 0, 19U * sizeof(double));
  S_val = 0.0;
  for (i = 0; i < 19; i++) {
    delta_state[i] = 0.0;
    d = HP[i];
    for (b_i = 0; b_i < 19; b_i++) {
      d += H[b_i] * covariance[b_i + 19 * i];
    }
    HP[i] = d;
    S_val += d * H[i];
  }
  S_val += variance;
  if (S_val <= 0.0) {
    accepted = 0.0;
    *nis = 0.0;
  } else {
    boolean_T b;
    *nis = residual * residual / S_val;
    /*  Ngưỡng phân phối Chi-square 1 bậc tự do ở mức độ tin cậy 99% là 6.63 */
    b = (*nis <= 6.63);
    accepted = b;
    if (b) {
      double K_col[19];
      int AP_tmp;
      for (i = 0; i < 19; i++) {
        d = 0.0;
        for (b_i = 0; b_i < 19; b_i++) {
          d += covariance[i + 19 * b_i] * H[b_i];
        }
        K_col[i] = d / S_val;
      }
      if (lock_calib) {
        K_col[15] = 0.0;
        K_col[16] = 0.0;
        K_col[17] = 0.0;
        K_col[18] = 0.0;
      }
      /*  Cập nhật ma trận hiệp phương sai dạng Joseph hạng-1 tối ưu cho DSP
       * C2000 (nhanh gấp 19 lần) */
      memset(&AP[0], 0, 19U * sizeof(double));
      for (i = 0; i < 19; i++) {
        delta_state[i] = K_col[i] * residual;
        for (b_i = 0; b_i < 19; b_i++) {
          AP_tmp = b_i + 19 * i;
          S_val = covariance[AP_tmp] - K_col[b_i] * HP[i];
          b_AP[AP_tmp] = S_val;
          AP[b_i] += S_val * H[i];
        }
      }
      for (i = 0; i < 19; i++) {
        for (b_i = 0; b_i < 19; b_i++) {
          AP_tmp = b_i + 19 * i;
          covariance[AP_tmp] = b_AP[AP_tmp] - AP[b_i] * K_col[i];
          b_AP[AP_tmp] = K_col[b_i] * variance * K_col[i];
        }
      }
      for (i = 0; i < 361; i++) {
        covariance[i] += b_AP[i];
      }
      for (i = 0; i < 19; i++) {
        for (b_i = 0; b_i < 19; b_i++) {
          AP_tmp = b_i + 19 * i;
          b_AP[AP_tmp] = 0.5 * (covariance[AP_tmp] + covariance[i + 19 * b_i]);
        }
      }
      memcpy(&covariance[0], &b_AP[0], 361U * sizeof(double));
    }
  }
  return accepted;
}

/*
 * ESEKF19_STEP Thực hiện một bước dự đoán quán tính INS (400 Hz) và cập nhật đo
 * đạc Kalman (5 Hz) cho bộ lọc sai số ES-EKF 19 trạng thái (Error-State
 * Extended Kalman Filter).
 *
 *    Cú pháp:
 *        [state, covariance, update_status, nis] = esekf19_step( ...
 *            state, covariance, process_noise, gyro_meas, accel_meas, ...
 *            gnss_meas, depth_meas, dvl_meas, measurement_flags, cfg)
 *
 *    Đầu vào:
 *        state             - Vector trạng thái danh định 20 chiều (Nominal
 * State): [p(1:3); v(4:6); q(7:10); b_a(11:13); b_g(14:16); s(17);
 * phi_bs(18:20)] covariance        - Ma trận hiệp phương sai sai số P kích
 * thước 19x19 process_noise     - Ma trận hiệp phương sai nhiễu quá trình Q
 * kích thước 19x19 gyro_meas         - Giá trị đo thô con quay FOG [omega_x;
 * omega_y; omega_z] (rad/s) accel_meas        - Giá trị đo thô gia tốc kế [f_x;
 * f_y; f_z] (m/s^2) gnss_meas         - Vector đo GNSS (7x1): [pos_NED(3);
 * vel_NED(3); yaw(1)] depth_meas        - Giá trị đo độ sâu từ cảm biến áp suất
 * thủy tĩnh (m) dvl_meas          - Vector đo vận tốc đáy từ DVL A125 [v_x;
 * v_y; v_z] (m/s) measurement_flags - Cờ hợp lệ của các cảm biến (3x1 hoặc
 * 4x1): [co_GNSS; co_Depth; co_DVL; co_MAG (tùy chọn)] mag_meas          - [Tùy
 * chọn] Từ trường 3 trục đo trong hệ thân [m_x; m_y; m_z] (đơn vị bất kỳ, chỉ
 * dùng tỉ lệ giữa các trục để tính hướng). Chỉ dùng khi measurement_flags(4) ~=
 * 0. cfg               - Vector tham số hệ thống (19x1 đến 23x1): (1) dt, (2)
 * gravity, (3:5) w_ie_ned, (6) RN, (7) RM, (8) tan_latitude, (9) height,
 * (10:12) lever_arm, (13) dvl_noise_floor, (14) dvl_noise_slope, (15)
 * gps_pos_sigma, (16) gps_vel_sigma, (17) gps_yaw_sigma, (18) depth_sigma, (19)
 * accel_bias_tau, (20) [Tùy chọn E1] sigma_arw con quay (rad/sqrt(s)) (21) [Tùy
 * chọn] cờ khóa hiệu chuẩn Boresight/Scale (1 = khóa) (22) [Tùy chọn MAG] độ từ
 * thiên tại vùng hoạt động (rad) (23) [Tùy chọn MAG] độ lệch chuẩn hướng từ kế
 * (rad)
 *
 *    Đầu ra:
 *        state         - Vector trạng thái danh định đã được cập nhật (20x1)
 *        covariance    - Ma trận hiệp phương sai P đã cập nhật (19x19)
 *        update_status - Trạng thái chấp nhận phép đo [GNSS; Depth; DVL; MAG]
 * (1: chấp nhận, 0: từ chối) nis           - Giá trị thống kê kiểm định NIS
 * (Normalized Innovation Squared)
 *
 * Arguments    : double state[20]
 *                double covariance[361]
 *                const double process_noise[361]
 *                const double gyro_meas[3]
 *                const double accel_meas[3]
 *                const double gnss_meas[7]
 *                double depth_meas
 *                const double dvl_meas[3]
 *                const double measurement_flags[4]
 *                const double cfg[23]
 *                const double mag_meas[3]
 *                double update_status[4]
 *                double nis[4]
 * Return Type  : void
 */
void esekf19_step(double state[20], double covariance[361],
                  const double process_noise[361], const double gyro_meas[3],
                  const double accel_meas[3], const double gnss_meas[7],
                  double depth_meas, const double dvl_meas[3],
                  const double measurement_flags[4], const double cfg[23],
                  const double mag_meas[3], double update_status[4],
                  double nis[4])
{
  static const double dv1[19] = {0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0,
                                 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
                                 0.0, 0.0, 0.0, 0.0, 0.0};
  double FP[361];
  double H_gnss7[133];
  double b_K[133];
  double b_y_tmp[133];
  double c_HP[133];
  double H_gnss6[114];
  double K[114];
  double b_HP[114];
  double y_tmp[114];
  double HP[57];
  double b_FP[57];
  double b_covariance[57];
  double delta_gnss[19];
  double Cbn[9];
  double F47[9];
  double F77[9];
  double F77_tmp[9];
  double dv[9];
  double residual[6];
  double delta_quaternion[4];
  double q_plus[4];
  double quaternion[4];
  double accel_bias[3];
  double accel_corrected[3];
  double b_cfg[3];
  double boresight[3];
  double gyro_bias[3];
  double position[3];
  double velocity[3];
  double w_en_ned[3];
  double w_nb_body[3];
  double Cbn_tmp;
  double angle_norm;
  double b_Cbn_tmp;
  double cr;
  double phi_acc;
  double roll_est;
  double scale;
  double w_en_ned_tmp;
  int F47_tmp;
  int accepted;
  int b_i;
  int c_i;
  int i;
  boolean_T b;
  boolean_T lock_calib;
  /*  =========================================================================
   */
  /*  1. GIẢI MÃ THAM SỐ HỆ THỐNG VÀ VECTOR TRẠNG THÁI DANH ĐỊNH */
  /*  =========================================================================
   */
  /*  Chu kỳ trích mẫu của IMU (s) */
  /*  Gia tốc trọng trường chuẩn g (m/s^2) */
  /*  Vận tốc góc tự quay của Trái Đất trong khung NED (rad/s) */
  /*  Bán kính vòng cung kinh tuyến RN (m) */
  /*  Bán kính vòng cung vĩ tuyến RM (m) */
  /*  tan của vĩ độ địa lý */
  /*  Độ cao so với mặt elipsoid tham chiếu (m) */
  /*  Cánh tay đòn lệch tâm từ IMU đến DVL trong khung thân (m) */
  /*  Thời gian tương quan của bias gia tốc kế Gauss-Markov (s) */
  /*  Vị trí NED [p_N; p_E; p_D] (m) */
  /*  Vận tốc NED [v_N; v_E; v_D] (m/s) */
  /*  Quaternion biểu diễn tư thế UUV [q_w; q_x; q_y; q_z] */
  /*  Bias gia tốc kế trong khung thân (m/s^2) */
  /*  Bias con quay trong khung thân (rad/s) */
  scale = state[16];
  /*  Hệ số tỉ lệ co giãn DVL scale factor s */
  gyro_bias[0] = state[13];
  boresight[0] = state[17];
  gyro_bias[1] = state[14];
  boresight[1] = state[18];
  gyro_bias[2] = state[15];
  boresight[2] = state[19];
  /*  3 góc lệch Boresight DVL [alpha; beta; gamma] (rad) */
  /*  =========================================================================
   */
  /*  2. TẦNG DỰ ĐOÁN ĐỘNG HỌC QUÁN TÍNH INS (400 Hz) */
  /*  =========================================================================
   */
  /*  Chuyển quaternion sang ma trận xoay Cbn (Body sang NED) */
  /* QUAT_TO_CBN Chuyển đổi quaternion [w; x; y; z] sang ma trận xoay Cbn (Body
   * sang NED). */
  angle_norm = b_norm(&state[6]);
  quaternion[0] = state[6] / angle_norm;
  quaternion[1] = state[7] / angle_norm;
  quaternion[2] = state[8] / angle_norm;
  quaternion[3] = state[9] / angle_norm;
  Cbn_tmp = quaternion[3] * quaternion[3];
  phi_acc = quaternion[2] * quaternion[2];
  Cbn[0] = 1.0 - 2.0 * (phi_acc + Cbn_tmp);
  angle_norm = quaternion[1] * quaternion[2];
  roll_est = quaternion[0] * quaternion[3];
  Cbn[3] = 2.0 * (angle_norm - roll_est);
  cr = quaternion[1] * quaternion[3];
  b_Cbn_tmp = quaternion[0] * quaternion[2];
  Cbn[6] = 2.0 * (cr + b_Cbn_tmp);
  Cbn[1] = 2.0 * (angle_norm + roll_est);
  roll_est = quaternion[1] * quaternion[1];
  Cbn[4] = 1.0 - 2.0 * (roll_est + Cbn_tmp);
  angle_norm = quaternion[2] * quaternion[3];
  Cbn_tmp = quaternion[0] * quaternion[1];
  Cbn[7] = 2.0 * (angle_norm - Cbn_tmp);
  Cbn[2] = 2.0 * (cr - b_Cbn_tmp);
  Cbn[5] = 2.0 * (angle_norm + Cbn_tmp);
  Cbn[8] = 1.0 - 2.0 * (roll_est + phi_acc);
  /*  Ma trận xoay nghịch đảo (NED sang Body) */
  /*  Trừ bias ước lượng khỏi số đo thô của IMU (Vòng hồi tiếp bù bias) */
  /*  Tính vận tốc góc chuyển dời khung tham chiếu (Transport rate w_en) do UUV
   * dịch chuyển */
  angle_norm = cfg[5] + cfg[8];
  w_en_ned[0] = state[4] / angle_norm;
  w_en_ned[1] = -state[3] / (cfg[6] + cfg[8]);
  w_en_ned[2] = -state[4] * cfg[7] / angle_norm;
  /*  Vận tốc góc thực sự của UUV so với hệ quy chiếu dẫn đường biểu diễn trong
   * khung thân */
  accel_corrected[0] = accel_meas[0] - state[10];
  accel_corrected[1] = accel_meas[1] - state[11];
  accel_corrected[2] = accel_meas[2] - state[12];
  angle_norm = w_en_ned[0] + cfg[2];
  Cbn_tmp = w_en_ned[1] + cfg[3];
  roll_est = w_en_ned[2] + cfg[4];
  for (i = 0; i < 3; i++) {
    w_nb_body[i] = (gyro_meas[i] - state[i + 13]) -
                   ((Cbn[3 * i] * angle_norm + Cbn[3 * i + 1] * Cbn_tmp) +
                    Cbn[3 * i + 2] * roll_est);
  }
  /*  Tính gia tốc trong hệ NED: Chuyển lực riêng + Bù trọng lực + Bù lực quán
   * tính Coriolis */
  memset(&b_cfg[0], 0, 3U * sizeof(double));
  /*  Tích phân vận tốc và vị trí theo thời gian (Tích phân số học Euler) */
  angle_norm = b_cfg[0];
  Cbn_tmp = b_cfg[1];
  roll_est = b_cfg[2];
  for (i = 0; i < 3; i++) {
    phi_acc = accel_corrected[i];
    angle_norm += Cbn[3 * i] * phi_acc;
    Cbn_tmp += Cbn[3 * i + 1] * phi_acc;
    roll_est += Cbn[3 * i + 2] * phi_acc;
    w_en_ned[i] += 2.0 * cfg[i + 2];
  }
  velocity[0] =
      state[3] +
      (angle_norm - (w_en_ned[1] * state[5] - w_en_ned[2] * state[4])) * cfg[0];
  velocity[1] =
      state[4] +
      (Cbn_tmp - (w_en_ned[2] * state[3] - w_en_ned[0] * state[5])) * cfg[0];
  velocity[2] = state[5] + ((cfg[1] + roll_est) -
                            (w_en_ned[0] * state[4] - w_en_ned[1] * state[3])) *
                               cfg[0];
  /*  Tích phân hướng (Cập nhật Quaternion) qua vector góc quay vi phân
   * delta_angle */
  position[0] = state[0] + velocity[0] * cfg[0];
  cr = w_nb_body[0] * cfg[0];
  w_en_ned[0] = cr;
  position[1] = state[1] + cfg[0] * velocity[1];
  b_Cbn_tmp = cfg[0] * w_nb_body[1];
  w_en_ned[1] = b_Cbn_tmp;
  position[2] = state[2] + cfg[0] * velocity[2];
  w_en_ned_tmp = cfg[0] * w_nb_body[2];
  w_en_ned[2] = w_en_ned_tmp;
  angle_norm = c_norm(w_en_ned);
  roll_est = angle_norm / 2.0;
  Cbn_tmp = sin(roll_est);
  phi_acc = fmax(angle_norm, 1.0E-12);
  delta_quaternion[0] = cos(roll_est);
  delta_quaternion[1] = Cbn_tmp * cr / phi_acc;
  delta_quaternion[2] = Cbn_tmp * b_Cbn_tmp / phi_acc;
  delta_quaternion[3] = Cbn_tmp * w_en_ned_tmp / phi_acc;
  /* QUAT_MULTIPLY Nhân hai quaternion [w; x; y; z]. */
  quaternion[0] =
      ((delta_quaternion[0] * state[6] - delta_quaternion[1] * state[7]) -
       delta_quaternion[2] * state[8]) -
      delta_quaternion[3] * state[9];
  quaternion[1] =
      ((delta_quaternion[1] * state[6] + delta_quaternion[0] * state[7]) +
       delta_quaternion[3] * state[8]) -
      delta_quaternion[2] * state[9];
  quaternion[2] =
      ((delta_quaternion[2] * state[6] - delta_quaternion[3] * state[7]) +
       delta_quaternion[0] * state[8]) +
      delta_quaternion[1] * state[9];
  quaternion[3] =
      ((delta_quaternion[3] * state[6] + delta_quaternion[2] * state[7]) -
       delta_quaternion[1] * state[8]) +
      delta_quaternion[0] * state[9];
  angle_norm = b_norm(quaternion);
  quaternion[0] /= angle_norm;
  quaternion[1] /= angle_norm;
  quaternion[2] /= angle_norm;
  quaternion[3] /= angle_norm;
  /*  Chuẩn hóa để chống trôi số học */
  /*  Suy giảm bias gia tốc kế theo mô hình quá trình Gauss-Markov bậc 1 */
  phi_acc = exp(-cfg[0] / fmax(cfg[18], 2.2204460492503131E-16));
  accel_bias[0] = phi_acc * state[10];
  accel_bias[1] = phi_acc * state[11];
  accel_bias[2] = phi_acc * state[12];
  /*  =========================================================================
   */
  /*  3. LAN TRUYỀN MA TRẬN HIỆP PHƯƠNG SAI SAI SỐ P (400 Hz) */
  /*  =========================================================================
   */
  /*  Ma trận chuyển đổi trạng thái sai số phi tuyến rời rạc F (19x19) */
  /*  Tối ưu hóa nhân khối thưa F * P * F' cho DSP C2000 (nhanh gấp 11 lần ở mọi
   * bước 100 Hz, */
  /*  bảo toàn kết quả toán học 100% đến 1e-16 so với nhân ma trận đặc
   * 19x19x19): */
  for (i = 0; i < 9; i++) {
    Cbn[i] = -Cbn[i];
  }
  /* SKEW_MAT Tạo ma trận phản đối xứng 3x3 từ vector 3x1 cho phép tính tích có
   * hướng (cross product). */
  dv[0] = 0.0;
  dv[3] = -accel_corrected[2];
  dv[6] = accel_corrected[1];
  dv[1] = accel_corrected[2];
  dv[4] = 0.0;
  dv[7] = -accel_corrected[0];
  dv[2] = -accel_corrected[1];
  dv[5] = accel_corrected[0];
  dv[8] = 0.0;
  memset(&F47[0], 0, 9U * sizeof(double));
  for (i = 0; i < 3; i++) {
    roll_est = F47[3 * i];
    F47_tmp = 3 * i + 1;
    accepted = 3 * i + 2;
    for (b_i = 0; b_i < 3; b_i++) {
      Cbn_tmp = dv[b_i + 3 * i];
      roll_est += Cbn[3 * b_i] * Cbn_tmp;
      F47[F47_tmp] += Cbn[3 * b_i + 1] * Cbn_tmp;
      F47[accepted] += Cbn[3 * b_i + 2] * Cbn_tmp;
    }
    F47[3 * i] = roll_est;
  }
  angle_norm = cfg[0];
  for (i = 0; i < 9; i++) {
    F47[i] *= angle_norm;
    Cbn[i] *= angle_norm;
  }
  eye(F77_tmp);
  /* SKEW_MAT Tạo ma trận phản đối xứng 3x3 từ vector 3x1 cho phép tính tích có
   * hướng (cross product). */
  F77[0] = F77_tmp[0];
  F77[1] = F77_tmp[1] - w_en_ned_tmp;
  F77[2] = F77_tmp[2] - -w_nb_body[1] * cfg[0];
  F77[3] = F77_tmp[3] - -w_nb_body[2] * cfg[0];
  F77[4] = F77_tmp[4];
  F77[5] = F77_tmp[5] - cr;
  F77[6] = F77_tmp[6] - b_Cbn_tmp;
  F77[7] = F77_tmp[7] - -w_nb_body[0] * cfg[0];
  F77[8] = F77_tmp[8];
  /*  Tự động nhận diện trạng thái lặn ngầm theo cảm biến áp kế đo sâu (> 0.5m):
   */
  /*  Nước biển hấp thụ hoàn toàn sóng vệ tinh GNSS ở độ sâu > 0.5m. */
  /*  Khi lặn ngầm mất GNSS: Thuật toán tự động khóa hiệu chuẩn Boresight &
   * Scale Factor. */
  if (((measurement_flags[0] == 0.0) &&
       (((measurement_flags[1] != 0.0) && (depth_meas > 0.5)) ||
        (position[2] > 0.5))) ||
      (cfg[20] != 0.0)) {
    lock_calib = true;
  } else {
    lock_calib = false;
  }
  /*  Bước 1: FP = F * covariance (chỉ tác động lên hàng 1:12, hàng 13:19 giữ
   * nguyên) */
  memcpy(&FP[0], &covariance[0], 361U * sizeof(double));
  for (i = 0; i < 19; i++) {
    FP[19 * i] = covariance[19 * i] + angle_norm * covariance[19 * i + 3];
    F47_tmp = 19 * i + 1;
    FP[F47_tmp] = covariance[F47_tmp] + angle_norm * covariance[19 * i + 4];
    F47_tmp = 19 * i + 2;
    FP[F47_tmp] = covariance[F47_tmp] + angle_norm * covariance[19 * i + 5];
  }
  for (i = 0; i < 3; i++) {
    angle_norm = F47[i];
    Cbn_tmp = F47[i + 3];
    roll_est = F47[i + 6];
    for (b_i = 0; b_i < 19; b_i++) {
      b_covariance[i + 3 * b_i] = covariance[(i + 19 * b_i) + 3] +
                                  ((angle_norm * covariance[19 * b_i + 6] +
                                    Cbn_tmp * covariance[19 * b_i + 7]) +
                                   roll_est * covariance[19 * b_i + 8]);
    }
  }
  memset(&HP[0], 0, 57U * sizeof(double));
  for (b_i = 0; b_i < 19; b_i++) {
    angle_norm = HP[3 * b_i];
    F47_tmp = 3 * b_i + 1;
    accepted = 3 * b_i + 2;
    for (i = 0; i < 3; i++) {
      Cbn_tmp = covariance[(i + 19 * b_i) + 9];
      angle_norm += Cbn[3 * i] * Cbn_tmp;
      HP[F47_tmp] += Cbn[3 * i + 1] * Cbn_tmp;
      HP[accepted] += Cbn[3 * i + 2] * Cbn_tmp;
    }
    HP[3 * b_i] = angle_norm;
    FP[19 * b_i + 3] = b_covariance[3 * b_i] + angle_norm;
    F47_tmp = 3 * b_i + 1;
    FP[19 * b_i + 4] = b_covariance[F47_tmp] + HP[F47_tmp];
    F47_tmp = 3 * b_i + 2;
    FP[19 * b_i + 5] = b_covariance[F47_tmp] + HP[F47_tmp];
  }
  for (i = 0; i < 3; i++) {
    angle_norm = F77[i];
    Cbn_tmp = F77[i + 3];
    roll_est = F77[i + 6];
    for (b_i = 0; b_i < 19; b_i++) {
      F47_tmp = i + 19 * b_i;
      FP[F47_tmp + 6] = ((angle_norm * covariance[19 * b_i + 6] +
                          Cbn_tmp * covariance[19 * b_i + 7]) +
                         roll_est * covariance[19 * b_i + 8]) -
                        cfg[0] * covariance[F47_tmp + 12];
    }
  }
  for (i = 0; i < 19; i++) {
    F47_tmp = 19 * i + 9;
    FP[F47_tmp] = phi_acc * covariance[F47_tmp];
    F47_tmp = 19 * i + 10;
    FP[F47_tmp] = phi_acc * covariance[F47_tmp];
    F47_tmp = 19 * i + 11;
    FP[F47_tmp] = phi_acc * covariance[F47_tmp];
  }
  /*  Bước 2: covariance = FP * F' + process_noise (chỉ tác động lên cột 1:12)
   */
  memcpy(&covariance[0], &FP[0], 361U * sizeof(double));
  for (i = 0; i < 3; i++) {
    for (b_i = 0; b_i < 19; b_i++) {
      F47_tmp = b_i + 19 * i;
      covariance[F47_tmp] = FP[F47_tmp] + cfg[0] * FP[b_i + 19 * (i + 3)];
    }
  }
  for (i = 0; i < 19; i++) {
    for (b_i = 0; b_i < 3; b_i++) {
      HP[i + 19 * b_i] =
          FP[i + 19 * (b_i + 3)] +
          ((FP[i + 114] * F47[b_i] + FP[i + 133] * F47[b_i + 3]) +
           FP[i + 152] * F47[b_i + 6]);
    }
  }
  memset(&b_FP[0], 0, 57U * sizeof(double));
  for (c_i = 0; c_i < 3; c_i++) {
    for (i = 0; i < 3; i++) {
      angle_norm = Cbn[c_i + 3 * i];
      for (b_i = 0; b_i < 19; b_i++) {
        F47_tmp = b_i + 19 * c_i;
        b_FP[F47_tmp] += FP[b_i + 19 * (i + 9)] * angle_norm;
      }
    }
    for (i = 0; i < 19; i++) {
      F47_tmp = i + 19 * c_i;
      covariance[i + 19 * (c_i + 3)] = HP[F47_tmp] + b_FP[F47_tmp];
    }
  }
  for (i = 0; i < 19; i++) {
    for (b_i = 0; b_i < 3; b_i++) {
      covariance[i + 19 * (b_i + 6)] =
          ((FP[i + 114] * F77[b_i] + FP[i + 133] * F77[b_i + 3]) +
           FP[i + 152] * F77[b_i + 6]) -
          cfg[0] * FP[i + 19 * (b_i + 12)];
    }
  }
  for (i = 0; i < 57; i++) {
    covariance[i + 171] = phi_acc * FP[i + 171];
  }
  if (lock_calib) {
    /*  Do not modify the caller's Q. Generated C receives Q by pointer. */
    for (i = 0; i < 19; i++) {
      for (b_i = 0; b_i < 15; b_i++) {
        F47_tmp = b_i + 19 * i;
        covariance[F47_tmp] += process_noise[F47_tmp];
      }
    }
    for (i = 0; i < 15; i++) {
      F47_tmp = 19 * i + 15;
      covariance[F47_tmp] += process_noise[F47_tmp];
      F47_tmp = 19 * i + 16;
      covariance[F47_tmp] += process_noise[F47_tmp];
      F47_tmp = 19 * i + 17;
      covariance[F47_tmp] += process_noise[F47_tmp];
      F47_tmp = 19 * i + 18;
      covariance[F47_tmp] += process_noise[F47_tmp];
    }
  } else {
    for (i = 0; i < 361; i++) {
      covariance[i] += process_noise[i];
    }
  }
  /*  =========================================================================
   */
  /*  4. TẦNG CẬP NHẬT ĐO ĐẠC KALMAN (5 Hz) */
  /*  =========================================================================
   */
  /*  Số kênh báo cáo: 3 (GNSS, Depth, DVL) hoặc 4 nếu có thêm cờ từ kế */
  update_status[0] = 0.0;
  nis[0] = 0.0;
  update_status[1] = 0.0;
  nis[1] = 0.0;
  update_status[2] = 0.0;
  nis[2] = 0.0;
  update_status[3] = 0.0;
  nis[3] = 0.0;
  /*  -------------------------------------------------------------------------
   */
  /*  4.1. CẬP NHẬT GNSS (VỊ TRÍ, VẬN TỐC; GÓC HƯỚNG CHỈ KHI CÓ 2 ĂNG-TEN) */
  /*  -------------------------------------------------------------------------
   */
  /*  Quy ước: gnss_meas(7) = NaN nghĩa là bộ thu đơn ăng-ten (VD: VN-210-S), */
  /*  KHÔNG có số đo góc hướng -> chỉ cập nhật 6 hàng [vị trí; vận tốc]. */
  /*  gnss_meas(7) hữu hạn (VD: GEO-FOG 3D Dual) -> cập nhật đủ 7 hàng. */
  if (measurement_flags[0] != 0.0) {
    /*  Hỗ trợ cả NaN (trên MATLAB) và giá trị cờ -999.0 (trên C2000 khi
     * SupportNonFinite = false) */
    if (fabs(gnss_meas[6]) <= 10.0) {
      double b_R[49];
      double b_S[49];
      double b_a[7];
      double b_residual[7];
      /* QUAT_TO_CBN Chuyển đổi quaternion [w; x; y; z] sang ma trận xoay Cbn
       * (Body sang NED). */
      angle_norm = b_norm(quaternion);
      delta_quaternion[0] = quaternion[0] / angle_norm;
      delta_quaternion[1] = quaternion[1] / angle_norm;
      delta_quaternion[2] = quaternion[2] / angle_norm;
      delta_quaternion[3] = quaternion[3] / angle_norm;
      /*  Tính góc yaw hiện tại và phần dư residual (có cuộn tròn góc [-pi, pi])
       */
      Cbn_tmp = delta_quaternion[2] * delta_quaternion[2];
      /*  Đạo hàm riêng của góc yaw theo sai số góc quay delta_theta */
      roll_est = atan2(
          2.0 * (delta_quaternion[2] * delta_quaternion[3] +
                 delta_quaternion[0] * delta_quaternion[1]),
          1.0 - 2.0 * (delta_quaternion[1] * delta_quaternion[1] + Cbn_tmp));
      angle_norm = fmax(
          cos(-asin(fmax(fmin(2.0 * (delta_quaternion[1] * delta_quaternion[3] -
                                     delta_quaternion[0] * delta_quaternion[2]),
                              1.0),
                         -1.0))),
          1.0E-6);
      memset(&H_gnss7[0], 0, 133U * sizeof(double));
      H_gnss7[48] = 0.0;
      H_gnss7[55] = sin(roll_est) / angle_norm;
      H_gnss7[62] = cos(roll_est) / angle_norm;
      phi_acc = cfg[14] * cfg[14];
      cr = cfg[15] * cfg[15];
      Cbn_tmp = gnss_meas[6] -
                atan2(2.0 * (delta_quaternion[1] * delta_quaternion[2] +
                             delta_quaternion[0] * delta_quaternion[3]),
                      1.0 - 2.0 * (Cbn_tmp +
                                   delta_quaternion[3] * delta_quaternion[3]));
      b_residual[6] = atan2(sin(Cbn_tmp), cos(Cbn_tmp));
      for (i = 0; i < 3; i++) {
        roll_est = F77_tmp[3 * i];
        H_gnss7[7 * i] = roll_est;
        F47_tmp = 7 * (i + 3);
        H_gnss7[F47_tmp + 3] = roll_est;
        angle_norm = F77_tmp[3 * i + 1];
        H_gnss7[7 * i + 1] = angle_norm;
        H_gnss7[F47_tmp + 4] = angle_norm;
        angle_norm = F77_tmp[3 * i + 2];
        H_gnss7[7 * i + 2] = angle_norm;
        H_gnss7[F47_tmp + 5] = angle_norm;
        b_residual[i] = gnss_meas[i] - position[i];
        b_residual[i + 3] = gnss_meas[i + 3] - velocity[i];
        b_a[i] = phi_acc;
        b_a[i + 3] = cr;
      }
      b_a[6] = cfg[16] * cfg[16];
      b_diag(b_a, b_R);
      /* UPDATE_GNSS Cập nhật Kalman cho phép đo GNSS với cổng lọc NIS (6 hoặc 7
       * bậc tự do). */
      /*  =========================================================================
       */
      /*  CÁC HÀM BỔ TRỢ TÍNH TOÁN CẬP NHẬT KALMAN (LOCAL FUNCTIONS) */
      /*  =========================================================================
       */
      memset(&c_HP[0], 0, 133U * sizeof(double));
      for (i = 0; i < 19; i++) {
        delta_gnss[i] = 0.0;
        for (b_i = 0; b_i < 19; b_i++) {
          angle_norm = covariance[b_i + 19 * i];
          for (c_i = 0; c_i < 7; c_i++) {
            F47_tmp = c_i + 7 * i;
            c_HP[F47_tmp] += H_gnss7[c_i + 7 * b_i] * angle_norm;
          }
        }
      }
      for (i = 0; i < 7; i++) {
        for (b_i = 0; b_i < 19; b_i++) {
          b_y_tmp[b_i + 19 * i] = H_gnss7[i + 7 * b_i];
        }
      }
      for (b_i = 0; b_i < 7; b_i++) {
        for (c_i = 0; c_i < 7; c_i++) {
          angle_norm = 0.0;
          for (i = 0; i < 19; i++) {
            angle_norm += c_HP[b_i + 7 * i] * b_y_tmp[i + 19 * c_i];
          }
          F47_tmp = b_i + 7 * c_i;
          b_S[F47_tmp] = angle_norm + b_R[F47_tmp];
        }
        b_a[b_i] = b_residual[b_i];
      }
      b_mldivide(b_S, b_a);
      roll_est = 0.0;
      for (i = 0; i < 7; i++) {
        roll_est += b_residual[i] * b_a[i];
      }
      /*  Ngưỡng Chi-square mức tin cậy 99% theo số bậc tự do: */
      /*    6 bậc (đơn ăng-ten: vị trí + vận tốc)       : 16.81 */
      /*    7 bậc (2 ăng-ten: vị trí + vận tốc + hướng)  : 18.48 (mức 99.9%
       * là 24.32) */
      b = (roll_est <= 18.48);
      accepted = b;
      if (b) {
        /*  Ma trận độ lợi Kalman K & Cập nhật Joseph hạng thấp tối ưu cho DSP
         * C2000: */
        /*  P = (I - K*H)*P*(I - K*H)' + K*R*K' = (P - K*HP) - ((P -
         * K*HP)*H')*K' + (K*R)*K' */
        memset(&b_K[0], 0, 133U * sizeof(double));
        for (i = 0; i < 7; i++) {
          for (b_i = 0; b_i < 19; b_i++) {
            angle_norm = b_y_tmp[b_i + 19 * i];
            for (c_i = 0; c_i < 19; c_i++) {
              F47_tmp = c_i + 19 * i;
              b_K[F47_tmp] += covariance[c_i + 19 * b_i] * angle_norm;
            }
          }
        }
        b_mrdiv(b_K, b_S);
        if (lock_calib) {
          for (i = 0; i < 7; i++) {
            b_K[19 * i + 15] = 0.0;
            b_K[19 * i + 16] = 0.0;
            b_K[19 * i + 17] = 0.0;
            b_K[19 * i + 18] = 0.0;
          }
        }
        memset(&delta_gnss[0], 0, 19U * sizeof(double));
        for (i = 0; i < 7; i++) {
          for (b_i = 0; b_i < 19; b_i++) {
            delta_gnss[b_i] += b_K[b_i + 19 * i] * b_residual[i];
          }
        }
        for (c_i = 0; c_i < 19; c_i++) {
          for (b_i = 0; b_i < 19; b_i++) {
            angle_norm = 0.0;
            for (i = 0; i < 7; i++) {
              angle_norm += b_K[c_i + 19 * i] * c_HP[i + 7 * b_i];
            }
            F47_tmp = c_i + 19 * b_i;
            FP[F47_tmp] = covariance[F47_tmp] - angle_norm;
          }
          for (i = 0; i < 7; i++) {
            H_gnss7[i + 7 * c_i] = b_K[c_i + 19 * i];
          }
        }
        memset(&c_HP[0], 0, 133U * sizeof(double));
        for (i = 0; i < 7; i++) {
          for (b_i = 0; b_i < 19; b_i++) {
            angle_norm = b_y_tmp[b_i + 19 * i];
            for (c_i = 0; c_i < 19; c_i++) {
              F47_tmp = c_i + 19 * i;
              c_HP[F47_tmp] += FP[c_i + 19 * b_i] * angle_norm;
            }
          }
        }
        memset(&b_y_tmp[0], 0, 133U * sizeof(double));
        for (i = 0; i < 7; i++) {
          for (b_i = 0; b_i < 7; b_i++) {
            angle_norm = b_R[b_i + 7 * i];
            for (c_i = 0; c_i < 19; c_i++) {
              F47_tmp = c_i + 19 * i;
              b_y_tmp[F47_tmp] += b_K[c_i + 19 * b_i] * angle_norm;
            }
          }
        }
        for (b_i = 0; b_i < 19; b_i++) {
          for (c_i = 0; c_i < 19; c_i++) {
            angle_norm = 0.0;
            for (i = 0; i < 7; i++) {
              angle_norm += c_HP[b_i + 19 * i] * H_gnss7[i + 7 * c_i];
            }
            F47_tmp = b_i + 19 * c_i;
            covariance[F47_tmp] = FP[F47_tmp] - angle_norm;
          }
        }
        memset(&FP[0], 0, 361U * sizeof(double));
        for (i = 0; i < 19; i++) {
          for (b_i = 0; b_i < 7; b_i++) {
            angle_norm = H_gnss7[b_i + 7 * i];
            for (c_i = 0; c_i < 19; c_i++) {
              F47_tmp = c_i + 19 * i;
              FP[F47_tmp] += b_y_tmp[c_i + 19 * b_i] * angle_norm;
            }
          }
        }
        for (i = 0; i < 361; i++) {
          covariance[i] += FP[i];
        }
        for (i = 0; i < 19; i++) {
          for (c_i = 0; c_i < 19; c_i++) {
            F47_tmp = c_i + 19 * i;
            FP[F47_tmp] =
                0.5 * (covariance[F47_tmp] + covariance[i + 19 * c_i]);
          }
        }
        memcpy(&covariance[0], &FP[0], 361U * sizeof(double));
        /*  Đảm bảo tính đối xứng tuyệt đối */
      }
      nis[0] = roll_est;
    } else {
      double R[36];
      double S[36];
      double a[6];
      memset(&H_gnss6[0], 0, 114U * sizeof(double));
      /*  Quan sát vị trí trực tiếp */
      /*  Quan sát vận tốc trực tiếp */
      roll_est = cfg[14] * cfg[14];
      phi_acc = cfg[15] * cfg[15];
      for (i = 0; i < 3; i++) {
        angle_norm = F77_tmp[3 * i];
        H_gnss6[6 * i] = angle_norm;
        F47_tmp = 6 * (i + 3);
        H_gnss6[F47_tmp + 3] = angle_norm;
        angle_norm = F77_tmp[3 * i + 1];
        H_gnss6[6 * i + 1] = angle_norm;
        H_gnss6[F47_tmp + 4] = angle_norm;
        angle_norm = F77_tmp[3 * i + 2];
        H_gnss6[6 * i + 2] = angle_norm;
        H_gnss6[F47_tmp + 5] = angle_norm;
        residual[i] = gnss_meas[i] - position[i];
        residual[i + 3] = gnss_meas[i + 3] - velocity[i];
        a[i] = roll_est;
        a[i + 3] = phi_acc;
      }
      c_diag(a, R);
      /* UPDATE_GNSS Cập nhật Kalman cho phép đo GNSS với cổng lọc NIS (6 hoặc 7
       * bậc tự do). */
      /*  =========================================================================
       */
      /*  CÁC HÀM BỔ TRỢ TÍNH TOÁN CẬP NHẬT KALMAN (LOCAL FUNCTIONS) */
      /*  =========================================================================
       */
      memset(&b_HP[0], 0, 114U * sizeof(double));
      for (i = 0; i < 19; i++) {
        delta_gnss[i] = 0.0;
        for (c_i = 0; c_i < 19; c_i++) {
          angle_norm = covariance[c_i + 19 * i];
          for (b_i = 0; b_i < 6; b_i++) {
            F47_tmp = b_i + 6 * i;
            b_HP[F47_tmp] += H_gnss6[b_i + 6 * c_i] * angle_norm;
          }
        }
      }
      for (i = 0; i < 6; i++) {
        for (b_i = 0; b_i < 19; b_i++) {
          y_tmp[b_i + 19 * i] = H_gnss6[i + 6 * b_i];
        }
      }
      for (c_i = 0; c_i < 6; c_i++) {
        for (b_i = 0; b_i < 6; b_i++) {
          angle_norm = 0.0;
          for (i = 0; i < 19; i++) {
            angle_norm += b_HP[c_i + 6 * i] * y_tmp[i + 19 * b_i];
          }
          F47_tmp = c_i + 6 * b_i;
          S[F47_tmp] = angle_norm + R[F47_tmp];
        }
        a[c_i] = residual[c_i];
      }
      c_mldivide(S, a);
      roll_est = 0.0;
      for (i = 0; i < 6; i++) {
        roll_est += residual[i] * a[i];
      }
      /*  Ngưỡng Chi-square mức tin cậy 99% theo số bậc tự do: */
      /*    6 bậc (đơn ăng-ten: vị trí + vận tốc)       : 16.81 */
      /*    7 bậc (2 ăng-ten: vị trí + vận tốc + hướng)  : 18.48 (mức 99.9%
       * là 24.32) */
      b = (roll_est <= 16.81);
      accepted = b;
      if (b) {
        /*  Ma trận độ lợi Kalman K & Cập nhật Joseph hạng thấp tối ưu cho DSP
         * C2000: */
        /*  P = (I - K*H)*P*(I - K*H)' + K*R*K' = (P - K*HP) - ((P -
         * K*HP)*H')*K' + (K*R)*K' */
        memset(&K[0], 0, 114U * sizeof(double));
        for (i = 0; i < 6; i++) {
          for (b_i = 0; b_i < 19; b_i++) {
            angle_norm = y_tmp[b_i + 19 * i];
            for (c_i = 0; c_i < 19; c_i++) {
              F47_tmp = c_i + 19 * i;
              K[F47_tmp] += covariance[c_i + 19 * b_i] * angle_norm;
            }
          }
        }
        c_mrdiv(K, S);
        if (lock_calib) {
          for (i = 0; i < 6; i++) {
            K[19 * i + 15] = 0.0;
            K[19 * i + 16] = 0.0;
            K[19 * i + 17] = 0.0;
            K[19 * i + 18] = 0.0;
          }
        }
        memset(&delta_gnss[0], 0, 19U * sizeof(double));
        for (i = 0; i < 6; i++) {
          for (b_i = 0; b_i < 19; b_i++) {
            delta_gnss[b_i] += K[b_i + 19 * i] * residual[i];
          }
        }
        for (c_i = 0; c_i < 19; c_i++) {
          for (b_i = 0; b_i < 19; b_i++) {
            angle_norm = 0.0;
            for (i = 0; i < 6; i++) {
              angle_norm += K[c_i + 19 * i] * b_HP[i + 6 * b_i];
            }
            F47_tmp = c_i + 19 * b_i;
            FP[F47_tmp] = covariance[F47_tmp] - angle_norm;
          }
          for (i = 0; i < 6; i++) {
            H_gnss6[i + 6 * c_i] = K[c_i + 19 * i];
          }
        }
        memset(&b_HP[0], 0, 114U * sizeof(double));
        for (i = 0; i < 6; i++) {
          for (b_i = 0; b_i < 19; b_i++) {
            angle_norm = y_tmp[b_i + 19 * i];
            for (c_i = 0; c_i < 19; c_i++) {
              F47_tmp = c_i + 19 * i;
              b_HP[F47_tmp] += FP[c_i + 19 * b_i] * angle_norm;
            }
          }
        }
        memset(&y_tmp[0], 0, 114U * sizeof(double));
        for (i = 0; i < 6; i++) {
          for (b_i = 0; b_i < 6; b_i++) {
            angle_norm = R[b_i + 6 * i];
            for (c_i = 0; c_i < 19; c_i++) {
              F47_tmp = c_i + 19 * i;
              y_tmp[F47_tmp] += K[c_i + 19 * b_i] * angle_norm;
            }
          }
        }
        for (b_i = 0; b_i < 19; b_i++) {
          for (c_i = 0; c_i < 19; c_i++) {
            angle_norm = 0.0;
            for (i = 0; i < 6; i++) {
              angle_norm += b_HP[b_i + 19 * i] * H_gnss6[i + 6 * c_i];
            }
            F47_tmp = b_i + 19 * c_i;
            covariance[F47_tmp] = FP[F47_tmp] - angle_norm;
          }
        }
        memset(&FP[0], 0, 361U * sizeof(double));
        for (i = 0; i < 19; i++) {
          for (b_i = 0; b_i < 6; b_i++) {
            angle_norm = H_gnss6[b_i + 6 * i];
            for (c_i = 0; c_i < 19; c_i++) {
              F47_tmp = c_i + 19 * i;
              FP[F47_tmp] += y_tmp[c_i + 19 * b_i] * angle_norm;
            }
          }
        }
        for (i = 0; i < 361; i++) {
          covariance[i] += FP[i];
        }
        for (i = 0; i < 19; i++) {
          for (b_i = 0; b_i < 19; b_i++) {
            F47_tmp = b_i + 19 * i;
            FP[F47_tmp] =
                0.5 * (covariance[F47_tmp] + covariance[i + 19 * b_i]);
          }
        }
        memcpy(&covariance[0], &FP[0], 361U * sizeof(double));
        /*  Đảm bảo tính đối xứng tuyệt đối */
      }
      nis[0] = roll_est;
    }
    update_status[0] = accepted;
    /*  Nếu dữ liệu hợp lệ thì bơm sai số vào trạng thái danh định (Error
     * Injection) */
    if (accepted != 0) {
      gyro_bias[0] = state[13];
      boresight[0] = state[17];
      gyro_bias[1] = state[14];
      boresight[1] = state[18];
      gyro_bias[2] = state[15];
      boresight[2] = state[19];
      esekf19_inject_error(delta_gnss, covariance, position, velocity,
                           quaternion, accel_bias, gyro_bias, &scale,
                           boresight);
    }
  }
  /*  -------------------------------------------------------------------------
   */
  /*  4.2. CẬP NHẬT CẢM BIẾN ÁP SUẤT ĐỘ SÂU (DEPTH SENSOR) */
  /*  -------------------------------------------------------------------------
   */
  if (measurement_flags[1] != 0.0) {
    /*  Ma trận quan sát H_depth (1x19) - chỉ đo trực tiếp trục Down:
     * position(3) */
    /*  Thực hiện cập nhật Kalman và kiểm tra cổng lọc NIS (1 bậc tự do, ngưỡng
     * 99% là 6.63) */
    angle_norm =
        update_depth(covariance, dv1, depth_meas - position[2],
                     cfg[17] * cfg[17], lock_calib, delta_gnss, &nis[1]);
    update_status[1] = angle_norm;
    if (angle_norm != 0.0) {
      esekf19_inject_error(delta_gnss, covariance, position, velocity,
                           quaternion, accel_bias, gyro_bias, &scale,
                           boresight);
    }
  }
  /*  -------------------------------------------------------------------------
   */
  /*  4.2b. CẬP NHẬT HƯỚNG TỪ KẾ (MAGNETOMETER HEADING) - DÙNG CẢ TRÊN MẶT NƯỚC
   * VÀ KHI LẶN */
  /*  -------------------------------------------------------------------------
   */
  /*  Mô hình LÝ TƯỞNG: từ kế đã hiệu chuẩn hard/soft-iron hoàn hảo, chỉ còn
   * nhiễu trắng. */
  /*  Từ kế KHÔNG đo tư thế trực tiếp: nó đo vector từ trường trong hệ thân. */
  /*  Bộ lọc dùng roll/pitch ƯỚC LƯỢNG của chính nó để bù nghiêng (tilt
   * compensation), */
  /*  đưa vector về mặt phẳng ngang rồi tính ra GÓC HƯỚNG -> 1 phép đo vô hướng
   * cho yaw. */
  /*  (Không dùng vector 3 trục để tránh sai số từ trường kéo lệch roll/pitch.)
   */
  if ((measurement_flags[3] != 0.0) && (c_norm(mag_meas) > 1.0E-9)) {
    double delta_mag[19];
    double b_q_plus_tmp;
    double declination;
    double q_plus_tmp;
    /* QUAT_TO_CBN Chuyển đổi quaternion [w; x; y; z] sang ma trận xoay Cbn
     * (Body sang NED). */
    angle_norm = b_norm(quaternion);
    delta_quaternion[0] = quaternion[0] / angle_norm;
    delta_quaternion[1] = quaternion[1] / angle_norm;
    delta_quaternion[2] = quaternion[2] / angle_norm;
    delta_quaternion[3] = quaternion[3] / angle_norm;
    b_Cbn_tmp = delta_quaternion[2] * delta_quaternion[2];
    roll_est = atan2(
        2.0 * (delta_quaternion[2] * delta_quaternion[3] +
               delta_quaternion[0] * delta_quaternion[1]),
        1.0 - 2.0 * (delta_quaternion[1] * delta_quaternion[1] + b_Cbn_tmp));
    Cbn_tmp = asin(fmax(fmin(2.0 * (delta_quaternion[1] * delta_quaternion[3] -
                                    delta_quaternion[0] * delta_quaternion[2]),
                             1.0),
                        -1.0));
    /*  Bù nghiêng: m_h = Ry(pitch) * Rx(roll) * m_body  (= Rz(yaw)' * m_NED) */
    cr = cos(roll_est);
    phi_acc = sin(roll_est);
    roll_est = cos(-Cbn_tmp);
    angle_norm = sin(-Cbn_tmp);
    F77_tmp[0] = roll_est;
    F77_tmp[3] = 0.0;
    F77_tmp[6] = angle_norm;
    F77_tmp[2] = -angle_norm;
    F77_tmp[5] = 0.0;
    F77_tmp[8] = roll_est;
    F77_tmp[1] = 0.0;
    dv[0] = 1.0;
    F77_tmp[4] = 1.0;
    dv[3] = 0.0;
    F77_tmp[7] = 0.0;
    dv[6] = 0.0;
    dv[1] = 0.0;
    dv[4] = cr;
    dv[7] = -phi_acc;
    dv[2] = 0.0;
    dv[5] = phi_acc;
    dv[8] = cr;
    memset(&F77[0], 0, 9U * sizeof(double));
    memset(&w_en_ned[0], 0, 3U * sizeof(double));
    for (i = 0; i < 3; i++) {
      Cbn_tmp = F77[3 * i];
      F47_tmp = 3 * i + 1;
      accepted = 3 * i + 2;
      for (c_i = 0; c_i < 3; c_i++) {
        angle_norm = dv[c_i + 3 * i];
        Cbn_tmp += F77_tmp[3 * c_i] * angle_norm;
        F77[F47_tmp] += F77_tmp[3 * c_i + 1] * angle_norm;
        F77[accepted] += F77_tmp[3 * c_i + 2] * angle_norm;
      }
      F77[3 * i] = Cbn_tmp;
      angle_norm = mag_meas[i];
      w_en_ned[0] += Cbn_tmp * angle_norm;
      w_en_ned[1] += F77[3 * i + 1] * angle_norm;
    }
    /*  Với m_NED = [H*cos(D); H*sin(D); Z] thì m_level = [H*cos(D-yaw);
     * H*sin(D-yaw); Z] */
    /*  => yaw = atan2(-m_level(2), m_level(1)) + D   (D: độ từ thiên, cfg(22))
     */
    declination = cfg[21];
    /*  Phần dư góc hướng (cuộn tròn về [-pi, pi]) */
    angle_norm = atan2(
        2.0 * (delta_quaternion[1] * delta_quaternion[2] +
               delta_quaternion[0] * delta_quaternion[3]),
        1.0 - 2.0 * (b_Cbn_tmp + delta_quaternion[3] * delta_quaternion[3]));
    /*  Linearize the complete tilt-compensated residual, including its */
    /*  dependence on roll and pitch, using right attitude perturbations. */
    memset(&delta_gnss[0], 0, 19U * sizeof(double));
    roll_est = quaternion[0];
    phi_acc = quaternion[1];
    Cbn_tmp = quaternion[2];
    cr = quaternion[3];
    b_Cbn_tmp = roll_est * 0.99999999875;
    w_en_ned_tmp = phi_acc * 0.99999999875;
    q_plus_tmp = Cbn_tmp * 0.99999999875;
    b_q_plus_tmp = cr * 0.99999999875;
    for (i = 0; i < 3; i++) {
      double b_quaternion[4];
      double delta_gnss_tmp;
      delta_quaternion[1] = 0.0;
      delta_quaternion[2] = 0.0;
      delta_quaternion[3] = 0.0;
      delta_quaternion[0] = 0.99999999875;
      delta_quaternion[i + 1] = 4.9999999979166671E-5;
      /* QUAT_MULTIPLY Nhân hai quaternion [w; x; y; z]. */
      q_plus[0] = ((b_Cbn_tmp - phi_acc * delta_quaternion[1]) -
                   Cbn_tmp * delta_quaternion[2]) -
                  cr * delta_quaternion[3];
      q_plus[1] = ((roll_est * delta_quaternion[1] + w_en_ned_tmp) +
                   Cbn_tmp * delta_quaternion[3]) -
                  delta_quaternion[2] * cr;
      q_plus[2] =
          ((roll_est * delta_quaternion[2] - phi_acc * delta_quaternion[3]) +
           q_plus_tmp) +
          delta_quaternion[1] * cr;
      q_plus[3] =
          ((roll_est * delta_quaternion[3] + phi_acc * delta_quaternion[2]) -
           delta_quaternion[1] * Cbn_tmp) +
          b_q_plus_tmp;
      delta_quaternion[i + 1] = -delta_quaternion[i + 1];
      /* QUAT_MULTIPLY Nhân hai quaternion [w; x; y; z]. */
      b_quaternion[0] = ((b_Cbn_tmp - phi_acc * delta_quaternion[1]) -
                         Cbn_tmp * delta_quaternion[2]) -
                        cr * delta_quaternion[3];
      b_quaternion[1] = ((roll_est * delta_quaternion[1] + w_en_ned_tmp) +
                         Cbn_tmp * delta_quaternion[3]) -
                        delta_quaternion[2] * cr;
      b_quaternion[2] =
          ((roll_est * delta_quaternion[2] - phi_acc * delta_quaternion[3]) +
           q_plus_tmp) +
          delta_quaternion[1] * cr;
      b_quaternion[3] =
          ((roll_est * delta_quaternion[3] + phi_acc * delta_quaternion[2]) -
           delta_quaternion[1] * Cbn_tmp) +
          b_q_plus_tmp;
      delta_gnss_tmp = magnetic_residual(q_plus, mag_meas, declination) -
                       magnetic_residual(b_quaternion, mag_meas, declination);
      delta_gnss[i + 6] =
          -atan2(sin(delta_gnss_tmp), cos(delta_gnss_tmp)) / 0.0002;
    }
    /*  Cập nhật Kalman vô hướng + cổng NIS 1 bậc tự do (99%: 6.63) */
    /*  (dùng chung hàm cập nhật vô hướng với cảm biến độ sâu) */
    angle_norm = (atan2(-w_en_ned[1], w_en_ned[0]) + cfg[21]) - angle_norm;
    angle_norm = update_depth(
        covariance, delta_gnss, atan2(sin(angle_norm), cos(angle_norm)),
        cfg[22] * cfg[22], lock_calib, delta_mag, &nis[3]);
    update_status[3] = angle_norm;
    if (angle_norm != 0.0) {
      esekf19_inject_error(delta_mag, covariance, position, velocity,
                           quaternion, accel_bias, gyro_bias, &scale,
                           boresight);
    }
  }
  /*  -------------------------------------------------------------------------
   */
  /*  4.3. CẬP NHẬT VẬN TỐC ĐÁY DVL A125 (ƯỚC LƯỢNG BORESIGHT VÀ SCALE FACTOR
   * HOẶC KHÓA ĐỂ ƯỚC LƯỢNG TƯ THẾ) */
  /*  -------------------------------------------------------------------------
   */
  if (measurement_flags[2] != 0.0) {
    double c_y_tmp[57];
    double b_position[20];
    /*  Gọi trực tiếp hàm mô hình DVL dùng chung */
    b_position[0] = position[0];
    b_position[3] = velocity[0];
    b_position[1] = position[1];
    b_position[4] = velocity[1];
    b_position[2] = position[2];
    b_position[5] = velocity[2];
    b_position[6] = quaternion[0];
    b_position[7] = quaternion[1];
    b_position[8] = quaternion[2];
    b_position[9] = quaternion[3];
    b_position[16] = scale;
    b_position[10] = accel_bias[0];
    b_position[13] = gyro_bias[0];
    b_position[17] = boresight[0];
    b_position[11] = accel_bias[1];
    b_position[14] = gyro_bias[1];
    b_position[18] = boresight[1];
    b_position[12] = accel_bias[2];
    b_position[15] = gyro_bias[2];
    b_position[19] = boresight[2];
    esekf19_dvl_model(b_position, gyro_meas, cfg, accel_corrected, b_covariance,
                      F47, w_en_ned, b_cfg, Cbn);
    /*  Kiểm tra cờ khóa hiệu chuẩn (Chế độ lặn ngầm / Navigation mode): */
    /*  Khi khóa, không cập nhật Boresight & Scale; dồn 100% thông tin DVL ước
     * lượng Tư thế và Vận tốc */
    /*  Cập nhật Kalman và kiểm tra cổng lọc NIS (3 bậc tự do, ngưỡng 99%
     * là 11.34) */
    accel_corrected[0] = dvl_meas[0] - accel_corrected[0];
    accel_corrected[1] = dvl_meas[1] - accel_corrected[1];
    accel_corrected[2] = dvl_meas[2] - accel_corrected[2];
    /* UPDATE_DVL Cập nhật Kalman cho vận tốc đáy DVL A125 (3 bậc tự do). */
    memset(&HP[0], 0, 57U * sizeof(double));
    for (i = 0; i < 19; i++) {
      delta_gnss[i] = 0.0;
      angle_norm = HP[3 * i];
      F47_tmp = 3 * i + 1;
      accepted = 3 * i + 2;
      for (c_i = 0; c_i < 19; c_i++) {
        Cbn_tmp = covariance[c_i + 19 * i];
        angle_norm += b_covariance[3 * c_i] * Cbn_tmp;
        HP[F47_tmp] += b_covariance[3 * c_i + 1] * Cbn_tmp;
        HP[accepted] += b_covariance[3 * c_i + 2] * Cbn_tmp;
      }
      HP[3 * i] = angle_norm;
    }
    for (i = 0; i < 3; i++) {
      for (b_i = 0; b_i < 19; b_i++) {
        c_y_tmp[b_i + 19 * i] = b_covariance[i + 3 * b_i];
      }
    }
    for (c_i = 0; c_i < 3; c_i++) {
      for (b_i = 0; b_i < 3; b_i++) {
        angle_norm = 0.0;
        for (i = 0; i < 19; i++) {
          angle_norm += HP[c_i + 3 * i] * c_y_tmp[i + 19 * b_i];
        }
        F47_tmp = c_i + 3 * b_i;
        Cbn[F47_tmp] = angle_norm + F47[F47_tmp];
      }
    }
    mldivide(Cbn, accel_corrected, w_en_ned);
    phi_acc =
        (accel_corrected[0] * w_en_ned[0] + accel_corrected[1] * w_en_ned[1]) +
        accel_corrected[2] * w_en_ned[2];
    /*  Ngưỡng phân phối Chi-square 3 bậc tự do ở mức độ tin cậy 99% là 11.34 */
    b = (phi_acc <= 11.34);
    if (b) {
      double c_K[57];
      memset(&b_FP[0], 0, 57U * sizeof(double));
      for (i = 0; i < 3; i++) {
        for (c_i = 0; c_i < 19; c_i++) {
          angle_norm = c_y_tmp[c_i + 19 * i];
          for (b_i = 0; b_i < 19; b_i++) {
            F47_tmp = b_i + 19 * i;
            b_FP[F47_tmp] += covariance[b_i + 19 * c_i] * angle_norm;
          }
        }
      }
      mrdiv(b_FP, Cbn, c_K);
      if (lock_calib) {
        for (i = 0; i < 3; i++) {
          c_K[19 * i + 15] = 0.0;
          c_K[19 * i + 16] = 0.0;
          c_K[19 * i + 17] = 0.0;
          c_K[19 * i + 18] = 0.0;
        }
      }
      memset(&delta_gnss[0], 0, 19U * sizeof(double));
      for (i = 0; i < 3; i++) {
        for (b_i = 0; b_i < 19; b_i++) {
          delta_gnss[b_i] += c_K[b_i + 19 * i] * accel_corrected[i];
        }
      }
      /*  Công thức Joseph hạng-3 tối ưu cho DSP C2000 đảm bảo ma trận luôn nửa
       * xác định dương */
      for (i = 0; i < 19; i++) {
        angle_norm = c_K[i];
        Cbn_tmp = c_K[i + 19];
        roll_est = c_K[i + 38];
        for (b_i = 0; b_i < 19; b_i++) {
          F47_tmp = i + 19 * b_i;
          FP[F47_tmp] =
              covariance[F47_tmp] -
              ((angle_norm * HP[3 * b_i] + Cbn_tmp * HP[3 * b_i + 1]) +
               roll_est * HP[3 * b_i + 2]);
        }
        b_covariance[3 * i] = angle_norm;
        b_covariance[3 * i + 1] = Cbn_tmp;
        b_covariance[3 * i + 2] = roll_est;
      }
      memset(&HP[0], 0, 57U * sizeof(double));
      memset(&b_FP[0], 0, 57U * sizeof(double));
      for (b_i = 0; b_i < 3; b_i++) {
        for (i = 0; i < 19; i++) {
          angle_norm = c_y_tmp[i + 19 * b_i];
          for (c_i = 0; c_i < 19; c_i++) {
            F47_tmp = c_i + 19 * b_i;
            HP[F47_tmp] += FP[c_i + 19 * i] * angle_norm;
          }
        }
        for (i = 0; i < 3; i++) {
          angle_norm = F47[i + 3 * b_i];
          for (c_i = 0; c_i < 19; c_i++) {
            F47_tmp = c_i + 19 * b_i;
            b_FP[F47_tmp] += c_K[c_i + 19 * i] * angle_norm;
          }
        }
      }
      for (i = 0; i < 19; i++) {
        angle_norm = HP[i];
        Cbn_tmp = HP[i + 19];
        roll_est = HP[i + 38];
        for (b_i = 0; b_i < 19; b_i++) {
          F47_tmp = i + 19 * b_i;
          covariance[F47_tmp] =
              FP[F47_tmp] - ((angle_norm * b_covariance[3 * b_i] +
                              Cbn_tmp * b_covariance[3 * b_i + 1]) +
                             roll_est * b_covariance[3 * b_i + 2]);
        }
      }
      memset(&FP[0], 0, 361U * sizeof(double));
      for (i = 0; i < 19; i++) {
        for (c_i = 0; c_i < 3; c_i++) {
          angle_norm = b_covariance[c_i + 3 * i];
          for (b_i = 0; b_i < 19; b_i++) {
            F47_tmp = b_i + 19 * i;
            FP[F47_tmp] += b_FP[b_i + 19 * c_i] * angle_norm;
          }
        }
      }
      for (i = 0; i < 361; i++) {
        covariance[i] += FP[i];
      }
      for (i = 0; i < 19; i++) {
        for (b_i = 0; b_i < 19; b_i++) {
          F47_tmp = b_i + 19 * i;
          FP[F47_tmp] = 0.5 * (covariance[F47_tmp] + covariance[i + 19 * b_i]);
        }
      }
      memcpy(&covariance[0], &FP[0], 361U * sizeof(double));
    }
    nis[2] = phi_acc;
    update_status[2] = b;
    if (b) {
      if (lock_calib) {
        delta_gnss[15] = 0.0;
        delta_gnss[16] = 0.0;
        delta_gnss[17] = 0.0;
        delta_gnss[18] = 0.0;
        /*  Cố định tuyệt đối Scale và Boresight */
      }
      esekf19_inject_error(delta_gnss, covariance, position, velocity,
                           quaternion, accel_bias, gyro_bias, &scale,
                           boresight);
    }
  }
  /*  =========================================================================
   */
  /*  5. ĐÓNG GÓI VECTOR TRẠNG THÁI DANH ĐỊNH ĐÃ CẬP NHẬT */
  /*  =========================================================================
   */
  state[0] = position[0];
  state[3] = velocity[0];
  state[1] = position[1];
  state[4] = velocity[1];
  state[2] = position[2];
  state[5] = velocity[2];
  state[6] = quaternion[0];
  state[7] = quaternion[1];
  state[8] = quaternion[2];
  state[9] = quaternion[3];
  state[16] = scale;
  state[10] = accel_bias[0];
  state[13] = gyro_bias[0];
  state[17] = boresight[0];
  state[11] = accel_bias[1];
  state[14] = gyro_bias[1];
  state[18] = boresight[1];
  state[12] = accel_bias[2];
  state[15] = gyro_bias[2];
  state[19] = boresight[2];
  /*  Đóng gói đầu ra chẩn đoán tùy chọn (Optional Diagnostic Output) */
}

/*
 * File trailer for esekf19_step.c
 *
 * [EOF]
 */
