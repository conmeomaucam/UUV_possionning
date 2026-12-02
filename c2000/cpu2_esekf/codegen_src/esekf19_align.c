/*
 * File: esekf19_align.c
 *
 * MATLAB Coder version            : 25.2
 * C/C++ source code generated on  : 02-Dec-2026 15:21:22
 */

/* Include Files */
#include "esekf19_align.h"
#include "esekf19_init.h"
#include <math.h>
#include <string.h>

/* Function Definitions */
/*
 * ESEKF19_ALIGN Thuật toán căn chỉnh tĩnh ban đầu (Initial Alignment) cho hệ
 * dẫn đường UUV Thực hiện tuần tự 2 pha căn chỉnh chuẩn theo vật lý và cảm
 * biến:
 *      - Pha 1: Căn chỉnh thô góc nghiêng (Leveling) bằng gia tốc kế (mặc định
 * 2 giây = 200 mẫu ở 100 Hz).
 *      - Pha 2: Căn chỉnh thô góc hướng (Heading Alignment) bằng từ kế bù
 * nghiêng hoặc GNSS (5 mẫu ở 5 Hz).
 *      - Pha 3 (Hoàn thành): Tự động tính Euler ban đầu, gọi esekf19_init để
 * sinh state (20x1), hiệp phương sai P (19x19) và Q (19x19) tương thích hoàn
 * toàn cho esekf19_step.
 *
 *    Cú pháp:
 *        [align_state, is_done, state_init, P_init, Q_init] = esekf19_align(
 * ... align_state, imu_meas, mag_meas, gnss_meas, depth_meas, flags, cfg,
 * noise_cfg)
 *
 *    Đầu vào:
 *        align_state - Vector trạng thái nội bộ của bộ căn chỉnh (11x1):
 *                      (1) phase: Pha hiện tại (1: Leveling, 2: Heading, 3: Đã
 * xong) (2) level_count: Số mẫu gia tốc kế đã tích lũy (3) Pha 1: trạng thái
 * kiểm tra chuyển động GNSS; pha 2: số mẫu hướng (4) roll0: Góc roll ước lượng
 * sau leveling (rad) (5) pitch0: Góc pitch ước lượng sau leveling (rad) (6)
 * psi0: Góc yaw ước lượng sau heading align (rad) (7:8) Pha 1: vận tốc GNSS
 * Bắc, Đông ban đầu; pha 2: tổng sin, cos góc hướng (9:11) Pha 1: tổng gia tốc
 * kế; pha 2: (9) bằng 1 nếu đã xác nhận ổn định imu_meas    - Vector đo thô IMU
 * 6x1: [accel_meas(3); gyro_meas(3)] (m/s^2, rad/s) mag_meas    - Vector từ
 * trường 3 trục trong hệ thân [mx; my; mz] (3x1) gnss_meas   - Vector đo GNSS
 * [pos_NED(3); vel_NED(3); yaw(1)] (7x1) depth_meas  - Giá trị đo độ sâu từ cảm
 * biến áp suất (m) flags       - Cờ hợp lệ cảm biến [co_GNSS; co_Depth; co_DVL;
 * co_MAG] (4x1) cfg         - Vector cấu hình bộ lọc ES-EKF (23x1) noise_cfg -
 * Vector tham số nhiễu quá trình (8x1)
 *
 *    Đầu ra:
 *        align_state - Vector trạng thái căn chỉnh cập nhật (11x1)
 *        is_done     - Cờ báo hoàn thành (true/false)
 *        state_init  - Vector trạng thái danh định ban đầu (20x1) khi is_done
 * == true P_init      - Ma trận hiệp phương sai ban đầu (19x19) khi is_done ==
 * true Q_init      - Ma trận hiệp phương sai nhiễu quá trình (19x19) khi
 * is_done == true
 *
 * Arguments    : double align_state[11]
 *                const double imu_meas[6]
 *                const double mag_meas[3]
 *                const double gnss_meas[7]
 *                double depth_meas
 *                const double flags[4]
 *                const double cfg[23]
 *                const double noise_cfg[8]
 *                boolean_T *is_done
 *                double state_init[20]
 *                double P_init[361]
 *                double Q_init[361]
 * Return Type  : void
 */
void esekf19_align(double align_state[11], const double imu_meas[6],
                   const double mag_meas[3], const double gnss_meas[7],
                   double depth_meas, const double flags[4],
                   const double cfg[23], const double noise_cfg[8],
                   boolean_T *is_done, double state_init[20],
                   double P_init[361], double Q_init[361])
{
  double c_cp0[9];
  double m_level[3];
  double head_cos;
  double head_count;
  double head_sin;
  double phase;
  double psi0;
  int i;
  int i1;
  /*  1. Khởi tạo mặc định nếu align_state rỗng */
  phase = align_state[0];
  head_count = align_state[2];
  psi0 = align_state[5];
  head_sin = align_state[6];
  head_cos = align_state[7];
  *is_done = false;
  memset(&state_init[0], 0, 20U * sizeof(double));
  memset(&P_init[0], 0, 361U * sizeof(double));
  memset(&Q_init[0], 0, 361U * sizeof(double));
  /*  Nếu đã hoàn thành từ trước, trả về ngay */
  if (align_state[0] >= 3.0) {
    *is_done = true;
  } else {
    double N_level;
    N_level = 2.0 / cfg[0];
    if (fabs(N_level) < 4.503599627370496E+15) {
      if (N_level >= 0.5) {
        N_level = floor(N_level + 0.5);
      } else if (N_level > -0.5) {
        N_level = 0.0;
      } else {
        N_level = ceil(N_level - 0.5);
      }
    }
    /*  2 giây tích lũy gia tốc kế (200 mẫu ở 100 Hz) */
    /*  5 mẫu đo hướng (1 giây ở 5 Hz) */
    /*  =========================================================================
     */
    /*  PHA 1: LEVELING BẰNG GIA TỐC KẾ */
    /*  =========================================================================
     */
    if (align_state[0] == 1.0) {
      double level_count;
      double motion_state;
      m_level[0] = imu_meas[0] + align_state[8];
      m_level[1] = imu_meas[1] + align_state[9];
      m_level[2] = imu_meas[2] + align_state[10];
      level_count = align_state[1] + 1.0;
      /*  Dùng các ô nhớ trống của pha hướng để giữ giao diện cố định 11 phần
       * tử. */
      /*  0: chưa có vận tốc đầu, 1: đã có, 2: ổn định đến cuối cửa sổ, 3: đã
       * biến động. */
      motion_state = align_state[2];
      if (flags[0] != 0.0) {
        if ((align_state[2] == 0.0) &&
            (align_state[1] + 1.0 <= N_level / 4.0)) {
          align_state[6] = gnss_meas[3];
          align_state[7] = gnss_meas[4];
          motion_state = 1.0;
        } else if ((align_state[2] == 1.0) || (align_state[2] == 2.0)) {
          double cp0;
          double psi_sample;
          double sp0;
          /*  Gia tốc gây sai pitch 0,5 độ trong cửa sổ căn chỉnh, cộng */
          /*  biên nhiễu 3 sigma của hiệu hai mẫu vận tốc độc lập. */
          cp0 = cfg[1] * 0.00872686779075879 * (N_level * cfg[0]) +
                4.2426406871192857 * cfg[15];
          sp0 = gnss_meas[3] - align_state[6];
          psi_sample = sp0 * sp0;
          sp0 = gnss_meas[4] - align_state[7];
          if (psi_sample + sp0 * sp0 > cp0 * cp0) {
            motion_state = 3.0;
          } else if (align_state[1] + 1.0 >= 3.0 * N_level / 4.0) {
            motion_state = 2.0;
          }
        }
      }
      align_state[1] = level_count;
      align_state[2] = motion_state;
      align_state[8] = m_level[0];
      align_state[9] = m_level[1];
      align_state[10] = m_level[2];
      if (level_count >= N_level) {
        boolean_T has_psi_sample;
        m_level[0] /= level_count;
        m_level[1] /= level_count;
        m_level[2] /= level_count;
        /*  Tính Roll, Pitch tĩnh từ trọng trường */
        if ((motion_state == 2.0) &&
            (fabs(sqrt((m_level[0] * m_level[0] + m_level[1] * m_level[1]) +
                       m_level[2] * m_level[2]) -
                  cfg[1]) <= cfg[1] * 0.00872686779075879)) {
          has_psi_sample = true;
        } else {
          has_psi_sample = false;
        }
        align_state[0] = 2.0;
        align_state[2] = 0.0;
        align_state[3] = atan2(-m_level[1], -m_level[2]);
        align_state[4] = atan2(m_level[0], sqrt(m_level[1] * m_level[1] +
                                                m_level[2] * m_level[2]));
        align_state[6] = 0.0;
        align_state[7] = 0.0;
        align_state[8] = has_psi_sample;
        align_state[9] = 0.0;
        align_state[10] = 0.0;
      }
    } else {
      if (align_state[0] == 2.0) {
        double cp0;
        double level_count;
        double motion_state;
        double psi_sample;
        boolean_T has_psi_sample;
        boolean_T used_mag;
        psi_sample = 0.0;
        has_psi_sample = false;
        /*  Góc hướng ban đầu: VectorNav VN-210-S là cảm biến đơn ăng-ten
         * (Single-Antenna GNSS/INS), */
        /*  KHÔNG có GNSS Heading. Thông tin hướng hoàn toàn dựa vào Từ kế 3
         * trục (MAG) đã bù nghiêng */
        used_mag = false;
        if (flags[3] != 0.0) {
          double b_cp0[9];
          double dv[9];
          double sp0;
          level_count = cos(align_state[3]);
          motion_state = sin(align_state[3]);
          cp0 = cos(align_state[4]);
          sp0 = sin(align_state[4]);
          b_cp0[0] = cp0;
          b_cp0[3] = 0.0;
          b_cp0[6] = sp0;
          b_cp0[2] = -sp0;
          b_cp0[5] = 0.0;
          b_cp0[8] = cp0;
          b_cp0[1] = 0.0;
          dv[0] = 1.0;
          b_cp0[4] = 1.0;
          dv[3] = 0.0;
          b_cp0[7] = 0.0;
          dv[6] = 0.0;
          dv[1] = 0.0;
          dv[4] = level_count;
          dv[7] = -motion_state;
          dv[2] = 0.0;
          dv[5] = motion_state;
          dv[8] = level_count;
          memset(&c_cp0[0], 0, 9U * sizeof(double));
          memset(&m_level[0], 0, 3U * sizeof(double));
          for (i = 0; i < 3; i++) {
            int b_cp0_tmp;
            int cp0_tmp;
            motion_state = c_cp0[3 * i];
            cp0_tmp = 3 * i + 1;
            b_cp0_tmp = 3 * i + 2;
            for (i1 = 0; i1 < 3; i1++) {
              level_count = dv[i1 + 3 * i];
              motion_state += b_cp0[3 * i1] * level_count;
              c_cp0[cp0_tmp] += b_cp0[3 * i1 + 1] * level_count;
              c_cp0[b_cp0_tmp] += b_cp0[3 * i1 + 2] * level_count;
            }
            c_cp0[3 * i] = motion_state;
            level_count = mag_meas[i];
            m_level[0] += motion_state * level_count;
            m_level[1] += c_cp0[3 * i + 1] * level_count;
          }
          if (m_level[0] * m_level[0] + m_level[1] * m_level[1] > 1.0E-18) {
            psi_sample = atan2(-m_level[1], m_level[0]) + cfg[21];
            has_psi_sample = true;
            used_mag = true;
          }
        }
        /*  Dự phòng: Nếu có hệ thống GNSS kép (Dual-Antenna ví dụ GEO-FOG 3D)
         * có gnss_meas(7) hợp lệ */
        if ((!has_psi_sample) && (flags[0] != 0.0) &&
            (fabs(gnss_meas[6]) <= 10.0)) {
          psi_sample = gnss_meas[6];
          has_psi_sample = true;
        }
        if (has_psi_sample) {
          /*  Tích lũy vector góc hướng trên đường tròn đơn vị */
          head_sin = align_state[6] + sin(psi_sample);
          head_cos = align_state[7] + cos(psi_sample);
          head_count = align_state[2] + 1.0;
          if (align_state[2] + 1.0 >= 5.0) {
            psi0 = atan2(head_sin, head_cos);
            /*  Gọi hàm khởi tạo ma trận chuẩn của hệ thống */
            m_level[0] = align_state[3];
            m_level[1] = align_state[4];
            m_level[2] = psi0;
            esekf19_init(m_level, cfg[1], noise_cfg, state_init, P_init,
                         Q_init);
            /*  Cập nhật vị trí và vận tốc ban đầu từ GNSS / Depth nếu có sẵn */
            if (flags[0] != 0.0) {
              state_init[0] = gnss_meas[0];
              state_init[3] = gnss_meas[3];
              state_init[1] = gnss_meas[1];
              state_init[4] = gnss_meas[4];
              state_init[2] = gnss_meas[2];
              state_init[5] = gnss_meas[5];
            }
            if (flags[1] != 0.0) {
              state_init[2] = depth_meas;
              level_count = cfg[17];
            } else {
              level_count = cfg[14];
            }
            /*  Đồng bộ ma trận hiệp phương sai khởi tạo P_init theo cấu hình
             * cảm biến cfg */
            if (used_mag && (cfg[22] > 0.0)) {
              cp0 = cfg[22] / sqrt(align_state[2] + 1.0);
            } else if (cfg[16] > 0.0) {
              cp0 = cfg[16] / sqrt(align_state[2] + 1.0);
            } else {
              cp0 = 0.034906585039886591;
            }
            motion_state = cfg[14] * cfg[14];
            P_init[0] = motion_state;
            P_init[20] = motion_state;
            P_init[40] = level_count * level_count;
            level_count = cfg[15] * cfg[15];
            P_init[60] = level_count;
            P_init[80] = level_count;
            P_init[100] = level_count;
            P_init[120] = 7.6154354946677142E-5;
            /*  Trạng thái pha 2 lưu từ bản cũ còn chứa tổng gia tốc ở ô (9). */
            if ((align_state[8] == 1.0) && (align_state[9] == 0.0) &&
                (align_state[10] == 0.0)) {
              P_init[140] = 7.6154354946677142E-5;
            } else {
              P_init[140] = 0.0027415567780803771;
            }
            P_init[160] = cp0 * cp0;
            level_count = 0.002 * cfg[1];
            level_count *= level_count;
            P_init[180] = level_count;
            P_init[200] = level_count;
            P_init[220] = level_count;
            P_init[240] = 8.461594994075237E-12;
            P_init[260] = 8.461594994075237E-12;
            P_init[280] = 8.461594994075237E-12;
            P_init[300] = 0.0009;
            P_init[320] = 0.0027415567780803771;
            P_init[340] = 0.0027415567780803771;
            P_init[360] = 0.0027415567780803771;
            phase = 3.0;
            /*  Hoàn tất căn chỉnh! */
            *is_done = true;
          }
        }
      }
      /*  Cập nhật lại align_state */
      align_state[0] = phase;
      align_state[2] = head_count;
      align_state[5] = psi0;
      align_state[6] = head_sin;
      align_state[7] = head_cos;
    }
  }
}

/*
 * File trailer for esekf19_align.c
 *
 * [EOF]
 */
