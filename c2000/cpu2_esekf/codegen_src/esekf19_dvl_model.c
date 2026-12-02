/*
 * File: esekf19_dvl_model.c
 *
 * MATLAB Coder version            : 25.2
 * C/C++ source code generated on  : 01-Dec-2026 15:47:55
 */

/* Include Files */
#include "esekf19_dvl_model.h"
#include "esekf19_align_data.h"
#include "eye.h"
#include "norm.h"
#include <math.h>
#include <string.h>

/* Function Definitions */
/*
 * ESEKF19_DVL_MODEL Hàm phụ trợ dùng chung cho production và test:
 *    Tính toán dự đoán đo DVL, ma trận Jacobian H_dvl, và ma trận hiệp phương
 * sai R_dvl.
 *
 *    Đầu vào:
 *        state     - Vector trạng thái danh định 20 chiều:
 *                    [pos(1:3); vel(4:6); quat(7:10); ba(11:13); bg(14:16);
 * scale(17); boresight(18:20)] gyro_meas - Mẫu đo con quay khung thân [wx; wy;
 * wz] (rad/s) cfg       - Vector tham số hệ thống (chứa dt, lever_arm, w_ie,
 * noise params...)
 *
 *    Đầu ra:
 *        h_dvl              - Vận tốc đo dự đoán tại DVL: (1 + s) * Cbs * v_dvl
 * (3x1) H_dvl              - Ma trận quan sát giải tích (3x19) R_dvl - Ma trận
 * hiệp phương sai nhiễu đo (3x3, bao gồm cả số hạng bù E1) velocity_at_dvl    -
 * Vận tốc khung thân tại đầu đo DVL (3x1) body_rate_relative - Vận tốc góc
 * tương đối khung thân (3x1) Cbs                - Ma trận quay góc lắp đặt
 * Boresight trên SO(3) (3x3)
 *
 * Arguments    : const double state[20]
 *                const double gyro_meas[3]
 *                const double cfg[23]
 *                double h_dvl[3]
 *                double H_dvl[57]
 *                double R_dvl[9]
 *                double velocity_at_dvl[3]
 *                double body_rate_relative[3]
 *                double Cbs[9]
 * Return Type  : void
 */
void esekf19_dvl_model(const double state[20], const double gyro_meas[3],
                       const double cfg[23], double h_dvl[3], double H_dvl[57],
                       double R_dvl[9], double velocity_at_dvl[3],
                       double body_rate_relative[3], double Cbs[9])
{
  double Cnb[9];
  double K[9];
  double a[9];
  double b_skew_r[9];
  double skew_r[9];
  double b_cfg[3];
  double velocity_body[3];
  double w_in_body[3];
  double Cnb_tmp;
  double b_Cnb_tmp;
  double c_Cnb_tmp;
  double d_Cnb_tmp;
  double e_Cnb_tmp;
  double f_Cnb_tmp;
  double quaternion_idx_0;
  double quaternion_idx_1;
  double quaternion_idx_2;
  double quaternion_idx_3;
  double theta;
  int Cbs_tmp;
  int b_Cbs_tmp;
  int i;
  int i1;
  /*  1. Ma trận xoay và vận tốc khung thân */
  Cnb_tmp = b_norm(&state[6]);
  quaternion_idx_0 = state[6] / Cnb_tmp;
  quaternion_idx_1 = state[7] / Cnb_tmp;
  quaternion_idx_2 = state[8] / Cnb_tmp;
  quaternion_idx_3 = state[9] / Cnb_tmp;
  theta = quaternion_idx_3 * quaternion_idx_3;
  b_Cnb_tmp = quaternion_idx_2 * quaternion_idx_2;
  Cnb[0] = 1.0 - 2.0 * (b_Cnb_tmp + theta);
  Cnb_tmp = quaternion_idx_1 * quaternion_idx_2;
  c_Cnb_tmp = quaternion_idx_0 * quaternion_idx_3;
  Cnb[1] = 2.0 * (Cnb_tmp - c_Cnb_tmp);
  d_Cnb_tmp = quaternion_idx_1 * quaternion_idx_3;
  e_Cnb_tmp = quaternion_idx_0 * quaternion_idx_2;
  Cnb[2] = 2.0 * (d_Cnb_tmp + e_Cnb_tmp);
  Cnb[3] = 2.0 * (Cnb_tmp + c_Cnb_tmp);
  f_Cnb_tmp = quaternion_idx_1 * quaternion_idx_1;
  Cnb[4] = 1.0 - 2.0 * (f_Cnb_tmp + theta);
  quaternion_idx_3 *= quaternion_idx_2;
  Cnb_tmp = quaternion_idx_0 * quaternion_idx_1;
  Cnb[5] = 2.0 * (quaternion_idx_3 - Cnb_tmp);
  Cnb[6] = 2.0 * (d_Cnb_tmp - e_Cnb_tmp);
  Cnb[7] = 2.0 * (quaternion_idx_3 + Cnb_tmp);
  Cnb[8] = 1.0 - 2.0 * (f_Cnb_tmp + b_Cnb_tmp);
  memset(&velocity_body[0], 0, 3U * sizeof(double));
  /*  2. Bù bias con quay và vận tốc góc chuyển dời */
  Cnb_tmp = cfg[5] + cfg[8];
  b_cfg[0] = cfg[2] + state[4] / Cnb_tmp;
  b_cfg[1] = cfg[3] + -state[3] / (cfg[6] + cfg[8]);
  b_cfg[2] = cfg[4] + -state[4] * cfg[7] / Cnb_tmp;
  memset(&w_in_body[0], 0, 3U * sizeof(double));
  quaternion_idx_2 = velocity_body[0];
  quaternion_idx_0 = velocity_body[1];
  quaternion_idx_1 = velocity_body[2];
  b_Cnb_tmp = w_in_body[0];
  d_Cnb_tmp = w_in_body[1];
  e_Cnb_tmp = w_in_body[2];
  for (i = 0; i < 3; i++) {
    Cnb_tmp = Cnb[3 * i];
    f_Cnb_tmp = state[i + 3];
    quaternion_idx_2 += Cnb_tmp * f_Cnb_tmp;
    c_Cnb_tmp = b_cfg[i];
    b_Cnb_tmp += Cnb_tmp * c_Cnb_tmp;
    Cnb_tmp = Cnb[3 * i + 1];
    quaternion_idx_0 += Cnb_tmp * f_Cnb_tmp;
    d_Cnb_tmp += Cnb_tmp * c_Cnb_tmp;
    Cnb_tmp = Cnb[3 * i + 2];
    quaternion_idx_1 += Cnb_tmp * f_Cnb_tmp;
    e_Cnb_tmp += Cnb_tmp * c_Cnb_tmp;
  }
  /*  3. Bù vận tốc cảm ứng do cánh tay đòn */
  /*  4. Ma trận Boresight chuẩn trên nhóm Lie SO(3) */
  body_rate_relative[0] = (gyro_meas[0] - state[13]) - b_Cnb_tmp;
  velocity_body[0] = -state[17];
  body_rate_relative[1] = (gyro_meas[1] - state[14]) - d_Cnb_tmp;
  velocity_body[1] = -state[18];
  body_rate_relative[2] = (gyro_meas[2] - state[15]) - e_Cnb_tmp;
  velocity_body[2] = -state[19];
  velocity_at_dvl[0] = quaternion_idx_2 + (body_rate_relative[1] * cfg[11] -
                                           body_rate_relative[2] * cfg[10]);
  velocity_at_dvl[1] = quaternion_idx_0 + (body_rate_relative[2] * cfg[9] -
                                           body_rate_relative[0] * cfg[11]);
  velocity_at_dvl[2] = quaternion_idx_1 + (body_rate_relative[0] * cfg[10] -
                                           body_rate_relative[1] * cfg[9]);
  /*  Các hàm phụ trợ cục bộ */
  theta = c_norm(velocity_body);
  K[0] = 0.0;
  K[3] = state[19];
  K[6] = -state[18];
  K[1] = -state[19];
  K[4] = 0.0;
  K[7] = state[17];
  K[2] = state[18];
  K[5] = -state[17];
  K[8] = 0.0;
  if (theta > 1.0E-8) {
    Cnb_tmp = sin(theta) / theta;
    quaternion_idx_3 = (1.0 - cos(theta)) / (theta * theta);
    eye(skew_r);
    memset(&Cbs[0], 0, 9U * sizeof(double));
    for (i = 0; i < 3; i++) {
      theta = Cbs[3 * i];
      Cbs_tmp = 3 * i + 1;
      b_Cbs_tmp = 3 * i + 2;
      for (i1 = 0; i1 < 3; i1++) {
        f_Cnb_tmp = K[i1 + 3 * i];
        theta += K[3 * i1] * f_Cnb_tmp;
        Cbs[Cbs_tmp] += K[3 * i1 + 1] * f_Cnb_tmp;
        Cbs[b_Cbs_tmp] += K[3 * i1 + 2] * f_Cnb_tmp;
      }
      Cbs[3 * i] = theta;
    }
    for (i = 0; i < 9; i++) {
      Cbs[i] = (skew_r[i] + Cnb_tmp * K[i]) + quaternion_idx_3 * Cbs[i];
    }
  } else {
    eye(skew_r);
    memset(&Cbs[0], 0, 9U * sizeof(double));
    for (i = 0; i < 3; i++) {
      Cnb_tmp = Cbs[3 * i];
      Cbs_tmp = 3 * i + 1;
      b_Cbs_tmp = 3 * i + 2;
      for (i1 = 0; i1 < 3; i1++) {
        f_Cnb_tmp = K[i1 + 3 * i];
        Cnb_tmp += K[3 * i1] * f_Cnb_tmp;
        Cbs[Cbs_tmp] += K[3 * i1 + 1] * f_Cnb_tmp;
        Cbs[b_Cbs_tmp] += K[3 * i1 + 2] * f_Cnb_tmp;
      }
      Cbs[3 * i] = Cnb_tmp;
    }
    for (i = 0; i < 9; i++) {
      Cbs[i] = (skew_r[i] + K[i]) + 0.5 * Cbs[i];
    }
  }
  /*  5. Dự đoán phép đo DVL */
  for (i = 0; i < 9; i++) {
    K[i] = (state[16] + 1.0) * Cbs[i];
  }
  memset(&h_dvl[0], 0, 3U * sizeof(double));
  quaternion_idx_3 = h_dvl[0];
  theta = h_dvl[1];
  f_Cnb_tmp = h_dvl[2];
  for (i = 0; i < 3; i++) {
    Cnb_tmp = velocity_at_dvl[i];
    quaternion_idx_3 += K[3 * i] * Cnb_tmp;
    theta += K[3 * i + 1] * Cnb_tmp;
    f_Cnb_tmp += K[3 * i + 2] * Cnb_tmp;
  }
  h_dvl[2] = f_Cnb_tmp;
  h_dvl[1] = theta;
  h_dvl[0] = quaternion_idx_3;
  /*  6. Xây dựng ma trận Jacobi đo đạc H_dvl (3x19) */
  memset(&H_dvl[0], 0, 57U * sizeof(double));
  for (i = 0; i < 3; i++) {
    Cbs_tmp = 3 * (i + 3);
    quaternion_idx_3 = 0.0;
    theta = 0.0;
    f_Cnb_tmp = 0.0;
    for (i1 = 0; i1 < 3; i1++) {
      Cnb_tmp = Cnb[i1 + 3 * i];
      quaternion_idx_3 += K[3 * i1] * Cnb_tmp;
      theta += K[3 * i1 + 1] * Cnb_tmp;
      f_Cnb_tmp += K[3 * i1 + 2] * Cnb_tmp;
    }
    H_dvl[Cbs_tmp + 2] = f_Cnb_tmp;
    H_dvl[Cbs_tmp + 1] = theta;
    H_dvl[Cbs_tmp] = quaternion_idx_3;
  }
  /*  Đạo hàm theo sai số vận tốc NED */
  skew_r[0] = 0.0;
  skew_r[3] = -cfg[11];
  skew_r[6] = cfg[10];
  skew_r[1] = cfg[11];
  skew_r[4] = 0.0;
  skew_r[7] = -cfg[9];
  skew_r[2] = -cfg[10];
  skew_r[5] = cfg[9];
  skew_r[8] = 0.0;
  Cnb[0] = 0.0;
  Cnb[3] = -e_Cnb_tmp;
  Cnb[6] = d_Cnb_tmp;
  Cnb[1] = e_Cnb_tmp;
  Cnb[4] = 0.0;
  Cnb[7] = -b_Cnb_tmp;
  Cnb[2] = -d_Cnb_tmp;
  Cnb[5] = b_Cnb_tmp;
  Cnb[8] = 0.0;
  a[0] = 0.0;
  a[3] = -quaternion_idx_1;
  a[6] = quaternion_idx_0;
  a[1] = quaternion_idx_1;
  a[4] = 0.0;
  a[7] = -quaternion_idx_2;
  a[2] = -quaternion_idx_0;
  a[5] = quaternion_idx_2;
  a[8] = 0.0;
  memset(&b_skew_r[0], 0, 9U * sizeof(double));
  for (i = 0; i < 3; i++) {
    Cnb_tmp = b_skew_r[3 * i];
    Cbs_tmp = 3 * i + 1;
    b_Cbs_tmp = 3 * i + 2;
    for (i1 = 0; i1 < 3; i1++) {
      quaternion_idx_3 = Cnb[i1 + 3 * i];
      Cnb_tmp += skew_r[3 * i1] * quaternion_idx_3;
      b_skew_r[Cbs_tmp] += skew_r[3 * i1 + 1] * quaternion_idx_3;
      b_skew_r[b_Cbs_tmp] += skew_r[3 * i1 + 2] * quaternion_idx_3;
    }
    b_skew_r[3 * i] = Cnb_tmp;
  }
  for (i = 0; i < 9; i++) {
    a[i] += b_skew_r[i];
  }
  /*  Đạo hàm theo delta_theta */
  for (i1 = 0; i1 < 3; i1++) {
    Cbs_tmp = 3 * (i1 + 6);
    H_dvl[Cbs_tmp] = 0.0;
    H_dvl[Cbs_tmp + 1] = 0.0;
    H_dvl[Cbs_tmp + 2] = 0.0;
    for (i = 0; i < 3; i++) {
      Cnb_tmp = a[i + 3 * i1];
      H_dvl[Cbs_tmp] += K[3 * i] * Cnb_tmp;
      H_dvl[Cbs_tmp + 1] += K[3 * i + 1] * Cnb_tmp;
      H_dvl[Cbs_tmp + 2] += K[3 * i + 2] * Cnb_tmp;
      H_dvl[i + 3 * (i1 + 12)] = 0.0;
    }
    Cbs_tmp = 3 * (i1 + 12);
    for (i = 0; i < 3; i++) {
      Cnb_tmp = skew_r[i + 3 * i1];
      H_dvl[Cbs_tmp] += K[3 * i] * Cnb_tmp;
      H_dvl[Cbs_tmp + 1] += K[3 * i + 1] * Cnb_tmp;
      H_dvl[Cbs_tmp + 2] += K[3 * i + 2] * Cnb_tmp;
    }
  }
  /*  Đạo hàm theo sai số bias con quay */
  f_Cnb_tmp = c_norm(velocity_at_dvl);
  if (f_Cnb_tmp != 0.0) {
    H_dvl[45] = 0.0;
    H_dvl[46] = 0.0;
    H_dvl[47] = 0.0;
    /*  Đạo hàm theo scale factor s */
    Cnb[0] = 0.0;
    Cnb[3] = -velocity_at_dvl[2];
    Cnb[6] = velocity_at_dvl[1];
    Cnb[1] = velocity_at_dvl[2];
    Cnb[4] = 0.0;
    Cnb[7] = -velocity_at_dvl[0];
    Cnb[2] = -velocity_at_dvl[1];
    Cnb[5] = velocity_at_dvl[0];
    Cnb[8] = 0.0;
    for (i = 0; i < 3; i++) {
      Cnb_tmp = velocity_at_dvl[i];
      H_dvl[45] += Cbs[3 * i] * Cnb_tmp;
      Cbs_tmp = 3 * (i + 16);
      H_dvl[46] += Cbs[3 * i + 1] * Cnb_tmp;
      H_dvl[47] += Cbs[3 * i + 2] * Cnb_tmp;
      Cnb_tmp = 0.0;
      quaternion_idx_3 = 0.0;
      theta = 0.0;
      for (i1 = 0; i1 < 3; i1++) {
        c_Cnb_tmp = Cnb[i1 + 3 * i];
        Cnb_tmp += K[3 * i1] * c_Cnb_tmp;
        quaternion_idx_3 += K[3 * i1 + 1] * c_Cnb_tmp;
        theta += K[3 * i1 + 2] * c_Cnb_tmp;
      }
      H_dvl[Cbs_tmp + 2] = theta;
      H_dvl[Cbs_tmp + 1] = quaternion_idx_3;
      H_dvl[Cbs_tmp] = Cnb_tmp;
    }
    /*  Đạo hàm theo 3 góc Boresight */
  }
  /*  7. Tính phương sai nhiễu đo thích nghi theo vận tốc */
  Cnb_tmp = cfg[12] + cfg[13] * f_Cnb_tmp;
  Cnb_tmp *= Cnb_tmp;
  for (i = 0; i < 9; i++) {
    R_dvl[i] = Cnb_tmp * (double)iv[i];
  }
  /*  Thí nghiệm E1: Bổ sung covariance do nhiễu trắng con quay truyền qua cánh
   * tay đòn */
  if (cfg[19] > 0.0) {
    Cnb_tmp = cfg[19] / sqrt(cfg[0]);
    theta = (state[16] + 1.0) * (state[16] + 1.0);
    c_Cnb_tmp = Cnb_tmp * Cnb_tmp;
    memset(&Cnb[0], 0, 9U * sizeof(double));
    for (i = 0; i < 3; i++) {
      Cnb_tmp = Cnb[3 * i];
      Cbs_tmp = 3 * i + 1;
      b_Cbs_tmp = 3 * i + 2;
      for (i1 = 0; i1 < 3; i1++) {
        quaternion_idx_3 = skew_r[i1 + 3 * i];
        Cnb_tmp += theta * Cbs[3 * i1] * quaternion_idx_3;
        Cnb[Cbs_tmp] += theta * Cbs[3 * i1 + 1] * quaternion_idx_3;
        Cnb[b_Cbs_tmp] += theta * Cbs[3 * i1 + 2] * quaternion_idx_3;
      }
      Cnb[3 * i] = Cnb_tmp;
    }
    memset(&a[0], 0, 9U * sizeof(double));
    for (i = 0; i < 3; i++) {
      Cnb_tmp = a[3 * i];
      Cbs_tmp = 3 * i + 1;
      b_Cbs_tmp = 3 * i + 2;
      for (i1 = 0; i1 < 3; i1++) {
        quaternion_idx_3 = c_Cnb_tmp * (double)iv[i1 + 3 * i];
        Cnb_tmp += Cnb[3 * i1] * quaternion_idx_3;
        a[Cbs_tmp] += Cnb[3 * i1 + 1] * quaternion_idx_3;
        a[b_Cbs_tmp] += Cnb[3 * i1 + 2] * quaternion_idx_3;
      }
      a[3 * i] = Cnb_tmp;
    }
    memset(&Cnb[0], 0, 9U * sizeof(double));
    for (i = 0; i < 3; i++) {
      Cnb_tmp = Cnb[3 * i];
      Cbs_tmp = 3 * i + 1;
      b_Cbs_tmp = 3 * i + 2;
      for (i1 = 0; i1 < 3; i1++) {
        quaternion_idx_3 = skew_r[i + 3 * i1];
        Cnb_tmp += a[3 * i1] * quaternion_idx_3;
        Cnb[Cbs_tmp] += a[3 * i1 + 1] * quaternion_idx_3;
        Cnb[b_Cbs_tmp] += a[3 * i1 + 2] * quaternion_idx_3;
      }
      Cnb[3 * i] = Cnb_tmp;
    }
    for (i = 0; i < 3; i++) {
      Cnb_tmp = Cnb[i];
      quaternion_idx_3 = Cnb[i + 3];
      theta = Cnb[i + 6];
      for (i1 = 0; i1 < 3; i1++) {
        Cbs_tmp = i + 3 * i1;
        R_dvl[Cbs_tmp] += (Cnb_tmp * Cbs[i1] + quaternion_idx_3 * Cbs[i1 + 3]) +
                          theta * Cbs[i1 + 6];
      }
    }
  }
}

/*
 * File trailer for esekf19_dvl_model.c
 *
 * [EOF]
 */
