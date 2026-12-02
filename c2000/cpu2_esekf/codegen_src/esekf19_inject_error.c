/*
 * File: esekf19_inject_error.c
 *
 * MATLAB Coder version            : 25.2
 * C/C++ source code generated on  : 01-Dec-2026 15:47:55
 */

/* Include Files */
#include "esekf19_inject_error.h"
#include "eye.h"
#include "norm.h"
#include <math.h>
#include <string.h>

/* Function Definitions */
/*
 * ESEKF19_INJECT_ERROR Bơm vector sai số ước lượng vào trạng thái danh định và
 * đặt lại covariance. Hàm phụ trợ dùng chung cho cả bộ lọc production
 * (esekf19_step) và các script kiểm thử.
 *
 *    Đầu vào:
 *        delta_state - Vector sai số ước lượng Kalman 19 chiều (19x1)
 *        covariance  - Ma trận hiệp phương sai sai số P (19x19)
 *        position    - Vị trí danh định NED (3x1)
 *        velocity    - Vận tốc danh định NED (3x1)
 *        quaternion  - Quaternion tư thế danh định [w; x; y; z] (4x1)
 *        accel_bias  - Bias gia tốc kế (3x1)
 *        gyro_bias   - Bias con quay (3x1)
 *        scale       - Hệ số tỉ lệ DVL s (1x1)
 *        boresight   - 3 góc lệch Boresight DVL (3x1)
 *
 *    Đầu ra:
 *        Các biến trạng thái và covariance sau khi đã được cập nhật, cùng ma
 * trận reset G (19x19).
 *
 * Arguments    : const double delta_state[19]
 *                double covariance[361]
 *                double position[3]
 *                double velocity[3]
 *                double quaternion[4]
 *                double accel_bias[3]
 *                double gyro_bias[3]
 *                double *scale
 *                double boresight[3]
 * Return Type  : void
 */
void esekf19_inject_error(const double delta_state[19], double covariance[361],
                          double position[3], double velocity[3],
                          double quaternion[4], double accel_bias[3],
                          double gyro_bias[3], double *scale,
                          double boresight[3])
{
  double dv[361];
  double b_G_th[57];
  double G_bs[9];
  double G_th[9];
  double K[9];
  double b_K[9];
  double delta_quaternion[4];
  double phi[3];
  double a;
  double b_delta_quaternion_tmp;
  double b_quaternion;
  double b_theta;
  double c_delta_quaternion_tmp;
  double delta_quaternion_tmp;
  double theta;
  int G_bs_tmp;
  int b_G_bs_tmp;
  int i;
  int i1;
  int i2;
  /*  1. Ép cột tuyệt đối cho delta_state (19x1) để tránh MATLAB Coder suy diễn
   * nhầm kích thước */
  /*  2. Nhân quaternion danh định với quaternion vi phân delta_theta */
  delta_quaternion[0] = 1.0;
  position[0] += delta_state[0];
  velocity[0] += delta_state[3];
  delta_quaternion_tmp = 0.5 * delta_state[6];
  delta_quaternion[1] = delta_quaternion_tmp;
  position[1] += delta_state[1];
  velocity[1] += delta_state[4];
  b_delta_quaternion_tmp = 0.5 * delta_state[7];
  delta_quaternion[2] = b_delta_quaternion_tmp;
  position[2] += delta_state[2];
  velocity[2] += delta_state[5];
  c_delta_quaternion_tmp = 0.5 * delta_state[8];
  delta_quaternion[3] = c_delta_quaternion_tmp;
  theta = b_norm(delta_quaternion);
  delta_quaternion[0] = 1.0 / theta;
  delta_quaternion[1] = delta_quaternion_tmp / theta;
  delta_quaternion[2] = b_delta_quaternion_tmp / theta;
  delta_quaternion[3] = c_delta_quaternion_tmp / theta;
  theta = quaternion[0];
  b_theta = quaternion[1];
  b_quaternion = quaternion[2];
  quaternion[0] = ((quaternion[0] * delta_quaternion[0] -
                    quaternion[1] * delta_quaternion[1]) -
                   quaternion[2] * delta_quaternion[2]) -
                  quaternion[3] * delta_quaternion[3];
  quaternion[1] =
      ((theta * delta_quaternion[1] + delta_quaternion[0] * quaternion[1]) +
       quaternion[2] * delta_quaternion[3]) -
      delta_quaternion[2] * quaternion[3];
  quaternion[2] =
      ((theta * delta_quaternion[2] - b_theta * delta_quaternion[3]) +
       delta_quaternion[0] * quaternion[2]) +
      delta_quaternion[1] * quaternion[3];
  quaternion[3] =
      ((theta * delta_quaternion[3] + b_theta * delta_quaternion[2]) -
       delta_quaternion[1] * b_quaternion) +
      delta_quaternion[0] * quaternion[3];
  b_theta = b_norm(quaternion);
  quaternion[0] /= b_theta;
  quaternion[1] /= b_theta;
  quaternion[2] /= b_theta;
  quaternion[3] /= b_theta;
  /*  3. Cộng bù bias cảm biến và scale factor */
  *scale += delta_state[15];
  /*  4. Cập nhật Boresight chuẩn trên nhóm Lie SO(3): Cbs_new = Cbs_old *
   * exp(-[delta_bs]x) */
  accel_bias[0] += delta_state[9];
  gyro_bias[0] += delta_state[12];
  phi[0] = -boresight[0];
  accel_bias[1] += delta_state[10];
  gyro_bias[1] += delta_state[13];
  phi[1] = -boresight[1];
  accel_bias[2] += delta_state[11];
  gyro_bias[2] += delta_state[14];
  phi[2] = -boresight[2];
  /*  Các hàm phụ trợ cục bộ */
  theta = c_norm(phi);
  K[0] = 0.0;
  K[3] = -phi[2];
  K[6] = phi[1];
  K[1] = phi[2];
  K[4] = 0.0;
  K[7] = -phi[0];
  K[2] = -phi[1];
  K[5] = phi[0];
  K[8] = 0.0;
  if (theta > 1.0E-8) {
    a = sin(theta) / theta;
    theta = (1.0 - cos(theta)) / (theta * theta);
    eye(G_th);
    memset(&G_bs[0], 0, 9U * sizeof(double));
    for (i = 0; i < 3; i++) {
      b_theta = G_bs[3 * i];
      G_bs_tmp = 3 * i + 1;
      b_G_bs_tmp = 3 * i + 2;
      for (i1 = 0; i1 < 3; i1++) {
        b_quaternion = K[i1 + 3 * i];
        b_theta += K[3 * i1] * b_quaternion;
        G_bs[G_bs_tmp] += K[3 * i1 + 1] * b_quaternion;
        G_bs[b_G_bs_tmp] += K[3 * i1 + 2] * b_quaternion;
      }
      G_bs[3 * i] = b_theta;
    }
    for (i = 0; i < 9; i++) {
      G_bs[i] = (G_th[i] + a * K[i]) + theta * G_bs[i];
    }
  } else {
    eye(G_th);
    memset(&G_bs[0], 0, 9U * sizeof(double));
    for (i = 0; i < 3; i++) {
      theta = G_bs[3 * i];
      G_bs_tmp = 3 * i + 1;
      b_G_bs_tmp = 3 * i + 2;
      for (i1 = 0; i1 < 3; i1++) {
        b_theta = K[i1 + 3 * i];
        theta += K[3 * i1] * b_theta;
        G_bs[G_bs_tmp] += K[3 * i1 + 1] * b_theta;
        G_bs[b_G_bs_tmp] += K[3 * i1 + 2] * b_theta;
      }
      G_bs[3 * i] = theta;
    }
    for (i = 0; i < 9; i++) {
      G_bs[i] = (G_th[i] + K[i]) + 0.5 * G_bs[i];
    }
  }
  phi[0] = -delta_state[16];
  phi[1] = -delta_state[17];
  phi[2] = -delta_state[18];
  /*  Các hàm phụ trợ cục bộ */
  b_theta = c_norm(phi);
  K[0] = 0.0;
  K[3] = delta_state[18];
  K[6] = -delta_state[17];
  K[1] = -delta_state[18];
  K[4] = 0.0;
  K[7] = delta_state[16];
  K[2] = delta_state[17];
  K[5] = -delta_state[16];
  K[8] = 0.0;
  if (b_theta > 1.0E-8) {
    a = sin(b_theta) / b_theta;
    theta = (1.0 - cos(b_theta)) / (b_theta * b_theta);
    eye(G_th);
    memset(&b_K[0], 0, 9U * sizeof(double));
    for (i = 0; i < 3; i++) {
      b_theta = b_K[3 * i];
      G_bs_tmp = 3 * i + 1;
      b_G_bs_tmp = 3 * i + 2;
      for (i1 = 0; i1 < 3; i1++) {
        b_quaternion = K[i1 + 3 * i];
        b_theta += K[3 * i1] * b_quaternion;
        b_K[G_bs_tmp] += K[3 * i1 + 1] * b_quaternion;
        b_K[b_G_bs_tmp] += K[3 * i1 + 2] * b_quaternion;
      }
      b_K[3 * i] = b_theta;
    }
    for (i = 0; i < 9; i++) {
      G_th[i] = (G_th[i] + a * K[i]) + theta * b_K[i];
    }
  } else {
    eye(G_th);
    memset(&b_K[0], 0, 9U * sizeof(double));
    for (i = 0; i < 3; i++) {
      theta = b_K[3 * i];
      G_bs_tmp = 3 * i + 1;
      b_G_bs_tmp = 3 * i + 2;
      for (i1 = 0; i1 < 3; i1++) {
        b_theta = K[i1 + 3 * i];
        theta += K[3 * i1] * b_theta;
        b_K[G_bs_tmp] += K[3 * i1 + 1] * b_theta;
        b_K[b_G_bs_tmp] += K[3 * i1 + 2] * b_theta;
      }
      b_K[3 * i] = theta;
    }
    for (i = 0; i < 9; i++) {
      G_th[i] = (G_th[i] + K[i]) + 0.5 * b_K[i];
    }
  }
  memset(&K[0], 0, 9U * sizeof(double));
  for (i = 0; i < 3; i++) {
    theta = K[3 * i];
    G_bs_tmp = 3 * i + 1;
    b_G_bs_tmp = 3 * i + 2;
    for (i1 = 0; i1 < 3; i1++) {
      b_theta = G_th[i1 + 3 * i];
      theta += G_bs[3 * i1] * b_theta;
      K[G_bs_tmp] += G_bs[3 * i1 + 1] * b_theta;
      K[b_G_bs_tmp] += G_bs[3 * i1 + 2] * b_theta;
    }
    K[3 * i] = theta;
  }
  theta = acos(fmax(fmin(0.5 * (((K[0] + K[4]) + K[8]) - 1.0), 1.0), -1.0));
  if (theta > 1.0E-8) {
    b_theta = theta / (2.0 * sin(theta));
    boresight[0] = b_theta * (K[5] - K[7]);
    boresight[1] = b_theta * (K[6] - K[2]);
    boresight[2] = b_theta * (K[1] - K[3]);
  } else {
    boresight[0] = 0.5 * (K[5] - K[7]);
    boresight[1] = 0.5 * (K[6] - K[2]);
    boresight[2] = 0.5 * (K[1] - K[3]);
  }
  /*  5. Ma trận Jacobian đặt lại hiệp phương sai sai số G (19x19) */
  /*  Tối ưu hóa nhân khối thưa 3x3 cho DSP C2000 (G = I_19 ngoại trừ khối 7:9
   * và 17:19): */
  /*  Bảo toàn kết quả toán học 100% của G * covariance * G' nhưng giảm 95% phép
   * nhân với số 0 */
  eye(K);
  boresight[0] = -boresight[0];
  G_th[0] = K[0];
  G_th[1] = K[1] - c_delta_quaternion_tmp;
  G_th[2] = K[2] - 0.5 * -delta_state[7];
  boresight[1] = -boresight[1];
  G_th[3] = K[3] - 0.5 * -delta_state[8];
  G_th[4] = K[4];
  G_th[5] = K[5] - delta_quaternion_tmp;
  boresight[2] = -boresight[2];
  G_th[6] = K[6] - b_delta_quaternion_tmp;
  G_th[7] = K[7] - 0.5 * -delta_state[6];
  G_th[8] = K[8];
  /*  Đặt lại tư thế UUV */
  G_bs[0] = K[0];
  G_bs[1] = 0.5 * delta_state[18] + K[1];
  G_bs[2] = 0.5 * -delta_state[17] + K[2];
  G_bs[3] = K[3] + 0.5 * -delta_state[18];
  G_bs[4] = K[4];
  G_bs[5] = 0.5 * delta_state[16] + K[5];
  G_bs[6] = K[6] + 0.5 * delta_state[17];
  G_bs[7] = 0.5 * -delta_state[16] + K[7];
  G_bs[8] = K[8];
  /*  Đặt lại Boresight DVL (DẤU CỘNG) */
  memset(&b_G_th[0], 0, 57U * sizeof(double));
  for (i = 0; i < 19; i++) {
    theta = b_G_th[3 * i];
    G_bs_tmp = 3 * i + 1;
    b_G_bs_tmp = 3 * i + 2;
    for (i1 = 0; i1 < 3; i1++) {
      b_theta = covariance[(i1 + 19 * i) + 6];
      theta += G_th[3 * i1] * b_theta;
      b_G_th[G_bs_tmp] += G_th[3 * i1 + 1] * b_theta;
      b_G_th[b_G_bs_tmp] += G_th[3 * i1 + 2] * b_theta;
    }
    b_G_th[3 * i] = theta;
    covariance[19 * i + 6] = theta;
    covariance[19 * i + 7] = b_G_th[3 * i + 1];
    covariance[19 * i + 8] = b_G_th[3 * i + 2];
  }
  memset(&b_G_th[0], 0, 57U * sizeof(double));
  for (i = 0; i < 19; i++) {
    theta = b_G_th[3 * i];
    G_bs_tmp = 3 * i + 1;
    b_G_bs_tmp = 3 * i + 2;
    for (i1 = 0; i1 < 3; i1++) {
      b_theta = covariance[(i1 + 19 * i) + 16];
      theta += G_bs[3 * i1] * b_theta;
      b_G_th[G_bs_tmp] += G_bs[3 * i1 + 1] * b_theta;
      b_G_th[b_G_bs_tmp] += G_bs[3 * i1 + 2] * b_theta;
    }
    b_G_th[3 * i] = theta;
    covariance[19 * i + 16] = theta;
    covariance[19 * i + 17] = b_G_th[3 * i + 1];
    covariance[19 * i + 18] = b_G_th[3 * i + 2];
  }
  memset(&b_G_th[0], 0, 57U * sizeof(double));
  for (i = 0; i < 3; i++) {
    for (i1 = 0; i1 < 3; i1++) {
      theta = G_th[i + 3 * i1];
      for (i2 = 0; i2 < 19; i2++) {
        G_bs_tmp = i2 + 19 * i;
        b_G_th[G_bs_tmp] += covariance[i2 + 19 * (i1 + 6)] * theta;
      }
    }
  }
  memcpy(&covariance[114], &b_G_th[0], 57U * sizeof(double));
  memset(&b_G_th[0], 0, 57U * sizeof(double));
  for (i = 0; i < 3; i++) {
    for (i1 = 0; i1 < 3; i1++) {
      theta = G_bs[i + 3 * i1];
      for (i2 = 0; i2 < 19; i2++) {
        G_bs_tmp = i2 + 19 * i;
        b_G_th[G_bs_tmp] += covariance[i2 + 19 * (i1 + 16)] * theta;
      }
    }
  }
  memcpy(&covariance[304], &b_G_th[0], 57U * sizeof(double));
  for (i = 0; i < 19; i++) {
    for (i1 = 0; i1 < 19; i1++) {
      G_bs_tmp = i1 + 19 * i;
      dv[G_bs_tmp] = 0.5 * (covariance[G_bs_tmp] + covariance[i + 19 * i1]);
    }
  }
  memcpy(&covariance[0], &dv[0], 361U * sizeof(double));
  /*  Giữ tính đối xứng */
}

/*
 * File trailer for esekf19_inject_error.c
 *
 * [EOF]
 */
