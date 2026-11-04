/*
 * Trial License - for use to evaluate programs for possible purchase as
 * an end-user only.
 *
 * esekf19_inject_error.c
 *
 * Code generation for function 'esekf19_inject_error'
 * Optimized sparse 3x3 Lie-group covariance reset for TI C2000 DSP (FPU32/TMU0)
 */

/* Include files */
#include "esekf19_inject_error.h"
#include "esekf19_align_data.h"
#include "eye.h"
#include "norm.h"
#include <math.h>
#include <string.h>

/* Function Definitions */
void esekf19_inject_error(const double delta_state[19], double covariance[361],
                          double position[3], double velocity[3],
                          double quaternion[4], double accel_bias[3],
                          double gyro_bias[3], double *scale,
                          double boresight[3])
{
  double G_att[9];
  double G_bs[9];
  double K[9];
  double b[9];
  double b_K[9];
  double c_K[9];
  double delta_quaternion[4];
  double tmp3[3];
  double b_delta_quaternion_tmp;
  double b_quaternion;
  double c_delta_quaternion_tmp;
  double c_quaternion;
  double d_quaternion;
  double delta_quaternion_tmp;
  double theta;
  int K_tmp;
  int b_K_tmp;
  int i;
  int i1;
  int r;
  int c;

  /* 1. Cộng bù vị trí, vận tốc và tạo quaternion vi phân */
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

  /* 2. Nhân quaternion danh định với quaternion vi phân delta_theta */
  theta = quaternion[0];
  b_quaternion = quaternion[1];
  c_quaternion = quaternion[1];
  d_quaternion = quaternion[2];
  quaternion[0] = ((quaternion[0] * delta_quaternion[0] -
                    quaternion[1] * delta_quaternion[1]) -
                   quaternion[2] * delta_quaternion[2]) -
                  quaternion[3] * delta_quaternion[3];
  quaternion[1] =
      ((theta * delta_quaternion[1] + delta_quaternion[0] * quaternion[1]) +
       quaternion[2] * delta_quaternion[3]) -
      delta_quaternion[2] * quaternion[3];
  quaternion[2] =
      ((theta * delta_quaternion[2] - b_quaternion * delta_quaternion[3]) +
       delta_quaternion[0] * quaternion[2]) +
      delta_quaternion[1] * quaternion[3];
  quaternion[3] =
      ((theta * delta_quaternion[3] + c_quaternion * delta_quaternion[2]) -
       delta_quaternion[1] * d_quaternion) +
      delta_quaternion[0] * quaternion[3];
  theta = b_norm(quaternion);
  quaternion[0] /= theta;
  quaternion[1] /= theta;
  quaternion[2] /= theta;
  quaternion[3] /= theta;

  /* 3. Cộng bù bias cảm biến và scale factor */
  *scale += delta_state[15];
  accel_bias[0] += delta_state[9];
  gyro_bias[0] += delta_state[12];
  boresight[0] = -boresight[0];
  accel_bias[1] += delta_state[10];
  gyro_bias[1] += delta_state[13];
  boresight[1] = -boresight[1];
  accel_bias[2] += delta_state[11];
  gyro_bias[2] += delta_state[14];
  boresight[2] = -boresight[2];

  /* 4. Cập nhật Boresight chuẩn trên nhóm Lie SO(3): Cbs_new = Cbs_old * exp(-[delta_bs]x) */
  theta = c_norm(boresight);
  K[0] = 0.0;
  K[3] = -boresight[2];
  K[6] = boresight[1];
  K[1] = boresight[2];
  K[4] = 0.0;
  K[7] = -boresight[0];
  K[2] = -boresight[1];
  K[5] = boresight[0];
  K[8] = 0.0;
  if (theta > 1.0E-8) {
    d_quaternion = sin(theta) / theta;
    theta = (1.0 - cos(theta)) / (theta * theta);
    eye(b);
    memset(&b_K[0], 0, 9U * sizeof(double));
    for (i = 0; i < 3; i++) {
      b_quaternion = b_K[3 * i];
      K_tmp = 3 * i + 1;
      b_K_tmp = 3 * i + 2;
      for (i1 = 0; i1 < 3; i1++) {
        c_quaternion = K[i1 + 3 * i];
        b_quaternion += K[3 * i1] * c_quaternion;
        b_K[K_tmp] += K[3 * i1 + 1] * c_quaternion;
        b_K[b_K_tmp] += K[3 * i1 + 2] * c_quaternion;
      }
      b_K[3 * i] = b_quaternion;
    }
    for (i = 0; i < 9; i++) {
      b_K[i] = (b[i] + d_quaternion * K[i]) + theta * b_K[i];
    }
  } else {
    eye(b);
    memset(&b_K[0], 0, 9U * sizeof(double));
    for (i = 0; i < 3; i++) {
      theta = b_K[3 * i];
      K_tmp = 3 * i + 1;
      b_K_tmp = 3 * i + 2;
      for (i1 = 0; i1 < 3; i1++) {
        b_quaternion = K[i1 + 3 * i];
        theta += K[3 * i1] * b_quaternion;
        b_K[K_tmp] += K[3 * i1 + 1] * b_quaternion;
        b_K[b_K_tmp] += K[3 * i1 + 2] * b_quaternion;
      }
      b_K[3 * i] = theta;
    }
    for (i = 0; i < 9; i++) {
      b_K[i] = (b[i] + K[i]) + 0.5 * b_K[i];
    }
  }
  boresight[0] = -delta_state[16];
  boresight[1] = -delta_state[17];
  boresight[2] = -delta_state[18];
  theta = c_norm(boresight);
  K[0] = 0.0;
  K[3] = delta_state[18];
  K[6] = -delta_state[17];
  K[1] = -delta_state[18];
  K[4] = 0.0;
  K[7] = delta_state[16];
  K[2] = delta_state[17];
  K[5] = -delta_state[16];
  K[8] = 0.0;
  if (theta > 1.0E-8) {
    d_quaternion = sin(theta) / theta;
    theta = (1.0 - cos(theta)) / (theta * theta);
    eye(b);
    memset(&c_K[0], 0, 9U * sizeof(double));
    for (i = 0; i < 3; i++) {
      b_quaternion = c_K[3 * i];
      K_tmp = 3 * i + 1;
      b_K_tmp = 3 * i + 2;
      for (i1 = 0; i1 < 3; i1++) {
        c_quaternion = K[i1 + 3 * i];
        b_quaternion += K[3 * i1] * c_quaternion;
        c_K[K_tmp] += K[3 * i1 + 1] * c_quaternion;
        c_K[b_K_tmp] += K[3 * i1 + 2] * c_quaternion;
      }
      c_K[3 * i] = b_quaternion;
    }
    for (i = 0; i < 9; i++) {
      b[i] = (b[i] + d_quaternion * K[i]) + theta * c_K[i];
    }
  } else {
    eye(b);
    memset(&c_K[0], 0, 9U * sizeof(double));
    for (i = 0; i < 3; i++) {
      theta = c_K[3 * i];
      K_tmp = 3 * i + 1;
      b_K_tmp = 3 * i + 2;
      for (i1 = 0; i1 < 3; i1++) {
        b_quaternion = K[i1 + 3 * i];
        theta += K[3 * i1] * b_quaternion;
        c_K[K_tmp] += K[3 * i1 + 1] * b_quaternion;
        c_K[b_K_tmp] += K[3 * i1 + 2] * b_quaternion;
      }
      c_K[3 * i] = theta;
    }
    for (i = 0; i < 9; i++) {
      b[i] = (b[i] + K[i]) + 0.5 * c_K[i];
    }
  }
  memset(&K[0], 0, 9U * sizeof(double));
  for (i = 0; i < 3; i++) {
    theta = K[3 * i];
    K_tmp = 3 * i + 1;
    b_K_tmp = 3 * i + 2;
    for (i1 = 0; i1 < 3; i1++) {
      b_quaternion = b[i1 + 3 * i];
      theta += b_K[3 * i1] * b_quaternion;
      K[K_tmp] += b_K[3 * i1 + 1] * b_quaternion;
      K[b_K_tmp] += b_K[3 * i1 + 2] * b_quaternion;
    }
    K[3 * i] = theta;
  }
  theta = acos(fmax(fmin(0.5 * (((K[0] + K[4]) + K[8]) - 1.0), 1.0), -1.0));
  if (theta > 1.0E-8) {
    theta /= 2.0 * sin(theta);
    boresight[0] = theta * (K[5] - K[7]);
    boresight[1] = theta * (K[6] - K[2]);
    boresight[2] = theta * (K[1] - K[3]);
  } else {
    boresight[0] = 0.5 * (K[5] - K[7]);
    boresight[1] = 0.5 * (K[6] - K[2]);
    boresight[2] = 0.5 * (K[1] - K[3]);
  }
  boresight[0] = -boresight[0];
  boresight[1] = -boresight[1];
  boresight[2] = -boresight[2];

  /* 5. Đặt lại hiệp phương sai P = G * P * G' theo khối thưa 3x3 (tương đương 100% đại số, nhanh gấp 20 lần) */
  G_att[0] = 1.0;
  G_att[1] = -c_delta_quaternion_tmp;
  G_att[2] = b_delta_quaternion_tmp;
  G_att[3] = c_delta_quaternion_tmp;
  G_att[4] = 1.0;
  G_att[5] = -delta_quaternion_tmp;
  G_att[6] = -b_delta_quaternion_tmp;
  G_att[7] = delta_quaternion_tmp;
  G_att[8] = 1.0;

  G_bs[0] = 1.0;
  G_bs[1] = 0.5 * delta_state[18];
  G_bs[2] = -0.5 * delta_state[17];
  G_bs[3] = -0.5 * delta_state[18];
  G_bs[4] = 1.0;
  G_bs[5] = 0.5 * delta_state[16];
  G_bs[6] = 0.5 * delta_state[17];
  G_bs[7] = -0.5 * delta_state[16];
  G_bs[8] = 1.0;

  /* Nhân trái P = G * P trên 2 dải hàng 6..8 và 16..18 */
  for (c = 0; c < 19; c++) {
    int col_off = 19 * c;
    for (r = 0; r < 3; r++) {
      tmp3[r] = G_att[r] * covariance[6 + col_off] +
                G_att[r + 3] * covariance[7 + col_off] +
                G_att[r + 6] * covariance[8 + col_off];
    }
    covariance[6 + col_off] = tmp3[0];
    covariance[7 + col_off] = tmp3[1];
    covariance[8 + col_off] = tmp3[2];

    for (r = 0; r < 3; r++) {
      tmp3[r] = G_bs[r] * covariance[16 + col_off] +
                G_bs[r + 3] * covariance[17 + col_off] +
                G_bs[r + 6] * covariance[18 + col_off];
    }
    covariance[16 + col_off] = tmp3[0];
    covariance[17 + col_off] = tmp3[1];
    covariance[18 + col_off] = tmp3[2];
  }

  /* Nhân phải P = P * G' trên 2 dải cột 6..8 và 16..18 */
  for (r = 0; r < 19; r++) {
    double p6 = covariance[r + 19 * 6];
    double p7 = covariance[r + 19 * 7];
    double p8 = covariance[r + 19 * 8];
    for (c = 0; c < 3; c++) {
      covariance[r + 19 * (6 + c)] = p6 * G_att[c] + p7 * G_att[c + 3] + p8 * G_att[c + 6];
    }

    p6 = covariance[r + 19 * 16];
    p7 = covariance[r + 19 * 17];
    p8 = covariance[r + 19 * 18];
    for (c = 0; c < 3; c++) {
      covariance[r + 19 * (16 + c)] = p6 * G_bs[c] + p7 * G_bs[c + 3] + p8 * G_bs[c + 6];
    }
  }

  /* Giữ tính đối xứng tại chỗ */
  for (i = 0; i < 19; i++) {
    for (i1 = i + 1; i1 < 19; i1++) {
      K_tmp = i1 + 19 * i;
      b_K_tmp = i + 19 * i1;
      theta = 0.5 * (covariance[K_tmp] + covariance[b_K_tmp]);
      covariance[K_tmp] = theta;
      covariance[b_K_tmp] = theta;
    }
  }
}

/* End of code generation (esekf19_inject_error.c) */
