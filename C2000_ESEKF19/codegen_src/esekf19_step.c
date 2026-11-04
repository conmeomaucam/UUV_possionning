/*
 * Trial License - for use to evaluate programs for possible purchase as
 * an end-user only.
 *
 * esekf19_step.c
 *
 * Code generation for function 'esekf19_step'
 * Optimized block-sparse propagation & low-rank Joseph updates for TI C2000 DSP
 */

/* Include files */
#include "esekf19_step.h"
#include "diag.h"
#include "esekf19_align_data.h"
#include "esekf19_dvl_model.h"
#include "esekf19_inject_error.h"
#include "eye.h"
#include "mldivide.h"
#include "mrdivide_helper.h"
#include "norm.h"
#include <math.h>
#include <string.h>

/* Static work buffers in RAMGS (avoids stack pressure on C28x lower 64K) */
static double s_F_mat[361];
static double s_A_mat[361];

/* Function Declarations */
static double update_depth(double covariance[361], const double H[19],
                           double residual, double variance,
                           double delta_state[19], double *nis);

/* Function Definitions */
static double update_depth(double covariance[361], const double H[19],
                           double residual, double variance,
                           double delta_state[19], double *nis)
{
  double HP[19];
  double K[19];
  double v_j[19];
  double S_mat;
  double accepted;
  double b_H;
  int b_i;
  int i;

  /* UPDATE_DEPTH Cập nhật Kalman vô hướng 1 bậc tự do (Độ sâu / Từ kế) - Joseph hạng thấp */
  b_H = 0.0;
  for (i = 0; i < 19; i++) {
    delta_state[i] = 0.0;
    S_mat = 0.0;
    for (b_i = 0; b_i < 19; b_i++) {
      S_mat += H[b_i] * covariance[b_i + 19 * i];
    }
    HP[i] = S_mat;
    b_H += S_mat * H[i];
  }
  S_mat = b_H + variance;
  if (S_mat <= 0.0) {
    accepted = 0.0;
    *nis = 0.0;
  } else {
    boolean_T b;
    *nis = residual * residual / S_mat;
    b = (*nis <= 6.63);
    accepted = b;
    if (b) {
      for (i = 0; i < 19; i++) {
        b_H = 0.0;
        for (b_i = 0; b_i < 19; b_i++) {
          b_H += covariance[i + 19 * b_i] * H[b_i];
        }
        b_H /= S_mat;
        K[i] = b_H;
        delta_state[i] = b_H * residual;
      }

      /* 1. s_A_mat = P - K * HP (19x19) */
      for (i = 0; i < 19; i++) {
        double hp_i = HP[i];
        int col_off = 19 * i;
        for (b_i = 0; b_i < 19; b_i++) {
          s_A_mat[b_i + col_off] = covariance[b_i + col_off] - K[b_i] * hp_i;
        }
      }

      /* 2. v_j = s_A_mat * H' (19x1) */
      for (b_i = 0; b_i < 19; b_i++) {
        b_H = 0.0;
        for (i = 0; i < 19; i++) {
          b_H += s_A_mat[b_i + 19 * i] * H[i];
        }
        v_j[b_i] = b_H;
      }

      /* 3. P = s_A_mat - v_j * K' + (K * variance) * K' */
      for (i = 0; i < 19; i++) {
        double k_i = K[i];
        double r_ki = variance * k_i;
        int col_off = 19 * i;
        for (b_i = 0; b_i < 19; b_i++) {
          covariance[b_i + col_off] =
              (s_A_mat[b_i + col_off] - v_j[b_i] * k_i) + K[b_i] * r_ki;
        }
      }

      /* 4. Đối xứng hóa tại chỗ */
      for (i = 0; i < 19; i++) {
        for (b_i = i + 1; b_i < 19; b_i++) {
          int idx1 = b_i + 19 * i;
          int idx2 = i + 19 * b_i;
          b_H = 0.5 * (covariance[idx1] + covariance[idx2]);
          covariance[idx1] = b_H;
          covariance[idx2] = b_H;
        }
      }
    }
  }
  return accepted;
}

void esekf19_step(double state[20], double covariance[361],
                  double process_noise[361], const double gyro_meas[3],
                  const double accel_meas[3], const double gnss_meas[7],
                  double depth_meas, const double dvl_meas[3],
                  const double measurement_flags[4], const double cfg[23],
                  const double mag_meas[3], double update_status[4],
                  double nis[4])
{
  static const double dv1[19] = {0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0,
                                 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
                                 0.0, 0.0, 0.0, 0.0, 0.0};
  static const signed char b_iv[114] = {
      1, 0, 0, 0, 0, 0, 0, 1, 0, 0, 0, 0, 0, 0, 1, 0, 0, 0, 0, 0, 0, 1, 0,
      0, 0, 0, 0, 0, 1, 0, 0, 0, 0, 0, 0, 1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
      0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
      0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
      0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0};
  static const signed char b_iv1[114] = {
      1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1, 0, 0,
      0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1, 0, 0, 0, 0, 0,
      0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1, 0, 0, 0, 0, 0, 0, 0, 0,
      0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
      0, 0, 0, 0, 0, 0, 0, 0, 1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0};
  static const signed char a[9] = {-1, 0, 0, 0, -1, 0, 0, 0, -1};
  double H_gnss7[133];
  double b_K[133];
  double y_tmp[133];
  double K[114];
  double d_K[114];
  double b_H_dvl[57];
  double delta_gnss[19];
  double Cbn[9];
  double b_Cbn[9];
  double c_Cbn[9];
  double dv[9];
  double residual[6];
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
  double cosp;
  double cp;
  double delta_quaternion_idx_0;
  double delta_quaternion_idx_1;
  double delta_quaternion_idx_2;
  double delta_quaternion_idx_3;
  double phi_acc;
  double scale;
  double sp;
  double sr;
  int F_tmp;
  int accepted;
  int b_Cbn_tmp;
  int b_i;
  int c_i;
  int i;
  boolean_T guard1;
  boolean_T is_submerged;
  boolean_T lock_calib;

  scale = state[16];
  gyro_bias[0] = state[13];
  boresight[0] = state[17];
  gyro_bias[1] = state[14];
  boresight[1] = state[18];
  gyro_bias[2] = state[15];
  boresight[2] = state[19];

  /* 2. TẦNG DỰ ĐOÁN ĐỘNG HỌC QUÁN TÍNH INS (100 Hz) */
  angle_norm = b_norm(&state[6]);
  quaternion[0] = state[6] / angle_norm;
  quaternion[1] = state[7] / angle_norm;
  quaternion[2] = state[8] / angle_norm;
  quaternion[3] = state[9] / angle_norm;
  cosp = quaternion[3] * quaternion[3];
  cp = quaternion[2] * quaternion[2];
  Cbn[0] = 1.0 - 2.0 * (cp + cosp);
  angle_norm = quaternion[1] * quaternion[2];
  sp = quaternion[0] * quaternion[3];
  Cbn[3] = 2.0 * (angle_norm - sp);
  sr = quaternion[1] * quaternion[3];
  Cbn_tmp = quaternion[0] * quaternion[2];
  Cbn[6] = 2.0 * (sr + Cbn_tmp);
  Cbn[1] = 2.0 * (angle_norm + sp);
  sp = quaternion[1] * quaternion[1];
  Cbn[4] = 1.0 - 2.0 * (sp + cosp);
  angle_norm = quaternion[2] * quaternion[3];
  phi_acc = quaternion[0] * quaternion[1];
  Cbn[7] = 2.0 * (angle_norm - phi_acc);
  Cbn[2] = 2.0 * (sr - Cbn_tmp);
  Cbn[5] = 2.0 * (angle_norm + phi_acc);
  Cbn[8] = 1.0 - 2.0 * (sp + cp);

  angle_norm = cfg[5] + cfg[8];
  w_en_ned[0] = state[4] / angle_norm;
  w_en_ned[1] = -state[3] / (cfg[6] + cfg[8]);
  w_en_ned[2] = -state[4] * cfg[7] / angle_norm;

  accel_corrected[0] = accel_meas[0] - state[10];
  accel_corrected[1] = accel_meas[1] - state[11];
  accel_corrected[2] = accel_meas[2] - state[12];
  angle_norm = w_en_ned[0] + cfg[2];
  sp = w_en_ned[1] + cfg[3];
  phi_acc = w_en_ned[2] + cfg[4];
  for (i = 0; i < 3; i++) {
    w_nb_body[i] = (gyro_meas[i] - state[i + 13]) -
                   ((Cbn[3 * i] * angle_norm + Cbn[3 * i + 1] * sp) +
                    Cbn[3 * i + 2] * phi_acc);
  }

  memset(&b_cfg[0], 0, 3U * sizeof(double));
  angle_norm = b_cfg[0];
  sp = b_cfg[1];
  phi_acc = b_cfg[2];
  for (i = 0; i < 3; i++) {
    cosp = accel_corrected[i];
    angle_norm += Cbn[3 * i] * cosp;
    sp += Cbn[3 * i + 1] * cosp;
    phi_acc += Cbn[3 * i + 2] * cosp;
    w_en_ned[i] += 2.0 * cfg[i + 2];
  }
  velocity[0] =
      state[3] +
      (angle_norm - (w_en_ned[1] * state[5] - w_en_ned[2] * state[4])) * cfg[0];
  velocity[1] =
      state[4] +
      (sp - (w_en_ned[2] * state[3] - w_en_ned[0] * state[5])) * cfg[0];
  velocity[2] = state[5] + ((cfg[1] + phi_acc) -
                            (w_en_ned[0] * state[4] - w_en_ned[1] * state[3])) *
                               cfg[0];

  position[0] = state[0] + velocity[0] * cfg[0];
  Cbn_tmp = w_nb_body[0] * cfg[0];
  w_en_ned[0] = Cbn_tmp;
  position[1] = state[1] + cfg[0] * velocity[1];
  cp = cfg[0] * w_nb_body[1];
  w_en_ned[1] = cp;
  position[2] = state[2] + cfg[0] * velocity[2];
  sr = cfg[0] * w_nb_body[2];
  w_en_ned[2] = sr;
  angle_norm = c_norm(w_en_ned);
  sp = angle_norm / 2.0;
  cosp = sin(sp);
  angle_norm = fmax(angle_norm, 1.0E-12);
  delta_quaternion_idx_0 = cos(sp);
  delta_quaternion_idx_1 = cosp * Cbn_tmp / angle_norm;
  delta_quaternion_idx_2 = cosp * cp / angle_norm;
  delta_quaternion_idx_3 = cosp * sr / angle_norm;

  quaternion[0] =
      ((delta_quaternion_idx_0 * state[6] - delta_quaternion_idx_1 * state[7]) -
       delta_quaternion_idx_2 * state[8]) -
      delta_quaternion_idx_3 * state[9];
  quaternion[1] =
      ((delta_quaternion_idx_1 * state[6] + delta_quaternion_idx_0 * state[7]) +
       delta_quaternion_idx_3 * state[8]) -
      delta_quaternion_idx_2 * state[9];
  quaternion[2] =
      ((delta_quaternion_idx_2 * state[6] - delta_quaternion_idx_3 * state[7]) +
       delta_quaternion_idx_0 * state[8]) +
      delta_quaternion_idx_1 * state[9];
  quaternion[3] =
      ((delta_quaternion_idx_3 * state[6] + delta_quaternion_idx_2 * state[7]) -
       delta_quaternion_idx_1 * state[8]) +
      delta_quaternion_idx_0 * state[9];
  angle_norm = b_norm(quaternion);
  quaternion[0] /= angle_norm;
  quaternion[1] /= angle_norm;
  quaternion[2] /= angle_norm;
  quaternion[3] /= angle_norm;

  phi_acc = exp(-cfg[0] / fmax(cfg[18], 2.220446049250313E-16));
  accel_bias[0] = phi_acc * state[10];
  accel_bias[1] = phi_acc * state[11];
  accel_bias[2] = phi_acc * state[12];

  /* 3. LAN TRUYỀN MA TRẬN HIỆP PHƯƠNG SAI P THEO KHỐI THƯA (100 Hz) */
  for (i = 0; i < 361; i++) {
    s_F_mat[i] = iv1[i];
  }
  angle_norm = cfg[0];
  for (i = 0; i < 3; i++) {
    F_tmp = 19 * (i + 3);
    s_F_mat[F_tmp] = (double)iv[3 * i] * angle_norm;
    s_F_mat[F_tmp + 1] = (double)iv[3 * i + 1] * angle_norm;
    s_F_mat[F_tmp + 2] = (double)iv[3 * i + 2] * angle_norm;
  }

  for (i = 0; i < 9; i++) {
    b_Cbn[i] = -Cbn[i];
  }
  dv[0] = 0.0;
  dv[3] = -accel_corrected[2];
  dv[6] = accel_corrected[1];
  dv[1] = accel_corrected[2];
  dv[4] = 0.0;
  dv[7] = -accel_corrected[0];
  dv[2] = -accel_corrected[1];
  dv[5] = accel_corrected[0];
  dv[8] = 0.0;
  memset(&c_Cbn[0], 0, 9U * sizeof(double));
  for (b_i = 0; b_i < 3; b_i++) {
    cosp = c_Cbn[3 * b_i];
    F_tmp = 3 * b_i + 1;
    b_Cbn_tmp = 3 * b_i + 2;
    for (i = 0; i < 3; i++) {
      sp = dv[i + 3 * b_i];
      cosp += b_Cbn[3 * i] * sp;
      c_Cbn[F_tmp] += b_Cbn[3 * i + 1] * sp;
      c_Cbn[b_Cbn_tmp] += b_Cbn[3 * i + 2] * sp;
    }
    c_Cbn[3 * b_i] = cosp;
    b_Cbn_tmp = 19 * (b_i + 6);
    s_F_mat[b_Cbn_tmp + 3] = cosp * cfg[0];
    accepted = 19 * (b_i + 9);
    s_F_mat[accepted + 3] = -Cbn[3 * b_i] * cfg[0];
    F_tmp = 3 * b_i + 1;
    s_F_mat[b_Cbn_tmp + 4] = c_Cbn[F_tmp] * cfg[0];
    s_F_mat[accepted + 4] = -Cbn[F_tmp] * cfg[0];
    F_tmp = 3 * b_i + 2;
    s_F_mat[b_Cbn_tmp + 5] = c_Cbn[F_tmp] * cfg[0];
    s_F_mat[accepted + 5] = -Cbn[F_tmp] * cfg[0];
  }

  eye(Cbn);
  b_cfg[0] = 0.0;
  b_cfg[1] = -w_nb_body[2] * cfg[0];
  b_cfg[2] = cp;
  accel_corrected[0] = sr;
  accel_corrected[1] = 0.0;
  accel_corrected[2] = -w_nb_body[0] * cfg[0];
  w_en_ned[0] = -w_nb_body[1] * cfg[0];
  w_en_ned[1] = Cbn_tmp;
  w_en_ned[2] = 0.0;
  for (b_i = 0; b_i < 3; b_i++) {
    int b_F_tmp;
    F_tmp = 19 * (b_i + 6);
    s_F_mat[F_tmp + 6] = Cbn[3 * b_i] - b_cfg[b_i];
    accepted = 3 * b_i + 1;
    s_F_mat[F_tmp + 7] = Cbn[accepted] - accel_corrected[b_i];
    b_F_tmp = 3 * b_i + 2;
    s_F_mat[F_tmp + 8] = Cbn[b_F_tmp] - w_en_ned[b_i];
    F_tmp = 19 * (b_i + 12);
    s_F_mat[F_tmp + 6] = (double)a[3 * b_i] * angle_norm;
    b_Cbn_tmp = 19 * (b_i + 9);
    s_F_mat[b_Cbn_tmp + 9] = phi_acc * (double)iv[3 * b_i];
    s_F_mat[F_tmp + 7] = (double)a[accepted] * angle_norm;
    s_F_mat[b_Cbn_tmp + 10] = phi_acc * (double)iv[accepted];
    s_F_mat[F_tmp + 8] = (double)a[b_F_tmp] * angle_norm;
    s_F_mat[b_Cbn_tmp + 11] = phi_acc * (double)iv[b_F_tmp];
  }

  guard1 = false;
  if ((measurement_flags[0] == 0.0) &&
      (((measurement_flags[1] != 0.0) && (depth_meas > 0.5)) ||
       (position[2] > 0.5))) {
    is_submerged = true;
    guard1 = true;
  } else {
    is_submerged = false;
    if (cfg[20] != 0.0) {
      guard1 = true;
    }
  }
  if (guard1) {
    for (i = 0; i < 4; i++) {
      F_tmp = 19 * (i + 15);
      process_noise[F_tmp + 15] = 0.0;
      process_noise[F_tmp + 16] = 0.0;
      process_noise[F_tmp + 17] = 0.0;
      process_noise[F_tmp + 18] = 0.0;
    }
  }

  /* Tối ưu nhân khối thưa: s_A_mat = s_F_mat * covariance (hàng 12..18 của F là I_7) */
  for (i = 0; i < 19; i++) {
    int col_off = 19 * i;
    /* Hàng 0..11 của F chỉ khác 0 ở cột 0..14 */
    for (c_i = 0; c_i < 12; c_i++) {
      s_A_mat[c_i + col_off] = 0.0;
    }
    for (b_i = 0; b_i < 15; b_i++) {
      angle_norm = covariance[b_i + col_off];
      for (c_i = 0; c_i < 12; c_i++) {
        s_A_mat[c_i + col_off] += s_F_mat[c_i + 19 * b_i] * angle_norm;
      }
    }
    /* Hàng 12..18 của F là ma trận đơn vị I_7 */
    for (c_i = 12; c_i < 19; c_i++) {
      s_A_mat[c_i + col_off] = covariance[c_i + col_off];
    }
  }

  /* Nhân phải: covariance = s_A_mat * s_F_mat' + process_noise */
  for (c_i = 0; c_i < 12; c_i++) {
    int col_off = 19 * c_i;
    for (b_i = 0; b_i < 19; b_i++) {
      angle_norm = 0.0;
      for (i = 0; i < 15; i++) {
        angle_norm += s_A_mat[b_i + 19 * i] * s_F_mat[c_i + 19 * i];
      }
      covariance[b_i + col_off] = angle_norm + process_noise[b_i + col_off];
    }
  }
  for (c_i = 12; c_i < 19; c_i++) {
    int col_off = 19 * c_i;
    for (b_i = 0; b_i < 19; b_i++) {
      covariance[b_i + col_off] = s_A_mat[b_i + col_off] + process_noise[b_i + col_off];
    }
  }

  /* 4. TẦNG CẬP NHẬT ĐO ĐẠC KALMAN (5 Hz) */
  update_status[0] = 0.0;
  nis[0] = 0.0;
  update_status[1] = 0.0;
  nis[1] = 0.0;
  update_status[2] = 0.0;
  nis[2] = 0.0;
  update_status[3] = 0.0;
  nis[3] = 0.0;

  /* 4.1. CẬP NHẬT GNSS */
  if (measurement_flags[0] != 0.0) {
    if (fabs(gnss_meas[6]) <= 10.0) {
      double b_R[49];
      double b_S[49];
      double b_residual[7];
      double c_a[7];
      angle_norm = b_norm(quaternion);
      delta_quaternion_idx_0 = quaternion[0] / angle_norm;
      delta_quaternion_idx_1 = quaternion[1] / angle_norm;
      delta_quaternion_idx_2 = quaternion[2] / angle_norm;
      delta_quaternion_idx_3 = quaternion[3] / angle_norm;
      sp = delta_quaternion_idx_2 * delta_quaternion_idx_2;
      angle_norm = atan2(
          2.0 * (delta_quaternion_idx_2 * delta_quaternion_idx_3 +
                 delta_quaternion_idx_0 * delta_quaternion_idx_1),
          1.0 - 2.0 * (delta_quaternion_idx_1 * delta_quaternion_idx_1 + sp));
      cosp =
          fmax(cos(-asin(fmax(
                   fmin(2.0 * (delta_quaternion_idx_1 * delta_quaternion_idx_3 -
                               delta_quaternion_idx_0 * delta_quaternion_idx_2),
                        1.0),
                   -1.0))),
               1.0E-6);
      memset(&H_gnss7[0], 0, 133U * sizeof(double));
      H_gnss7[48] = 0.0;
      H_gnss7[55] = sin(angle_norm) / cosp;
      H_gnss7[62] = cos(angle_norm) / cosp;
      phi_acc = cfg[14] * cfg[14];
      cp = cfg[15] * cfg[15];
      angle_norm =
          gnss_meas[6] -
          atan2(2.0 * (delta_quaternion_idx_1 * delta_quaternion_idx_2 +
                       delta_quaternion_idx_0 * delta_quaternion_idx_3),
                1.0 - 2.0 * (sp +
                             delta_quaternion_idx_3 * delta_quaternion_idx_3));
      b_residual[6] = atan2(sin(angle_norm), cos(angle_norm));
      for (i = 0; i < 3; i++) {
        angle_norm = iv[3 * i];
        H_gnss7[7 * i] = angle_norm;
        F_tmp = 7 * (i + 3);
        H_gnss7[F_tmp + 3] = angle_norm;
        angle_norm = iv[3 * i + 1];
        H_gnss7[7 * i + 1] = angle_norm;
        H_gnss7[F_tmp + 4] = angle_norm;
        angle_norm = iv[3 * i + 2];
        H_gnss7[7 * i + 2] = angle_norm;
        H_gnss7[F_tmp + 5] = angle_norm;
        b_residual[i] = gnss_meas[i] - position[i];
        b_residual[i + 3] = gnss_meas[i + 3] - velocity[i];
        c_a[i] = phi_acc;
        c_a[i + 3] = cp;
      }
      c_a[6] = cfg[16] * cfg[16];
      b_diag(c_a, b_R);
      memset(&delta_gnss[0], 0, 19U * sizeof(double));
      for (i = 0; i < 7; i++) {
        for (b_i = 0; b_i < 19; b_i++) {
          y_tmp[b_i + 19 * i] = H_gnss7[i + 7 * b_i];
        }
      }
      memset(&b_K[0], 0, 133U * sizeof(double));
      for (i = 0; i < 19; i++) {
        for (b_i = 0; b_i < 19; b_i++) {
          angle_norm = covariance[b_i + 19 * i];
          for (c_i = 0; c_i < 7; c_i++) {
            F_tmp = c_i + 7 * i;
            b_K[F_tmp] += H_gnss7[c_i + 7 * b_i] * angle_norm;
          }
        }
      }
      for (b_i = 0; b_i < 7; b_i++) {
        for (c_i = 0; c_i < 7; c_i++) {
          angle_norm = 0.0;
          for (i = 0; i < 19; i++) {
            angle_norm += b_K[b_i + 7 * i] * y_tmp[i + 19 * c_i];
          }
          F_tmp = b_i + 7 * c_i;
          b_S[F_tmp] = angle_norm + b_R[F_tmp];
        }
        c_a[b_i] = b_residual[b_i];
      }
      b_mldivide(b_S, c_a);
      angle_norm = 0.0;
      for (i = 0; i < 7; i++) {
        angle_norm += b_residual[i] * c_a[i];
      }
      nis[0] = angle_norm;
      lock_calib = (angle_norm <= 18.48);
      accepted = lock_calib;
      if (!lock_calib) {
        angle_norm = c_norm(&b_residual[0]);
        if ((angle_norm < 1000.0) && (c_norm(&b_residual[3]) < 5.0)) {
          angle_norm /= 2.0;
          angle_norm = fmax(1.0, angle_norm * angle_norm);
          for (i = 0; i < 3; i++) {
            covariance[19 * i] += angle_norm * (double)iv[3 * i];
            F_tmp = 19 * i + 1;
            covariance[F_tmp] += angle_norm * (double)iv[3 * i + 1];
            F_tmp = 19 * i + 2;
            covariance[F_tmp] += angle_norm * (double)iv[3 * i + 2];
          }
          memset(&b_K[0], 0, 133U * sizeof(double));
          for (i = 0; i < 19; i++) {
            for (c_i = 0; c_i < 19; c_i++) {
              angle_norm = covariance[c_i + 19 * i];
              for (b_i = 0; b_i < 7; b_i++) {
                F_tmp = b_i + 7 * i;
                b_K[F_tmp] += H_gnss7[b_i + 7 * c_i] * angle_norm;
              }
            }
          }
          for (c_i = 0; c_i < 7; c_i++) {
            for (b_i = 0; b_i < 7; b_i++) {
              angle_norm = 0.0;
              for (i = 0; i < 19; i++) {
                angle_norm += b_K[c_i + 7 * i] * y_tmp[i + 19 * b_i];
              }
              F_tmp = c_i + 7 * b_i;
              b_S[F_tmp] = angle_norm + b_R[F_tmp];
            }
            c_a[c_i] = b_residual[c_i];
          }
          b_mldivide(b_S, c_a);
          angle_norm = 0.0;
          for (i = 0; i < 7; i++) {
            angle_norm += b_residual[i] * c_a[i];
          }
          nis[0] = angle_norm;
          accepted = 1;
        }
      }
      if (accepted != 0) {
        /* Lưu HP (7x19) trước khi tính K: b_K hiện đang chứa HP (7x19)! */
        double HP7[133];
        memcpy(&HP7[0], &b_K[0], 133U * sizeof(double));
        memset(&b_K[0], 0, 133U * sizeof(double));
        for (b_i = 0; b_i < 7; b_i++) {
          for (c_i = 0; c_i < 19; c_i++) {
            angle_norm = y_tmp[c_i + 19 * b_i];
            for (i = 0; i < 19; i++) {
              F_tmp = i + 19 * b_i;
              b_K[F_tmp] += covariance[i + 19 * c_i] * angle_norm;
            }
          }
        }
        b_mrdiv(b_K, b_S);
        memset(&delta_gnss[0], 0, 19U * sizeof(double));
        for (i = 0; i < 7; i++) {
          angle_norm = b_residual[i];
          for (b_i = 0; b_i < 19; b_i++) {
            delta_gnss[b_i] += b_K[b_i + 19 * i] * angle_norm;
          }
        }
        /* Công thức Joseph hạng thấp cho GNSS 7 chiều:
         * s_A_mat = P - K * HP7 (19x19)
         * H_gnss7_work (19x7) = s_A_mat * H' (dùng y_tmp = H')
         * HP7_work (19x7)     = K * R
         * P = s_A_mat - (s_A_mat*H')*K' + (K*R)*K'
         */
        for (c_i = 0; c_i < 19; c_i++) {
          for (b_i = 0; b_i < 19; b_i++) {
            angle_norm = 0.0;
            for (i = 0; i < 7; i++) {
              angle_norm += b_K[b_i + 19 * i] * HP7[i + 7 * c_i];
            }
            s_A_mat[b_i + 19 * c_i] = covariance[b_i + 19 * c_i] - angle_norm;
          }
        }
        /* H_gnss7 (dùng làm bộ đệm 19x7) = s_A_mat * y_tmp (19x7) */
        memset(&H_gnss7[0], 0, 133U * sizeof(double));
        for (b_i = 0; b_i < 7; b_i++) {
          for (c_i = 0; c_i < 19; c_i++) {
            angle_norm = y_tmp[c_i + 19 * b_i];
            for (i = 0; i < 19; i++) {
              H_gnss7[i + 19 * b_i] += s_A_mat[i + 19 * c_i] * angle_norm;
            }
          }
        }
        /* HP7 (dùng làm bộ đệm 19x7) = b_K * b_R (19x7) */
        memset(&HP7[0], 0, 133U * sizeof(double));
        for (b_i = 0; b_i < 7; b_i++) {
          for (c_i = 0; c_i < 7; c_i++) {
            angle_norm = b_R[c_i + 7 * b_i];
            for (i = 0; i < 19; i++) {
              HP7[i + 19 * b_i] += b_K[i + 19 * c_i] * angle_norm;
            }
          }
        }
        /* covariance = s_A_mat - H_gnss7 * b_K' + HP7 * b_K' */
        for (c_i = 0; c_i < 19; c_i++) {
          for (b_i = 0; b_i < 19; b_i++) {
            angle_norm = s_A_mat[b_i + 19 * c_i];
            for (i = 0; i < 7; i++) {
              angle_norm += (HP7[b_i + 19 * i] - H_gnss7[b_i + 19 * i]) *
                            b_K[c_i + 19 * i];
            }
            covariance[b_i + 19 * c_i] = angle_norm;
          }
        }
        for (i = 0; i < 19; i++) {
          for (b_i = i + 1; b_i < 19; b_i++) {
            F_tmp = b_i + 19 * i;
            b_Cbn_tmp = i + 19 * b_i;
            angle_norm = 0.5 * (covariance[F_tmp] + covariance[b_Cbn_tmp]);
            covariance[F_tmp] = angle_norm;
            covariance[b_Cbn_tmp] = angle_norm;
          }
        }
      }
    } else {
      double R[36];
      double S[36];
      double b_a[6];
      angle_norm = cfg[14] * cfg[14];
      sp = cfg[15] * cfg[15];
      residual[0] = gnss_meas[0] - position[0];
      residual[3] = gnss_meas[3] - velocity[0];
      b_a[0] = angle_norm;
      b_a[3] = sp;
      residual[1] = gnss_meas[1] - position[1];
      residual[4] = gnss_meas[4] - velocity[1];
      b_a[1] = angle_norm;
      b_a[4] = sp;
      residual[2] = gnss_meas[2] - position[2];
      residual[5] = gnss_meas[5] - velocity[2];
      b_a[2] = angle_norm;
      b_a[5] = sp;
      c_diag(b_a, R);

      /* Với GNSS 6 bậc tự do, H = [I_6, 0_6x13] nên HP = P(0..5, 0..18) */
      memset(&K[0], 0, 114U * sizeof(double));
      for (i = 0; i < 19; i++) {
        delta_gnss[i] = 0.0;
        for (c_i = 0; c_i < 6; c_i++) {
          K[c_i + 6 * i] = covariance[c_i + 19 * i];
        }
      }
      for (b_i = 0; b_i < 6; b_i++) {
        for (c_i = 0; c_i < 6; c_i++) {
          S[b_i + 6 * c_i] = covariance[b_i + 19 * c_i] + R[b_i + 6 * c_i];
        }
        b_a[b_i] = residual[b_i];
      }
      c_mldivide(S, b_a);
      angle_norm = 0.0;
      for (i = 0; i < 6; i++) {
        angle_norm += residual[i] * b_a[i];
      }
      nis[0] = angle_norm;
      lock_calib = (angle_norm <= 16.81);
      accepted = lock_calib;
      if (!lock_calib) {
        angle_norm = c_norm(&residual[0]);
        if ((angle_norm < 1000.0) && (c_norm(&residual[3]) < 5.0)) {
          angle_norm /= 2.0;
          angle_norm = fmax(1.0, angle_norm * angle_norm);
          for (i = 0; i < 3; i++) {
            covariance[19 * i] += angle_norm * (double)iv[3 * i];
            F_tmp = 19 * i + 1;
            covariance[F_tmp] += angle_norm * (double)iv[3 * i + 1];
            F_tmp = 19 * i + 2;
            covariance[F_tmp] += angle_norm * (double)iv[3 * i + 2];
          }
          for (i = 0; i < 19; i++) {
            for (c_i = 0; c_i < 6; c_i++) {
              K[c_i + 6 * i] = covariance[c_i + 19 * i];
            }
          }
          for (b_i = 0; b_i < 6; b_i++) {
            for (c_i = 0; c_i < 6; c_i++) {
              S[b_i + 6 * c_i] = covariance[b_i + 19 * c_i] + R[b_i + 6 * c_i];
            }
            b_a[b_i] = residual[b_i];
          }
          c_mldivide(S, b_a);
          angle_norm = 0.0;
          for (i = 0; i < 6; i++) {
            angle_norm += residual[i] * b_a[i];
          }
          nis[0] = angle_norm;
          accepted = 1;
        }
      }
      if (accepted != 0) {
        /* Lưu HP6 (6x19) vào d_K trước khi tính K (19x6) */
        memcpy(&d_K[0], &K[0], 114U * sizeof(double));
        for (b_i = 0; b_i < 6; b_i++) {
          for (i = 0; i < 19; i++) {
            K[i + 19 * b_i] = covariance[i + 19 * b_i];
          }
        }
        c_mrdiv(K, S);
        memset(&delta_gnss[0], 0, 19U * sizeof(double));
        for (i = 0; i < 6; i++) {
          angle_norm = residual[i];
          for (b_i = 0; b_i < 19; b_i++) {
            delta_gnss[b_i] += K[b_i + 19 * i] * angle_norm;
          }
        }
        /* Công thức Joseph hạng thấp cho GNSS 6 chiều (H = [I_6, 0]):
         * s_A_mat = P - K * HP6 (với HP6 lưu trong d_K)
         * Vì H' chỉ chọn 6 cột đầu của s_A_mat: (s_A_mat * H')(i, m) = s_A_mat(i, m) với m = 0..5
         * Và (K * R)(i, m) = K(i, m) * R(m, m)
         */
        for (c_i = 0; c_i < 19; c_i++) {
          for (b_i = 0; b_i < 19; b_i++) {
            angle_norm = 0.0;
            for (i = 0; i < 6; i++) {
              angle_norm += K[b_i + 19 * i] * d_K[i + 6 * c_i];
            }
            s_A_mat[b_i + 19 * c_i] = covariance[b_i + 19 * c_i] - angle_norm;
          }
        }
        for (b_i = 0; b_i < 6; b_i++) {
          angle_norm = R[b_i + 6 * b_i];
          for (i = 0; i < 19; i++) {
            d_K[i + 19 * b_i] = K[i + 19 * b_i] * angle_norm - s_A_mat[i + 19 * b_i];
          }
        }
        for (c_i = 0; c_i < 19; c_i++) {
          for (b_i = 0; b_i < 19; b_i++) {
            angle_norm = s_A_mat[b_i + 19 * c_i];
            for (i = 0; i < 6; i++) {
              angle_norm += d_K[b_i + 19 * i] * K[c_i + 19 * i];
            }
            covariance[b_i + 19 * c_i] = angle_norm;
          }
        }
        for (b_i = 0; b_i < 19; b_i++) {
          for (c_i = b_i + 1; c_i < 19; c_i++) {
            F_tmp = c_i + 19 * b_i;
            b_Cbn_tmp = b_i + 19 * c_i;
            angle_norm = 0.5 * (covariance[F_tmp] + covariance[b_Cbn_tmp]);
            covariance[F_tmp] = angle_norm;
            covariance[b_Cbn_tmp] = angle_norm;
          }
        }
      }
    }
    update_status[0] = accepted;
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

  /* 4.2. CẬP NHẬT CẢM BIẾN ĐỘ SÂU (DEPTH SENSOR) */
  if (measurement_flags[1] != 0.0) {
    angle_norm = update_depth(covariance, dv1, depth_meas - position[2],
                              cfg[17] * cfg[17], delta_gnss, &nis[1]);
    update_status[1] = angle_norm;
    if (angle_norm != 0.0) {
      esekf19_inject_error(delta_gnss, covariance, position, velocity,
                           quaternion, accel_bias, gyro_bias, &scale,
                           boresight);
    }
  }

  /* 4.2b. CẬP NHẬT HƯỚNG TỪ KẾ (MAGNETOMETER HEADING) */
  if (measurement_flags[3] != 0.0) {
    double delta_mag[19];
    double cr;
    angle_norm = b_norm(quaternion);
    delta_quaternion_idx_0 = quaternion[0] / angle_norm;
    delta_quaternion_idx_1 = quaternion[1] / angle_norm;
    delta_quaternion_idx_2 = quaternion[2] / angle_norm;
    delta_quaternion_idx_3 = quaternion[3] / angle_norm;
    Cbn_tmp = delta_quaternion_idx_2 * delta_quaternion_idx_2;
    angle_norm =
        atan2(2.0 * (delta_quaternion_idx_2 * delta_quaternion_idx_3 +
                     delta_quaternion_idx_0 * delta_quaternion_idx_1),
              1.0 - 2.0 * (delta_quaternion_idx_1 * delta_quaternion_idx_1 +
                           Cbn_tmp));
    phi_acc =
        asin(fmax(fmin(2.0 * (delta_quaternion_idx_1 * delta_quaternion_idx_3 -
                              delta_quaternion_idx_0 * delta_quaternion_idx_2),
                       1.0),
                  -1.0));
    cr = cos(angle_norm);
    sr = sin(angle_norm);
    cp = cos(-phi_acc);
    sp = sin(-phi_acc);
    b_Cbn[0] = cp;
    b_Cbn[3] = 0.0;
    b_Cbn[6] = sp;
    b_Cbn[2] = -sp;
    b_Cbn[5] = 0.0;
    b_Cbn[8] = cp;
    b_Cbn[1] = 0.0;
    dv[0] = 1.0;
    b_Cbn[4] = 1.0;
    dv[3] = 0.0;
    b_Cbn[7] = 0.0;
    dv[6] = 0.0;
    dv[1] = 0.0;
    dv[4] = cr;
    dv[7] = -sr;
    dv[2] = 0.0;
    dv[5] = sr;
    dv[8] = cr;
    memset(&c_Cbn[0], 0, 9U * sizeof(double));
    memset(&w_en_ned[0], 0, 3U * sizeof(double));
    for (i = 0; i < 3; i++) {
      phi_acc = c_Cbn[3 * i];
      F_tmp = 3 * i + 1;
      b_Cbn_tmp = 3 * i + 2;
      for (b_i = 0; b_i < 3; b_i++) {
        angle_norm = dv[b_i + 3 * i];
        phi_acc += b_Cbn[3 * b_i] * angle_norm;
        c_Cbn[F_tmp] += b_Cbn[3 * b_i + 1] * angle_norm;
        c_Cbn[b_Cbn_tmp] += b_Cbn[3 * b_i + 2] * angle_norm;
      }
      c_Cbn[3 * i] = phi_acc;
      angle_norm = mag_meas[i];
      w_en_ned[0] += phi_acc * angle_norm;
      w_en_ned[1] += c_Cbn[3 * i + 1] * angle_norm;
    }
    cosp = fmax(cp, 1.0E-6);
    memset(&delta_gnss[0], 0, 19U * sizeof(double));
    delta_gnss[6] = 0.0;
    delta_gnss[7] = sr / cosp;
    delta_gnss[8] = cr / cosp;
    angle_norm = (atan2(-w_en_ned[1], w_en_ned[0]) + cfg[21]) -
                 atan2(2.0 * (delta_quaternion_idx_1 * delta_quaternion_idx_2 +
                              delta_quaternion_idx_0 * delta_quaternion_idx_3),
                       1.0 - 2.0 * (Cbn_tmp + delta_quaternion_idx_3 *
                                                  delta_quaternion_idx_3));
    angle_norm = update_depth(covariance, delta_gnss,
                              atan2(sin(angle_norm), cos(angle_norm)),
                              cfg[22] * cfg[22], delta_mag, &nis[3]);
    update_status[3] = angle_norm;
    if (angle_norm != 0.0) {
      esekf19_inject_error(delta_mag, covariance, position, velocity,
                           quaternion, accel_bias, gyro_bias, &scale,
                           boresight);
    }
  }

  /* 4.3. CẬP NHẬT VẬN TỐC ĐÁY DVL A125 (3 BẬC TỰ DO) */
  if (measurement_flags[2] != 0.0) {
    double H_dvl[57];
    double c_K[57];
    double HP_dvl[57];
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
    esekf19_dvl_model(state, gyro_meas, cfg, accel_corrected, H_dvl, b_Cbn,
                      w_en_ned, b_cfg, Cbn);
    if (is_submerged || (cfg[20] != 0.0)) {
      lock_calib = true;
      for (i = 0; i < 4; i++) {
        F_tmp = 3 * (i + 15);
        H_dvl[F_tmp] = 0.0;
        H_dvl[F_tmp + 1] = 0.0;
        H_dvl[F_tmp + 2] = 0.0;
      }
      for (i = 0; i < 15; i++) {
        covariance[19 * i + 15] = 0.0;
        covariance[19 * i + 16] = 0.0;
        covariance[19 * i + 17] = 0.0;
        covariance[19 * i + 18] = 0.0;
      }
      for (i = 0; i < 4; i++) {
        memset(&covariance[i * 19 + 285], 0, 15U * sizeof(double));
      }
    } else {
      lock_calib = false;
    }

    accel_corrected[0] = dvl_meas[0] - accel_corrected[0];
    accel_corrected[1] = dvl_meas[1] - accel_corrected[1];
    accel_corrected[2] = dvl_meas[2] - accel_corrected[2];

    memset(&delta_gnss[0], 0, 19U * sizeof(double));
    for (i = 0; i < 3; i++) {
      for (b_i = 0; b_i < 19; b_i++) {
        c_K[b_i + 19 * i] = H_dvl[i + 3 * b_i];
      }
    }
    memset(&HP_dvl[0], 0, 57U * sizeof(double));
    for (i = 0; i < 19; i++) {
      angle_norm = 0.0;
      sp = 0.0;
      phi_acc = 0.0;
      for (b_i = 0; b_i < 19; b_i++) {
        cosp = covariance[b_i + 19 * i];
        angle_norm += H_dvl[3 * b_i] * cosp;
        sp += H_dvl[3 * b_i + 1] * cosp;
        phi_acc += H_dvl[3 * b_i + 2] * cosp;
      }
      HP_dvl[3 * i] = angle_norm;
      HP_dvl[3 * i + 1] = sp;
      HP_dvl[3 * i + 2] = phi_acc;
    }
    for (b_i = 0; b_i < 3; b_i++) {
      for (c_i = 0; c_i < 3; c_i++) {
        angle_norm = 0.0;
        for (i = 0; i < 19; i++) {
          angle_norm += HP_dvl[b_i + 3 * i] * c_K[i + 19 * c_i];
        }
        F_tmp = b_i + 3 * c_i;
        Cbn[F_tmp] = angle_norm + b_Cbn[F_tmp];
      }
    }
    mldivide(Cbn, accel_corrected, w_en_ned);
    cp = (accel_corrected[0] * w_en_ned[0] + accel_corrected[1] * w_en_ned[1]) +
         accel_corrected[2] * w_en_ned[2];
    is_submerged = (cp <= 11.34);
    if (is_submerged) {
      memset(&b_H_dvl[0], 0, 57U * sizeof(double));
      for (i = 0; i < 3; i++) {
        for (b_i = 0; b_i < 19; b_i++) {
          angle_norm = c_K[b_i + 19 * i];
          for (c_i = 0; c_i < 19; c_i++) {
            F_tmp = c_i + 19 * i;
            b_H_dvl[F_tmp] += covariance[c_i + 19 * b_i] * angle_norm;
          }
        }
      }
      mrdiv(b_H_dvl, Cbn, c_K);
      memset(&delta_gnss[0], 0, 19U * sizeof(double));
      for (i = 0; i < 3; i++) {
        angle_norm = accel_corrected[i];
        for (b_i = 0; b_i < 19; b_i++) {
          delta_gnss[b_i] += c_K[b_i + 19 * i] * angle_norm;
        }
      }

      /* Công thức Joseph hạng thấp cho DVL (3x19):
       * s_A_mat = P - c_K * HP_dvl (19x19)
       * H_dvl (dùng làm đệm 19x3) = s_A_mat * H_dvl'
       * b_H_dvl (19x3) = c_K * R_dvl (với R_dvl = b_Cbn)
       * P = s_A_mat + (b_H_dvl - H_dvl_work) * c_K'
       */
      for (b_i = 0; b_i < 19; b_i++) {
        double hp0 = HP_dvl[3 * b_i];
        double hp1 = HP_dvl[3 * b_i + 1];
        double hp2 = HP_dvl[3 * b_i + 2];
        int col_off = 19 * b_i;
        for (i = 0; i < 19; i++) {
          s_A_mat[i + col_off] =
              covariance[i + col_off] -
              ((c_K[i] * hp0 + c_K[i + 19] * hp1) + c_K[i + 38] * hp2);
        }
      }

      /* HP_dvl (dùng làm bộ đệm 19x3) = s_A_mat * H_dvl' */
      memset(&HP_dvl[0], 0, 57U * sizeof(double));
      for (i = 0; i < 3; i++) {
        for (b_i = 0; b_i < 19; b_i++) {
          angle_norm = H_dvl[i + 3 * b_i];
          for (c_i = 0; c_i < 19; c_i++) {
            HP_dvl[c_i + 19 * i] += s_A_mat[c_i + 19 * b_i] * angle_norm;
          }
        }
      }

      /* b_H_dvl (19x3) = c_K * b_Cbn */
      memset(&b_H_dvl[0], 0, 57U * sizeof(double));
      for (i = 0; i < 3; i++) {
        for (b_i = 0; b_i < 3; b_i++) {
          angle_norm = b_Cbn[b_i + 3 * i];
          for (c_i = 0; c_i < 19; c_i++) {
            b_H_dvl[c_i + 19 * i] += c_K[c_i + 19 * b_i] * angle_norm;
          }
        }
      }

      /* covariance = s_A_mat + (b_H_dvl - HP_dvl) * c_K' */
      for (b_i = 0; b_i < 19; b_i++) {
        double k0 = c_K[b_i];
        double k1 = c_K[b_i + 19];
        double k2 = c_K[b_i + 38];
        int col_off = 19 * b_i;
        for (c_i = 0; c_i < 19; c_i++) {
          covariance[c_i + col_off] =
              s_A_mat[c_i + col_off] +
              ((b_H_dvl[c_i] - HP_dvl[c_i]) * k0 +
               (b_H_dvl[c_i + 19] - HP_dvl[c_i + 19]) * k1 +
               (b_H_dvl[c_i + 38] - HP_dvl[c_i + 38]) * k2);
        }
      }

      for (i = 0; i < 19; i++) {
        for (b_i = i + 1; b_i < 19; b_i++) {
          F_tmp = b_i + 19 * i;
          b_Cbn_tmp = i + 19 * b_i;
          angle_norm = 0.5 * (covariance[F_tmp] + covariance[b_Cbn_tmp]);
          covariance[F_tmp] = angle_norm;
          covariance[b_Cbn_tmp] = angle_norm;
        }
      }
    }
    nis[2] = cp;
    update_status[2] = is_submerged;
    if (is_submerged) {
      if (lock_calib) {
        delta_gnss[15] = 0.0;
        delta_gnss[16] = 0.0;
        delta_gnss[17] = 0.0;
        delta_gnss[18] = 0.0;
      }
      esekf19_inject_error(delta_gnss, covariance, position, velocity,
                           quaternion, accel_bias, gyro_bias, &scale,
                           boresight);
    }
  }

  /* 5. ĐÓNG GÓI VECTOR TRẠNG THÁI DANH ĐỊNH ĐÃ CẬP NHẬT */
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
}

/* End of code generation (esekf19_step.c) */
