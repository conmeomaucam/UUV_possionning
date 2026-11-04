/**
 * @file esekf19_math.c
 * @brief Cài đặt thư viện đại số ma trận tĩnh, Quaternion và Lie SO(3) cho C2000 FPU32
 */

#include "esekf19_math.h"
#include <string.h>

/* ========================================================================= */
/* 1. ĐẠI SỐ VECTOR VÀ PHẢN ĐỐI XỨNG                                         */
/* ========================================================================= */

void math_skew_symmetric(real_t S[9], const real_t v[3]) {
    S[0] =  0.0f;  S[1] = -v[2];  S[2] =  v[1];
    S[3] =  v[2];  S[4] =  0.0f;  S[5] = -v[0];
    S[6] = -v[1];  S[7] =  v[0];  S[8] =  0.0f;
}

/* ========================================================================= */
/* 2. ĐẠI SỐ QUATERNION VÀ NHÓM LIE SO(3)                                    */
/* ========================================================================= */

void math_quat_normalize(real_t q[4]) {
    real_t mag_sq = q[0]*q[0] + q[1]*q[1] + q[2]*q[2] + q[3]*q[3];
    if (mag_sq > 1e-12f) {
        real_t inv_mag = 1.0f / sqrtf(mag_sq);
        q[0] *= inv_mag;
        q[1] *= inv_mag;
        q[2] *= inv_mag;
        q[3] *= inv_mag;
    } else {
        q[0] = 1.0f; q[1] = 0.0f; q[2] = 0.0f; q[3] = 0.0f;
    }
}

void math_quat_multiply(real_t out[4], const real_t q1[4], const real_t q2[4]) {
    real_t w1 = q1[0], x1 = q1[1], y1 = q1[2], z1 = q1[3];
    real_t w2 = q2[0], x2 = q2[1], y2 = q2[2], z2 = q2[3];

    out[0] = w1*w2 - x1*x2 - y1*y2 - z1*z2;
    out[1] = w1*x2 + x1*w2 + y1*z2 - z1*y2;
    out[2] = w1*y2 - x1*z2 + y1*w2 + z1*x2;
    out[3] = w1*z2 + x1*y2 - y1*x2 + z1*w2;
}

void math_quat_to_dcm(real_t Cbn[9], const real_t q[4]) {
    real_t w = q[0], x = q[1], y = q[2], z = q[3];
    real_t x2 = x + x, y2 = y + y, z2 = z + z;
    real_t xx = x * x2, xy = x * y2, xz = x * z2;
    real_t yy = y * y2, yz = y * z2, zz = z * z2;
    real_t wx = w * x2, wy = w * y2, wz = w * z2;

    Cbn[0] = 1.0f - (yy + zz);
    Cbn[1] = xy - wz;
    Cbn[2] = xz + wy;

    Cbn[3] = xy + wz;
    Cbn[4] = 1.0f - (xx + zz);
    Cbn[5] = yz - wx;

    Cbn[6] = xz - wy;
    Cbn[7] = yz + wx;
    Cbn[8] = 1.0f - (xx + yy);
}

void math_euler_to_quat(real_t q[4], real_t roll, real_t pitch, real_t yaw) {
    real_t cr = cosf(roll * 0.5f);
    real_t sr = sinf(roll * 0.5f);
    real_t cp = cosf(pitch * 0.5f);
    real_t sp = sinf(pitch * 0.5f);
    real_t cy = cosf(yaw * 0.5f);
    real_t sy = sinf(yaw * 0.5f);

    q[0] = cr * cp * cy + sr * sp * sy;
    q[1] = sr * cp * cy - cr * sp * sy;
    q[2] = cr * sp * cy + sr * cp * sy;
    q[3] = cr * cp * sy - sr * sp * cy;
    math_quat_normalize(q);
}

void math_quat_to_euler(const real_t q[4], real_t *roll, real_t *pitch, real_t *yaw) {
    real_t w = q[0], x = q[1], y = q[2], z = q[3];

    // Roll (x-axis rotation)
    real_t sinr_cosp = 2.0f * (w * x + y * z);
    real_t cosr_cosp = 1.0f - 2.0f * (x * x + y * y);
    *roll = atan2f(sinr_cosp, cosr_cosp);

    // Pitch (y-axis rotation)
    real_t sinp = 2.0f * (w * y - z * x);
    if (sinp >= 1.0f) {
        *pitch = 1.57079632679f; // pi/2
    } else if (sinp <= -1.0f) {
        *pitch = -1.57079632679f; // -pi/2
    } else {
        *pitch = asinf(sinp);
    }

    // Yaw (z-axis rotation)
    real_t siny_cosp = 2.0f * (w * z + x * y);
    real_t cosy_cosp = 1.0f - 2.0f * (y * y + z * z);
    *yaw = atan2f(siny_cosp, cosy_cosp);
}

void math_rodrigues_so3(real_t R[9], const real_t phi[3]) {
    real_t theta = vec3_norm(phi);
    real_t K[9];
    math_skew_symmetric(K, phi);

    // K^2 = K * K
    real_t K2[9];
    math_mat_mul(K2, K, K, 3, 3, 3);

    if (theta > 1e-6f) {
        real_t a = sinf(theta) / theta;
        real_t b = (1.0f - cosf(theta)) / (theta * theta);
        for (int i = 0; i < 9; i++) {
            R[i] = (i % 4 == 0 ? 1.0f : 0.0f) + a * K[i] + b * K2[i];
        }
    } else {
        // Xấp xỉ Taylor bậc 2 khi góc rất nhỏ: I + K + 0.5 * K^2
        for (int i = 0; i < 9; i++) {
            R[i] = (i % 4 == 0 ? 1.0f : 0.0f) + K[i] + 0.5f * K2[i];
        }
    }
}

void math_so3_log(real_t phi[3], const real_t R[9]) {
    real_t tr = R[0] + R[4] + R[8]; // trace(R)
    real_t cos_theta = 0.5f * (tr - 1.0f);
    if (cos_theta > 1.0f)  cos_theta = 1.0f;
    if (cos_theta < -1.0f) cos_theta = -1.0f;

    real_t theta = acosf(cos_theta);
    real_t v[3] = { R[7] - R[5], R[2] - R[6], R[3] - R[1] }; // [R32 - R23; R13 - R31; R21 - R12]

    if (theta > 1e-6f) {
        real_t s = theta / (2.0f * sinf(theta));
        phi[0] = v[0] * s;
        phi[1] = v[1] * s;
        phi[2] = v[2] * s;
    } else {
        phi[0] = 0.5f * v[0];
        phi[1] = 0.5f * v[1];
        phi[2] = 0.5f * v[2];
    }
}

/* ========================================================================= */
/* 3. ĐẠI SỐ MA TRẬN TĨNH PHỤC VỤ KALMAN FILTER                              */
/* ========================================================================= */

void math_mat_mul(real_t *C, const real_t *A, const real_t *B,
                  uint16_t rows_a, uint16_t cols_a, uint16_t cols_b) {
    for (uint16_t i = 0; i < rows_a; i++) {
        for (uint16_t j = 0; j < cols_b; j++) {
            real_t sum = 0.0f;
            for (uint16_t k = 0; k < cols_a; k++) {
                sum += A[i * cols_a + k] * B[k * cols_b + j];
            }
            C[i * cols_b + j] = sum;
        }
    }
}

void math_mat_mul_transpose_b(real_t *C, const real_t *A, const real_t *B,
                              uint16_t rows_a, uint16_t cols_a, uint16_t rows_b) {
    for (uint16_t i = 0; i < rows_a; i++) {
        for (uint16_t j = 0; j < rows_b; j++) {
            real_t sum = 0.0f;
            for (uint16_t k = 0; k < cols_a; k++) {
                sum += A[i * cols_a + k] * B[j * cols_a + k];
            }
            C[i * rows_b + j] = sum;
        }
    }
}

void math_mat_make_symmetric(real_t *A, uint16_t n) {
    for (uint16_t i = 0; i < n; i++) {
        for (uint16_t j = i + 1; j < n; j++) {
            real_t avg = 0.5f * (A[i * n + j] + A[j * n + i]);
            A[i * n + j] = avg;
            A[j * n + i] = avg;
        }
    }
}

bool math_cholesky_solve(const real_t *A, const real_t *B, real_t *X,
                         uint16_t dim, uint16_t n_rhs) {
    /* Bộ đệm tĩnh cực đại cho hệ đo đạc (tối đa dim = 7 cho GNSS 2-anten) */
    #define MAX_CHOL_DIM 8
    if (dim > MAX_CHOL_DIM) return false;

    real_t L[MAX_CHOL_DIM * MAX_CHOL_DIM];
    memset(L, 0, sizeof(L));

    /* 1. Phân rã Cholesky: A = L * L^T (L là ma trận tam giác dưới) */
    for (uint16_t i = 0; i < dim; i++) {
        for (uint16_t j = 0; j <= i; j++) {
            real_t sum = 0.0f;
            for (uint16_t k = 0; k < j; k++) {
                sum += L[i * dim + k] * L[j * dim + k];
            }
            if (i == j) {
                real_t val = A[i * dim + i] - sum;
                if (val <= 1e-12f) {
                    return false; /* Ma trận không xác định dương */
                }
                L[i * dim + j] = sqrtf(val);
            } else {
                L[i * dim + j] = (A[i * dim + j] - sum) / L[j * dim + j];
            }
        }
    }

    /* 2. Giải hệ cho từng cột của vế phải B: L * Y = B (Thế tiến Forward substitution) */
    real_t Y[MAX_CHOL_DIM];
    for (uint16_t col = 0; col < n_rhs; col++) {
        for (uint16_t i = 0; i < dim; i++) {
            real_t sum = 0.0f;
            for (uint16_t k = 0; k < i; k++) {
                sum += L[i * dim + k] * Y[k];
            }
            Y[i] = (B[i * n_rhs + col] - sum) / L[i * dim + i];
        }

        /* 3. L^T * X = Y (Thế lùi Backward substitution) */
        for (int16_t i = dim - 1; i >= 0; i--) {
            real_t sum = 0.0f;
            for (uint16_t k = i + 1; k < dim; k++) {
                sum += L[k * dim + i] * X[k * n_rhs + col];
            }
            X[i * n_rhs + col] = (Y[i] - sum) / L[i * dim + i];
        }
    }

    return true;
}

