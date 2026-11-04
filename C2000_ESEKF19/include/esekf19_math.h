/**
 * @file esekf19_math.h
 * @brief Thư viện đại số ma trận tĩnh, Quaternion và hình học vi phân Lie SO(3) cho C2000
 * @details Tối ưu hóa cho DSP C2000 FPU32: Không malloc, hỗ trợ Cholesky 3x3/6x6/7x7, tích phân Lie.
 */

#ifndef ESEKF19_MATH_H
#define ESEKF19_MATH_H

#include "esekf19_types.h"
#include <math.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ========================================================================= */
/* 1. ĐẠI SỐ VECTOR 3 CHIỀU CƠ BẢN                                           */
/* ========================================================================= */

static inline void vec3_set_zero(real_t v[3]) {
    v[0] = 0.0f; v[1] = 0.0f; v[2] = 0.0f;
}

static inline void vec3_copy(real_t dst[3], const real_t src[3]) {
    dst[0] = src[0]; dst[1] = src[1]; dst[2] = src[2];
}

static inline void vec3_add(real_t dst[3], const real_t a[3], const real_t b[3]) {
    dst[0] = a[0] + b[0]; dst[1] = a[1] + b[1]; dst[2] = a[2] + b[2];
}

static inline void vec3_sub(real_t dst[3], const real_t a[3], const real_t b[3]) {
    dst[0] = a[0] - b[0]; dst[1] = a[1] - b[1]; dst[2] = a[2] - b[2];
}

static inline void vec3_scale(real_t dst[3], const real_t v[3], real_t s) {
    dst[0] = v[0] * s; dst[1] = v[1] * s; dst[2] = v[2] * s;
}

static inline real_t vec3_dot(const real_t a[3], const real_t b[3]) {
    return a[0]*b[0] + a[1]*b[1] + a[2]*b[2];
}

static inline void vec3_cross(real_t dst[3], const real_t a[3], const real_t b[3]) {
    dst[0] = a[1]*b[2] - a[2]*b[1];
    dst[1] = a[2]*b[0] - a[0]*b[2];
    dst[2] = a[0]*b[1] - a[1]*b[0];
}

static inline real_t vec3_norm(const real_t v[3]) {
    return sqrtf(v[0]*v[0] + v[1]*v[1] + v[2]*v[2]);
}

/**
 * @brief Tạo ma trận phản đối xứng 3x3 [v x] (Skew-symmetric matrix)
 * @param S Ma trận đầu ra 3x3 dạng mảng 1D (hàng theo hàng)
 */
void math_skew_symmetric(real_t S[9], const real_t v[3]);

/* ========================================================================= */
/* 2. ĐẠI SỐ QUATERNION VÀ NHÓM LIE SO(3)                                    */
/* ========================================================================= */

/**
 * @brief Chuẩn hóa quaternion q = [w; x; y; z]
 */
void math_quat_normalize(real_t q[4]);

/**
 * @brief Nhân 2 quaternion: out = q1 * q2
 */
void math_quat_multiply(real_t out[4], const real_t q1[4], const real_t q2[4]);

/**
 * @brief Chuyển quaternion sang ma trận xoay Cbn (Body sang NED, 3x3)
 */
void math_quat_to_dcm(real_t Cbn[9], const real_t q[4]);

/**
 * @brief Chuyển góc Euler [roll; pitch; yaw] sang quaternion [w; x; y; z] (Thứ tự Z-Y-X)
 */
void math_euler_to_quat(real_t q[4], real_t roll, real_t pitch, real_t yaw);

/**
 * @brief Chuyển quaternion sang góc Euler [roll; pitch; yaw] (rad)
 */
void math_quat_to_euler(const real_t q[4], real_t *roll, real_t *pitch, real_t *yaw);

/**
 * @brief Công thức quay Rodrigues exp([phi x]) trên nhóm Lie SO(3)
 * @param R Ma trận xoay 3x3 đầu ra
 * @param phi Vector góc quay 3x1 (rad)
 */
void math_rodrigues_so3(real_t R[9], const real_t phi[3]);

/**
 * @brief Ánh xạ logarit log(R) trích xuất vector góc quay 3x1 từ ma trận xoay R (3x3)
 */
void math_so3_log(real_t phi[3], const real_t R[9]);

/* ========================================================================= */
/* 3. ĐẠI SỐ MA TRẬN TĨNH PHỤC VỤ KALMAN FILTER (ZERO MALLOC)                */
/* ========================================================================= */

/**
 * @brief Nhân ma trận tổng quát: C = A * B
 * @param C [rows_a x cols_b]
 * @param A [rows_a x cols_a]
 * @param B [cols_a x cols_b]
 */
void math_mat_mul(real_t *C, const real_t *A, const real_t *B,
                  uint16_t rows_a, uint16_t cols_a, uint16_t cols_b);

/**
 * @brief Nhân ma trận A với chuyển vị của B: C = A * B^T
 */
void math_mat_mul_transpose_b(real_t *C, const real_t *A, const real_t *B,
                              uint16_t rows_a, uint16_t cols_a, uint16_t rows_b);

/**
 * @brief Ép ma trận vuông nxn thành ma trận đối xứng: A = 0.5 * (A + A^T)
 */
void math_mat_make_symmetric(real_t *A, uint16_t n);

/**
 * @brief Giải hệ phương trình tuyến tính A * X = B qua phân rã Cholesky (A là ma trận đối xứng dương)
 * Dùng để tính toán độ lợi Kalman: K = P * H^T * (H*P*H^T + R)^-1
 * @param A Ma trận đối xứng nửa xác định dương [dim x dim]
 * @param B Ma trận/vector vế phải [dim x n_rhs]
 * @param X Nghiệm đầu ra [dim x n_rhs]
 * @param dim Kích thước hệ (1 đến 7)
 * @param n_rhs Số cột của vế phải B
 * @return true nếu giải thành công, false nếu ma trận không xác định dương (singular)
 */
bool math_cholesky_solve(const real_t *A, const real_t *B, real_t *X,
                         uint16_t dim, uint16_t n_rhs);

#ifdef __cplusplus
}
#endif

#endif /* ESEKF19_MATH_H */

