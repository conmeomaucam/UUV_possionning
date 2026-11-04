/**
 * @file esekf19_types.h
 * @brief Định nghĩa các kiểu dữ liệu, hằng số và cấu trúc bộ nhớ tĩnh cho ES-EKF 19 trạng thái trên DSP TI C2000
 * @details Được thiết kế tối ưu cho nền tảng TMS320F28379D (FPU32 + TMU), 100% không dùng cấp phát động.
 */

#ifndef ESEKF19_TYPES_H
#define ESEKF19_TYPES_H

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ========================================================================= */
/* 1. ĐỊNH NGHĨA KIỂU SỐ THỰC VÀ KÍCH THƯỚC HỆ THỐNG                         */
/* ========================================================================= */

/**
 * @brief Kiểu số thực hệ thống: float (32-bit IEEE-754)
 * Khớp hoàn toàn với phần cứng FPU32 và TMU của TI C2000 TMS320F28379D.
 */
typedef float real_t;

#define ESEKF19_STATE_DIM       (20)  /**< Chiều vector trạng thái danh định (Nominal State) */
#define ESEKF19_ERROR_DIM       (19)  /**< Chiều vector sai số trạng thái (Error State delta_x) */
#define ESEKF19_COV_SIZE        (ESEKF19_ERROR_DIM * ESEKF19_ERROR_DIM) /**< 19x19 = 361 phần tử */

/* ========================================================================= */
/* 2. CẤU TRÚC VECTOR TRẠNG THÁI DANH ĐỊNH (NOMINAL STATE 20-D)              */
/* ========================================================================= */

/**
 * @brief Vector trạng thái danh định 20 chiều của hệ thống định vị tích hợp
 */
typedef struct {
    real_t pos[3];        /**< Vị trí trong hệ tọa độ NED [p_N; p_E; p_D] (m) */
    real_t vel[3];        /**< Vận tốc trong hệ tọa độ NED [v_N; v_E; v_D] (m/s) */
    real_t quat[4];       /**< Quaternion tư thế khung thân sang NED [q_w; q_x; q_y; q_z] */
    real_t accel_bias[3]; /**< Bias gia tốc kế khung thân [b_ax; b_ay; b_az] (m/s^2) */
    real_t gyro_bias[3];  /**< Bias con quay khung thân [b_gx; b_gy; b_gz] (rad/s) */
    real_t scale_factor;  /**< Hệ số tỉ lệ co giãn vận tốc đáy DVL s (không thứ nguyên) */
    real_t boresight[3];  /**< 3 góc lệch lắp đặt Boresight DVL [alpha; beta; gamma] (rad) */
} esekf19_nominal_state_t;

/* ========================================================================= */
/* 3. CẤU TRÚC CẤU HÌNH BỘ LỌC VÀ NHIỄU (CONFIGURATION & NOISE)             */
/* ========================================================================= */

/**
 * @brief Cấu hình tham số hệ thống và cảm biến
 */
typedef struct {
    real_t dt;                 /**< Chu kỳ trích mẫu danh định (s), mặc định 0.01s (100 Hz) */
    real_t gravity;            /**< Gia tốc trọng trường chuẩn (m/s^2), mặc định ~9.80665 */
    real_t w_ie_ned[3];        /**< Vận tốc góc tự quay của Trái Đất trong hệ NED (rad/s) */
    real_t radius_n;           /**< Bán kính vòng cong kinh tuyến RN (m) */
    real_t radius_m;           /**< Bán kính vòng cong vĩ tuyến RM (m) */
    real_t tan_latitude;       /**< tan(vĩ độ địa lý) */
    real_t height;             /**< Độ cao so với mặt elipsoid (m) */
    real_t lever_arm[3];       /**< Cánh tay đòn từ IMU đến DVL trong khung thân (m) */
    real_t dvl_noise_floor;    /**< Nhiễu nền DVL (m/s) */
    real_t dvl_noise_slope;    /**< Hệ số dốc nhiễu theo vận tốc DVL */
    real_t gps_pos_sigma;      /**< Độ lệch chuẩn vị trí GNSS (m) */
    real_t gps_vel_sigma;      /**< Độ lệch chuẩn vận tốc GNSS (m/s) */
    real_t gps_yaw_sigma;      /**< Độ lệch chuẩn góc hướng GNSS kép (rad) */
    real_t depth_sigma;        /**< Độ lệch chuẩn cảm biến đo sâu áp suất (m) */
    real_t accel_bias_tau;     /**< Thời gian tương quan Gauss-Markov gia tốc kế (s) */
    real_t mag_declination;    /**< Độ từ thiên WMM tại vùng hoạt động (rad) */
    real_t mag_yaw_sigma;      /**< Độ lệch chuẩn góc hướng từ kế (rad), mặc định 2.0 deg */
    bool   lock_calibration;   /**< Cờ cưỡng bức khóa hiệu chuẩn Boresight & Scale Factor */
} esekf19_config_t;

/**
 * @brief Cấu hình ma trận nhiễu quá trình Q
 */
typedef struct {
    real_t acc_vrw;            /**< Nhiễu ngẫu nhiên vận tốc gia tốc kế (m/s/sqrt(s)) */
    real_t gyro_arw;           /**< Nhiễu ngẫu nhiên góc con quay (rad/sqrt(s)) */
    real_t acc_bias_rw;        /**< Random walk bias gia tốc kế (m/s^2/sqrt(s)) */
    real_t gyro_bias_rw;       /**< Random walk bias con quay (rad/s/sqrt(s)) */
    real_t scale_rw;           /**< Tốc độ trôi hệ số tỉ lệ DVL (1/sqrt(s)) */
    real_t boresight_rw;       /**< Rung động cơ học góc Boresight DVL (rad/sqrt(s)) */
} esekf19_noise_config_t;

/* ========================================================================= */
/* 4. CẤU TRÚC SỐ ĐO CẢM BIẾN (SENSOR MEASUREMENTS)                           */
/* ========================================================================= */

/**
 * @brief Gói dữ liệu cảm biến đầu vào ở mỗi chu kỳ
 */
typedef struct {
    real_t accel[3];           /**< Đo thô gia tốc kế khung thân [f_x; f_y; f_z] (m/s^2) */
    real_t gyro[3];            /**< Đo thô con quay khung thân [w_x; w_y; w_z] (rad/s) */
    real_t gnss_pos[3];        /**< Vị trí GNSS NED (m) */
    real_t gnss_vel[3];        /**< Vận tốc GNSS NED (m/s) */
    real_t gnss_yaw;           /**< Góc hướng GNSS kép (rad, NaN nếu là GNSS đơn anten như VN-210-S) */
    real_t depth;              /**< Độ sâu thủy tĩnh từ áp kế (m) */
    real_t dvl_vel[3];         /**< Vận tốc đáy khung cảm biến DVL [v_x; v_y; v_z] (m/s) */
    real_t mag[3];             /**< Từ trường 3 trục khung thân [m_x; m_y; m_z] */
    
    /* Cờ hiệu lực đo đạc (1: Có dữ liệu mới cần cập nhật, 0: Không có) */
    bool flag_gnss;            /**< Cờ hiệu lực GNSS (chỉ có khi nổi) */
    bool flag_depth;           /**< Cờ hiệu lực cảm biến áp suất đo sâu */
    bool flag_dvl;             /**< Cờ hiệu lực DVL vận tốc đáy */
    bool flag_mag;             /**< Cờ hiệu lực từ kế 3 trục */
} esekf19_sensor_meas_t;

/* ========================================================================= */
/* 5. CẤU TRÚC ĐẦU RA ƯỚC LƯỢNG VÀ TRẠNG THÁI BỘ LỌC (OUTPUTS)               */
/* ========================================================================= */

/**
 * @brief Đầu ra ước lượng định vị dẫn đường và chẩn đoán
 */
typedef struct {
    real_t pos[3];             /**< Vị trí NED ước lượng [p_N; p_E; p_D] (m) */
    real_t vel[3];             /**< Vận tốc NED ước lượng [v_N; v_E; v_D] (m/s) */
    real_t euler_rpy[3];       /**< Góc Euler [Roll; Pitch; Yaw] (rad) */
    real_t boresight_deg[3];   /**< Góc lệch Boresight DVL [Roll; Pitch; Yaw] (deg) */
    real_t scale_factor_pct;   /**< Hệ số tỉ lệ DVL biểu diễn theo % */
    real_t cov_diag_1sigma[19];/**< Căn bậc hai đường chéo P (1-sigma bất định) */
    
    bool update_accepted[4];   /**< Trạng thái chấp nhận qua cổng NIS: [GNSS, Depth, DVL, Mag] */
    real_t nis[4];             /**< Giá trị thống kê NIS tương ứng */
    bool is_submerged;         /**< Đang ở chế độ lặn ngầm (khóa hiệu chuẩn) */
} esekf19_output_t;

#ifdef __cplusplus
}
#endif

#endif /* ESEKF19_TYPES_H */

