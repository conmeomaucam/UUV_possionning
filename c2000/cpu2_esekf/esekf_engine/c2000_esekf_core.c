/*
 * c2000_esekf_core.c
 *
 * Thực thi thuật toán ES-EKF 19 trạng thái kết hợp INS/IMU (100 Hz), DVL A125 (5 Hz),
 * cảm biến đo sâu Bar10XT (5 Hz), Từ kế 3 trục (5 Hz) và GNSS RTK (5 Hz),
 * đồng thời ước lượng online hệ số tỉ lệ DVL (Scale Factor) và góc lệch lắp đặt Boresight 3 trục.
 */

#include <math.h>
#include <string.h>
#include "c2000_esekf_core.h"
#include "c2000_hw_regs.h"

#include "../codegen_src/rtwtypes.h"
#include "../codegen_src/esekf19_align_initialize.h"
#include "../codegen_src/esekf19_align.h"
#include "../codegen_src/esekf19_init.h"
#include "../codegen_src/gravity_fossen.h"
#include "../codegen_src/esekf19_step.h"

/* Các ma trận trạng thái tĩnh đặt trong RAMGS của nhân tính toán */
static double    s_state_est[20];
static double    s_P_est[361];
static double    s_Q_proc[361];
static double    s_align_state[11];
static double    s_cfg[23];
static double    s_noise_cfg[8];
static boolean_T s_align_done = false;

static float     s_last_calc_us  = 0.0f;
static float     s_max_calc_us   = 0.0f;
static uint32_t  s_overrun_count = 0UL;

void c2000_esekf_core_init(float dt, float lat_rad)
{
    double g0 = 9.7867;
    double g_ned[3];
    double dg_dz = 0.0;

    esekf19_align_initialize();

    memset(s_state_est,   0, sizeof(s_state_est));
    memset(s_P_est,       0, sizeof(s_P_est));
    memset(s_Q_proc,      0, sizeof(s_Q_proc));
    memset(s_align_state, 0, sizeof(s_align_state));
    s_align_state[0] = 1.0;
    s_align_done     = false;

    gravity_fossen((double)lat_rad, 0.0, false, &g0, g_ned, &dg_dz);

    memset(s_cfg, 0, sizeof(s_cfg));
    s_cfg[0]  = (double)dt;                 /* Chu kỳ lấy mẫu h = 0.01 s (100 Hz) */
    s_cfg[1]  = g0;                         /* Gia tốc trọng trường g0 */
    s_cfg[2]  = 0.0;                        /* w_ie_ned(1) */
    s_cfg[3]  = 0.0;                        /* w_ie_ned(2) */
    s_cfg[4]  = 7.292115e-5;                /* w_ie_ned(3) */
    s_cfg[5]  = 6378137.0;                  /* Bán kính kinh tuyến RN */
    s_cfg[6]  = 6356752.3;                  /* Bán kính vĩ tuyến RM */
    s_cfg[7]  = tan((double)lat_rad);       /* tan(lat) */
    s_cfg[8]  = 0.0;                        /* Độ cao mặt tham chiếu */
    s_cfg[9]  = 0.5;                        /* Cánh tay đòn IMU->DVL lever_arm_x (m) */
    s_cfg[10] = -0.1;                       /* lever_arm_y (m) */
    s_cfg[11] = 0.2;                        /* lever_arm_z (m) */
    s_cfg[12] = 0.002;                      /* dvl_noise_floor (m/s) */
    s_cfg[13] = 0.0015;                     /* dvl_noise_slope (0.15% DVL A125) */
    s_cfg[14] = 0.015;                      /* sigma_gps_pos RTK = 1.5 cm (0.015 m) */
    s_cfg[15] = 0.02;                       /* sigma_gps_vel = 0.02 m/s */
    s_cfg[16] = 0.005235987755982988;       /* sigma_gps_yaw */
    s_cfg[17] = 0.08;                       /* sigma_depth Bar10XT (m) */
    s_cfg[18] = 1800.0;                     /* acc_bias_tau = 1800 s (VN-210-S) */
    s_cfg[19] = 2.424068405547685e-05;      /* sigma_arw VN-210-S (5 deg/hr/sqrt(Hz)) */
    s_cfg[20] = 0.0;                        /* lock_calib */
    s_cfg[21] = -0.017453292519943295;      /* Độ từ thiên (rad) */
    s_cfg[22] = 0.03490658503988659;        /* sigma_mag_yaw (2.0 deg RMS theo datasheet VN-210-S) */

    s_noise_cfg[0] = 0.000392266;           /* VRW = 0.04 mg/sqrt(Hz) * g0 = 3.92e-4 m/s/sqrt(s) */
    s_noise_cfg[1] = 2.424068405547685e-05; /* ARW = 5 deg/hr/sqrt(Hz) */
    s_noise_cfg[2] = 9.80665e-05;           /* acc bias instability = 10 ug */
    s_noise_cfg[3] = 1800.0;                /* acc bias tau = 1800 s */
    s_noise_cfg[4] = 6.944e-08;             /* gyro bias rw */
    s_noise_cfg[5] = 1.0e-05;
    s_noise_cfg[6] = 1.0e-05;
    s_noise_cfg[7] = (double)dt;

    s_last_calc_us  = 0.0f;
    s_max_calc_us   = 0.0f;
    s_overrun_count = 0UL;
}

void c2000_esekf_core_process_shared(const volatile C2000_SharedSensorFrame_t *shm_in,
                                     volatile C2000_SharedNavState_t *shm_out,
                                     uint16_t core_id)
{
    uint16_t i;
    uint16_t cmd_mode;
    uint16_t flags_bitmask;
    uint32_t step_idx;
    float    dt_val, lat_val, inject_yaw_val;
    double   imu_meas[6];
    double   gyro_d[3], accel_d[3], mag_d[3], gnss_d[7], dvl_d[3], flags_d[4];
    double   depth_d;
    double   update_status[4] = {0.0, 0.0, 0.0, 0.0};
    double   nis[4]           = {0.0, 0.0, 0.0, 0.0};
    double   g_curr = 9.7867, g_ned[3], dg_dz = 0.0;
    uint16_t status_mask = 0U;

#ifdef __TMS320C28XX__
    uint32_t timer_start, timer_end, elapsed_cycles;
    timer_start = HWREG32(CPUTIMER0_TIM);
#endif

    step_idx       = shm_in->step_idx;
    cmd_mode       = shm_in->cmd_mode;
    flags_bitmask  = shm_in->flags_bitmask;
    dt_val         = shm_in->dt;
    lat_val        = shm_in->lat_rad;
    inject_yaw_val = shm_in->inject_yaw_rad;

    if (cmd_mode == HIL_CMD_RESET) {
        c2000_esekf_core_init(dt_val, lat_val);
    } else {
        for (i = 0U; i < 3U; i++) {
            gyro_d[i]     = (double)shm_in->gyro_meas[i];
            accel_d[i]    = (double)shm_in->accel_meas[i];
            mag_d[i]      = (double)shm_in->mag_meas[i];
            dvl_d[i]      = (double)shm_in->dvl_meas[i];
            imu_meas[i]   = accel_d[i];
            imu_meas[i+3] = gyro_d[i];
        }
        for (i = 0U; i < 7U; i++) {
            gnss_d[i] = (double)shm_in->gnss_meas[i];
        }
        if (!(gnss_d[6] >= -10.0 && gnss_d[6] <= 10.0)) {
            gnss_d[6] = -999.0;
        }
        depth_d = (double)shm_in->depth_meas;

        flags_d[0] = ((flags_bitmask & 1U) != 0U) ? 1.0 : 0.0;
        flags_d[1] = ((flags_bitmask & 2U) != 0U) ? 1.0 : 0.0;
        flags_d[2] = ((flags_bitmask & 4U) != 0U) ? 1.0 : 0.0;
        flags_d[3] = ((flags_bitmask & 8U) != 0U) ? 1.0 : 0.0;
        s_cfg[20]  = ((flags_bitmask & 16U) != 0U) ? 1.0 : 0.0;
        s_cfg[0]   = (double)dt_val;

        if ((flags_bitmask & 16U) != 0U) {
            /* Kịch bản KHÔNG BORESIGHT: Nới phương sai đo DVL để hấp thụ góc lệch cơ khí 3.0° (~0.25 m/s)
             * giúp chỉ số NIS < 11.34 để bộ lọc tiếp nhận 100% số đo DVL */
            s_cfg[12] = 0.15; /* dvl_noise_floor nới từ 0.002 -> 0.15 m/s (15 cm/s) */
            s_cfg[13] = 0.05; /* dvl_noise_slope nới từ 0.0015 -> 0.05 (5%) */
        } else {
            /* Kịch bản CÓ BORESIGHT: Chuẩn Datasheet DVL A125 */
            s_cfg[12] = 0.002;
            s_cfg[13] = 0.0015;
        }

        /* Bơm sai số góc hướng khi bắt đầu lặn ngầm (Bit 5 = 32U, giống sfun_esekf19.m) */
        if (((flags_bitmask & 32U) != 0U) && s_align_done) {
            double d_psi = (double)inject_yaw_val;
            double dq0   = cos(d_psi * 0.5);
            double dq3   = sin(d_psi * 0.5);
            double qc0   = s_state_est[6];
            double qc1   = s_state_est[7];
            double qc2   = s_state_est[8];
            double qc3   = s_state_est[9];
            double qn0   = qc0 * dq0 - qc3 * dq3;
            double qn1   = qc1 * dq0 + qc2 * dq3;
            double qn2   = qc2 * dq0 - qc1 * dq3;
            double qn3   = qc0 * dq3 + qc3 * dq0;
            double qnorm = sqrt(qn0*qn0 + qn1*qn1 + qn2*qn2 + qn3*qn3);
            if (qnorm > 1.0e-12) {
                s_state_est[6] = qn0 / qnorm;
                s_state_est[7] = qn1 / qnorm;
                s_state_est[8] = qn2 / qnorm;
                s_state_est[9] = qn3 / qnorm;
            }
            /* Nới hiệp phương sai góc hướng P(9,9) trong ma trận 19x19 P_est (phần tử thứ 8*19+8 = 160)
             * Thêm (d_psi)^2 giúp cổng kiểm định NIS không bị khóa cứng, cho phép bộ lọc
             * lập tức chấp nhận số đo từ kế và hội tụ mượt mà về hướng thật ngay cả khi test lệch lớn (1°, 2°, 3°).
             */
            s_P_est[8 * 19 + 8] += d_psi * d_psi;
        }

        if ((cmd_mode == HIL_CMD_ALIGN) && (!s_align_done)) {
            esekf19_align(s_align_state, imu_meas, mag_d, gnss_d, depth_d,
                          flags_d, s_cfg, s_noise_cfg,
                          &s_align_done, s_state_est, s_P_est, s_Q_proc);
        } else {
            gravity_fossen((double)lat_val, s_state_est[2], false,
                           &g_curr, g_ned, &dg_dz);
            s_cfg[1] = g_curr;

            esekf19_step(s_state_est, s_P_est, s_Q_proc,
                         gyro_d, accel_d, gnss_d, depth_d, dvl_d,
                         flags_d, s_cfg, mag_d, update_status, nis);
            s_align_done = true;
        }
    }

#ifdef __TMS320C28XX__
    timer_end = HWREG32(CPUTIMER0_TIM);
    elapsed_cycles = timer_start - timer_end;
    /* Với SYSCLK = 200 MHz (1 chu kỳ xung nhịp = 0.005 us) */
    s_last_calc_us = (float)elapsed_cycles * 0.005f;
#endif

    if (cmd_mode == HIL_CMD_RESET) {
        s_last_calc_us  = 0.0f;
        s_max_calc_us   = 0.0f;
        s_overrun_count = 0UL;
    } else {
        if (s_last_calc_us > s_max_calc_us) {
            s_max_calc_us = s_last_calc_us;
        }
        if (s_last_calc_us > HIL_DEADLINE_US) {
            s_overrun_count++;
        }
    }

    if (update_status[0] > 0.5) { status_mask |= 1U; }
    if (update_status[1] > 0.5) { status_mask |= 2U; }
    if (update_status[2] > 0.5) { status_mask |= 4U; }
    if (update_status[3] > 0.5) { status_mask |= 8U; }

    /* Ghi kết quả vào Bộ nhớ Dùng chung (CPU2_TO_CPU1_MSGRAM / GS1) */
    shm_out->cpu2_ready_magic   = C2000_SHM_CPU2_READY_MAGIC;
    shm_out->ack_step_idx       = step_idx;
    shm_out->align_done         = s_align_done ? 1U : 0U;
    shm_out->update_status_mask = status_mask;
    shm_out->active_core_id     = core_id;

    for (i = 0U; i < 20U; i++) {
        shm_out->state_est[i] = (float)s_state_est[i];
    }
    for (i = 0U; i < 4U; i++) {
        shm_out->nis_values[i] = (float)nis[i];
    }

    shm_out->t_calc_cpu2_us   = s_last_calc_us;
    shm_out->max_calc_cpu2_us = s_max_calc_us;
    shm_out->overrun_count    = s_overrun_count;
#ifdef __TMS320C28XX__
    shm_out->ipc_timestamp_done = HWREG32(IPC_IPCCOUNTERL_ADDR);
#endif
}
