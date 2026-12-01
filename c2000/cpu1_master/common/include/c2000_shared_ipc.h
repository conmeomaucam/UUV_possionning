/*
 * c2000_shared_ipc.h
 *
 * Giao tiếp Liên nhân (IPC) và Bộ nhớ Dùng chung (Shared Memory)
 * Chuẩn Thư viện Texas Instruments C2000Ware DriverLib (TMS320F28379D)
 */

#ifndef C2000_SHARED_IPC_H
#define C2000_SHARED_IPC_H

#include <stdint.h>
#include <stdbool.h>

#include "driverlib.h"
#include "device.h"

#include "c2000_hil_protocol.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Cờ phần cứng TI IPC DriverLib điều phối đồng bộ CPU1 <-> CPU2 */
#define C2000_IPC_FLAG_CPU1_TO_CPU2_REQ   IPC_FLAG0    /* CPU1 báo đã ghi dữ liệu cảm biến */
#define C2000_IPC_FLAG_CPU2_TO_CPU1_DONE  IPC_FLAG1    /* CPU2 báo đã giải xong ES-EKF19 */
#define C2000_IPC_FLAG_CPU2_ONLINE        IPC_FLAG31   /* CPU2 báo đã online */

#define C2000_SHM_CPU1_FRAME_MAGIC        0xC10055AAUL
#define C2000_SHM_CPU2_READY_MAGIC        0xC2000202UL

/*
 * Khung dữ liệu Cảm biến đặt trong Bộ nhớ Dùng chung (CPU1 -> CPU2)
 */
typedef struct {
    uint32_t frame_magic;           /* 0xC10055AAUL */
    uint32_t step_idx;              /* Bước thời gian k (100 Hz) */
    uint16_t cmd_mode;              /* 0: Reset, 1: Align, 2: Navigate */
    uint16_t flags_bitmask;         /* Bitmask cờ cảm biến */
    float    gyro_meas[3];          /* Vận tốc góc IMU (rad/s) */
    float    accel_meas[3];         /* Gia tốc riêng IMU (m/s^2) */
    float    mag_meas[3];           /* Từ trường (Gauss) */
    float    gnss_meas[7];          /* [pN, pE, pD, vN, vE, vD, yaw_gnss] */
    float    depth_meas;            /* Độ sâu áp kế Bar10XT (m) */
    float    dvl_meas[3];           /* Vận tốc DVL A125 (m/s) */
    float    dt;                    /* Chu kỳ lấy mẫu (0.01 s) */
    float    lat_rad;               /* Vĩ độ địa lý (rad) */
    float    inject_yaw_rad;        /* Góc lệch hướng bơm vào EKF khi lặn (rad) */
    float    cla_acc_norm;          /* Chuẩn gia tốc |f_b| */
    float    cla_dvl_norm;          /* Chuẩn vận tốc |v_dvl| */
    uint32_t ipc_timestamp_start;   /* Timestamp lúc gửi sang CPU2 */
} C2000_SharedSensorFrame_t;

/*
 * Khung nghiệm Dẫn đường ES-EKF 19 trạng thái (CPU2 -> CPU1)
 */
typedef struct {
    uint32_t cpu2_ready_magic;      /* 0xC2000202UL */
    uint32_t ack_step_idx;          /* Bước thời gian k vừa giải */
    uint16_t align_done;            /* 1: đã căn chỉnh xong */
    uint16_t update_status_mask;    /* Bitmask cập nhật cảm biến */
    uint16_t active_core_id;        /* 2 = CPU2 */
    uint16_t cpu2_boot_stage;       /* 1 = entry, 2 = ESEKF init, 3 = IPC_sync done, 4 = running */
    char     cpu2_status_msg[32];   /* Chuỗi log chẩn đoán trực tiếp từ CPU2 */
    float    state_est[20];         /* Nghiệm 20 trạng thái danh định */
    float    nis_values[4];         /* Thống kê NIS [GNSS, Depth, DVL, MAG] */
    float    t_calc_cpu2_us;        /* Thời gian CPU2 giải (us) */
    float    max_calc_cpu2_us;      /* Thời gian cực đại (us) */
    uint32_t overrun_count;         /* Số chu kỳ trễ */
    uint32_t ipc_timestamp_done;    /* Timestamp hoàn tất */
} C2000_SharedNavState_t;

/* Địa chỉ Shared Memory chuẩn phần cứng F28379D từ TI DriverLib
 * Dịch +0x0100U (offset 256 words) để tránh vùng 0x0000..0x0087 do driverlib ipc.obj (PutBuffer/GetBuffer) sử dụng */
#define C2000_SHM_CPU1_TO_CPU2_MSGRAM_PTR  ((volatile C2000_SharedSensorFrame_t *)(uintptr_t)(CPU1_TO_CPU2_MSG_RAM_BASE + 0x0100U))
#define C2000_SHM_CPU2_TO_CPU1_MSGRAM_PTR  ((volatile C2000_SharedNavState_t *)(uintptr_t)(CPU2_TO_CPU1_MSG_RAM_BASE + 0x0100U))
#define C2000_SHM_GS0_SENSOR_PTR           ((volatile C2000_SharedSensorFrame_t *)(uintptr_t)GS0_RAM_BASE)
#define C2000_SHM_GS1_NAV_PTR              ((volatile C2000_SharedNavState_t *)(uintptr_t)GS1_RAM_BASE)

void c2000_shared_ipc_init_cpu1(void);
void c2000_shared_ipc_init_cpu2(void);

void c2000_ipc_cpu1_dispatch_to_cpu2(const HIL_TxPacket_t *in_pkt,
                                     float cla_acc_norm,
                                     float cla_dvl_norm,
                                     uint16_t crc_err_count,
                                     HIL_RxPacket_t *out_pkt);

void c2000_ipc_cpu2_poll_and_execute(void);

#ifdef __cplusplus
}
#endif

#endif /* C2000_SHARED_IPC_H */
