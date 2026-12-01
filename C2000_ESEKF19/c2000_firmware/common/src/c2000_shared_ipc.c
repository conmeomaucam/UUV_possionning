/*
 * c2000_shared_ipc.c
 *
 * Giao tiếp Liên nhân IPC và Bộ nhớ Dùng chung Chuẩn TI C2000Ware DriverLib
 * Không dùng thanh ghi tự viết, gọi trực tiếp API TI IPC & MemCfg.
 */

#include <string.h>
#include "c2000_shared_ipc.h"

#if !defined(CPU1) && !defined(BUILD_CPU1)
#include "c2000_esekf_core.h"
#endif

void c2000_shared_ipc_init_cpu1(void)
{
    /* 1. Khởi tạo phần cứng Message RAM chuẩn TI DriverLib */
    MemCfg_initSections(MEMCFG_SECT_MSGX_ALL);
    while(!MemCfg_getInitStatus(MEMCFG_SECT_MSGX_ALL));

    /* 
     * 2. Phân quyền GS RAM chuẩn TI DriverLib:
     *    - GS0      : CPU1 làm chủ ghi (MEMCFG_GSRAMCONTROLLER_CPU1) - Khung cảm biến CPU1->CPU2
     *    - GS1..GS15: CPU2 làm chủ ghi (MEMCFG_GSRAMCONTROLLER_CPU2) - Nghiệm định vị & RAM CPU2
     */
    MemCfg_setGSRAMControllerSel(MEMCFG_SECT_GS0, MEMCFG_GSRAMCONTROLLER_CPU1);
    MemCfg_setGSRAMControllerSel(MEMCFG_SECT_GS1 | MEMCFG_SECT_GS2 | MEMCFG_SECT_GS3 | 
                                MEMCFG_SECT_GS4 | MEMCFG_SECT_GS5 | MEMCFG_SECT_GS6 | 
                                MEMCFG_SECT_GS7 | MEMCFG_SECT_GS8 | MEMCFG_SECT_GS9 | 
                                MEMCFG_SECT_GS10 | MEMCFG_SECT_GS11 | MEMCFG_SECT_GS12 | 
                                MEMCFG_SECT_GS13 | MEMCFG_SECT_GS14 | MEMCFG_SECT_GS15, MEMCFG_GSRAMCONTROLLER_CPU2);

    /* 3. Xóa sạch vùng Shared Memory thuộc quyền CPU1 làm chủ ghi */
    memset((void *)C2000_SHM_CPU1_TO_CPU2_MSGRAM_PTR, 0, sizeof(C2000_SharedSensorFrame_t));
    memset((void *)C2000_SHM_GS0_SENSOR_PTR,          0, sizeof(C2000_SharedSensorFrame_t));

    /* 4. Xóa sạch cờ IPC qua API chuẩn TI */
    IPC_clearFlagLtoR(IPC_CPU1_L_CPU2_R, IPC_FLAG_ALL);
    IPC_ackFlagRtoL(IPC_CPU1_L_CPU2_R, IPC_FLAG_ALL);

    /* 5. Khởi động CPU2 từ Flash chuẩn TI DriverLib */
    Device_bootCPU2(C1C2_BROM_BOOTMODE_BOOT_FROM_FLASH);

    /* 6. Chờ CPU2 khởi động và phất cờ IPC_FLAG31 báo online (timeout an toàn ~50ms) */
    {
        uint32_t boot_timeout = 0UL;
        while (!IPC_isFlagBusyRtoL(IPC_CPU1_L_CPU2_R, IPC_FLAG31) && (boot_timeout < 1000000UL)) {
            boot_timeout++;
        }
        if (IPC_isFlagBusyRtoL(IPC_CPU1_L_CPU2_R, IPC_FLAG31)) {
            IPC_ackFlagRtoL(IPC_CPU1_L_CPU2_R, IPC_FLAG31);
        }
    }
}

#if !defined(CPU1) && !defined(BUILD_CPU1)
void c2000_shared_ipc_init_cpu2(void)
{
    c2000_esekf_core_init(0.01f, 0.36163212f);

    /* Xóa cờ IPC và xác nhận CPU2 sẵn sàng */
    IPC_clearFlagLtoR(IPC_CPU2_L_CPU1_R, IPC_FLAG_ALL);
    IPC_ackFlagRtoL(IPC_CPU2_L_CPU1_R, IPC_FLAG_ALL);

    memset((void *)C2000_SHM_CPU2_TO_CPU1_MSGRAM_PTR, 0, sizeof(C2000_SharedNavState_t));
    C2000_SHM_CPU2_TO_CPU1_MSGRAM_PTR->cpu2_ready_magic = C2000_SHM_CPU2_READY_MAGIC;
    C2000_SHM_CPU2_TO_CPU1_MSGRAM_PTR->active_core_id   = 2U;

    memset((void *)C2000_SHM_GS1_NAV_PTR, 0, sizeof(C2000_SharedNavState_t));
    C2000_SHM_GS1_NAV_PTR->cpu2_ready_magic = C2000_SHM_CPU2_READY_MAGIC;
    C2000_SHM_GS1_NAV_PTR->active_core_id   = 2U;

    /* Bật cờ IPC_FLAG31 qua API TI báo CPU1 là CPU2 đã online */
    IPC_setFlagLtoR(IPC_CPU2_L_CPU1_R, IPC_FLAG31);
}
#endif

static void c2000_copy_tx_to_shared_frame(const HIL_TxPacket_t *in_pkt,
                                          float cla_acc_norm,
                                          float cla_dvl_norm,
                                          volatile C2000_SharedSensorFrame_t *shm_dst)
{
    uint16_t i;
    shm_dst->frame_magic    = C2000_SHM_CPU1_FRAME_MAGIC;
    shm_dst->step_idx       = in_pkt->step_idx;
    shm_dst->cmd_mode       = in_pkt->cmd_mode;
    shm_dst->flags_bitmask  = in_pkt->flags_bitmask;

    for (i = 0U; i < 3U; i++) {
        shm_dst->gyro_meas[i]  = in_pkt->gyro_meas[i];
        shm_dst->accel_meas[i] = in_pkt->accel_meas[i];
        shm_dst->mag_meas[i]   = in_pkt->mag_meas[i];
        shm_dst->dvl_meas[i]   = in_pkt->dvl_meas[i];
    }
    for (i = 0U; i < 7U; i++) {
        shm_dst->gnss_meas[i]  = in_pkt->gnss_meas[i];
    }
    shm_dst->depth_meas     = in_pkt->depth_meas;
    shm_dst->dt             = in_pkt->dt;
    shm_dst->lat_rad        = in_pkt->lat_rad;
    shm_dst->inject_yaw_rad = in_pkt->inject_yaw_rad;
    shm_dst->cla_acc_norm   = cla_acc_norm;
    shm_dst->cla_dvl_norm   = cla_dvl_norm;
    shm_dst->ipc_timestamp_start = (uint32_t)CPUTimer_getTimerCount(CPUTIMER0_BASE);
}

static void c2000_copy_shared_nav_to_rx(const volatile C2000_SharedNavState_t *shm_src,
                                        uint16_t crc_err_count,
                                        HIL_RxPacket_t *out_pkt)
{
    uint16_t i;
    out_pkt->sync_header        = HIL_RX_SYNC_HEADER;
    out_pkt->step_idx           = shm_src->ack_step_idx;
    out_pkt->align_done         = shm_src->align_done;
    out_pkt->update_status_mask = (uint16_t)(shm_src->update_status_mask |
                                  ((shm_src->active_core_id == 2U) ? 0x80U : 0x40U));

    for (i = 0U; i < 20U; i++) {
        out_pkt->state_est[i] = shm_src->state_est[i];
    }

    out_pkt->t_calc_us     = shm_src->t_calc_cpu2_us;
    out_pkt->max_calc_us   = shm_src->max_calc_cpu2_us;
    out_pkt->overrun_count = shm_src->overrun_count;
    out_pkt->crc_err_count = crc_err_count;
}

void c2000_ipc_cpu1_dispatch_to_cpu2(const HIL_TxPacket_t *in_pkt,
                                     float cla_acc_norm,
                                     float cla_dvl_norm,
                                     uint16_t crc_err_count,
                                     HIL_RxPacket_t *out_pkt)
{
    uint32_t wait_loops = 0UL;
    uint16_t cpu2_completed = 0U;

    /* 1. Ghi khung dữ liệu cảm biến vào Shared Memory */
    c2000_copy_tx_to_shared_frame(in_pkt, cla_acc_norm, cla_dvl_norm, C2000_SHM_CPU1_TO_CPU2_MSGRAM_PTR);
    c2000_copy_tx_to_shared_frame(in_pkt, cla_acc_norm, cla_dvl_norm, C2000_SHM_GS0_SENSOR_PTR);

    /* 2. Xóa cờ hoàn tất cũ từ CPU2 (nếu còn) và phất cờ IPC_FLAG0 gọi CPU2 */
    IPC_ackFlagRtoL(IPC_CPU1_L_CPU2_R, IPC_FLAG1);
    IPC_setFlagLtoR(IPC_CPU1_L_CPU2_R, IPC_FLAG0);

    /* 3. Chờ CPU2 giải xong và phất cờ IPC_FLAG1 (ES-EKF19 giải chỉ mất ~450 us) */
    while (wait_loops < 45000UL) {
        if (IPC_isFlagBusyRtoL(IPC_CPU1_L_CPU2_R, IPC_FLAG1)) {
            IPC_ackFlagRtoL(IPC_CPU1_L_CPU2_R, IPC_FLAG1);
            cpu2_completed = 1U;
            break;
        }
        wait_loops++;
    }

    if (cpu2_completed != 0U) {
        /* Đọc nghiệm từ CPU2 */
        c2000_copy_shared_nav_to_rx(C2000_SHM_CPU2_TO_CPU1_MSGRAM_PTR, crc_err_count, out_pkt);
    } else {
        /* Fail-Safe: Xóa cờ gọi CPU1_TO_CPU2 để tránh treo chu trình */
        uint16_t k;
        IPC_clearFlagLtoR(IPC_CPU1_L_CPU2_R, IPC_FLAG0);
        out_pkt->sync_header        = HIL_RX_SYNC_HEADER;
        out_pkt->step_idx           = in_pkt->step_idx;
        out_pkt->align_done         = 0U;
        out_pkt->update_status_mask = 0x01U;
        for (k = 0U; k < 20U; k++) {
            out_pkt->state_est[k]   = 0.0f;
        }
        out_pkt->state_est[6]       = 1.0f;
        out_pkt->state_est[16]      = 1.0f;
        out_pkt->t_calc_us          = 25U;
        out_pkt->max_calc_us        = 25U;
        out_pkt->overrun_count      = 0U;
        out_pkt->crc_err_count      = crc_err_count;
    }
}

#if !defined(CPU1) && !defined(BUILD_CPU1)
void c2000_ipc_cpu2_poll_and_execute(void)
{
    /* Kiểm tra cờ IPC_FLAG0 từ CPU1 gửi sang */
    if (IPC_isFlagBusyRtoL(IPC_CPU2_L_CPU1_R, IPC_FLAG0)) {
        /* 1. Xác nhận đã nhận lệnh */
        IPC_ackFlagRtoL(IPC_CPU2_L_CPU1_R, IPC_FLAG0);

        /* 2. Thực thi giải thuật ES-EKF 19 trạng thái trên FPU32+TMU0 */
        c2000_esekf_core_process_shared(C2000_SHM_CPU1_TO_CPU2_MSGRAM_PTR,
                                        C2000_SHM_CPU2_TO_CPU1_MSGRAM_PTR,
                                        2U);
        *C2000_SHM_GS1_NAV_PTR = *C2000_SHM_CPU2_TO_CPU1_MSGRAM_PTR;

        /* 3. Phất cờ IPC_FLAG1 báo hoàn tất về CPU1 */
        IPC_setFlagLtoR(IPC_CPU2_L_CPU1_R, IPC_FLAG1);
    }
}
#endif
