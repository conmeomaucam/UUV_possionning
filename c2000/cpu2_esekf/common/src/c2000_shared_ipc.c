/*
 * c2000_shared_ipc.c
 *
 * Giao tiếp Liên nhân IPC và Bộ nhớ Dùng chung Chuẩn TI C2000Ware DriverLib
 * Tuyệt đối tuân thủ chuẩn DriverLib (IPC_sync, IPC_sendCommand, IPC_readCommand, IPC_ackFlagRtoL).
 */

#include <string.h>
#include "c2000_shared_ipc.h"

#if defined(CPU1) || defined(BUILD_CPU1)
#include "c2000_scia_driver.h"
#endif

#if !defined(CPU1) && !defined(BUILD_CPU1)
#include "c2000_esekf_core.h"
#endif

#if defined(CPU1) || defined(BUILD_CPU1)
void c2000_shared_ipc_init_cpu1(void)
{
    uint32_t boot_sts_before;
    uint32_t boot_sts_after;
    uint16_t boot_ret;
    uint32_t sync_count = 0UL;
    bool sync_ok = false;

    c2000_scia_print_str("\r\n");
    c2000_scia_print_str("============================================================\r\n");
    c2000_scia_print_str("[DIAGNOSTIC] TMS320F28379D Dual-Core IPC Boot Diagnostics\r\n");
    c2000_scia_print_str("============================================================\r\n");

    /* 1. Xóa sạch cờ IPC qua API chuẩn TI DriverLib */
    IPC_init(IPC_CPU1_L_CPU2_R);

    /* 2. Khởi tạo vùng Message RAM qua API TI MemCfg */
    MemCfg_initSections(MEMCFG_SECT_MSGX_ALL);
    while(!MemCfg_getInitStatus(MEMCFG_SECT_MSGX_ALL));

    /* 3. Phân quyền GS RAM chuẩn TI DriverLib:
     *    - GS0: CPU1 làm chủ ghi (Khung cảm biến CPU1 -> CPU2)
     *    - GS1..GS15: CPU2 làm chủ ghi (Nghiệm định vị & Không gian chạy CPU2) */
    MemCfg_setGSRAMControllerSel(MEMCFG_SECT_GS0, MEMCFG_GSRAMCONTROLLER_CPU1);
    MemCfg_setGSRAMControllerSel(MEMCFG_SECT_GS1 | MEMCFG_SECT_GS2 | MEMCFG_SECT_GS3 | 
                                MEMCFG_SECT_GS4 | MEMCFG_SECT_GS5 | MEMCFG_SECT_GS6 | 
                                MEMCFG_SECT_GS7 | MEMCFG_SECT_GS8 | MEMCFG_SECT_GS9 | 
                                MEMCFG_SECT_GS10 | MEMCFG_SECT_GS11 | MEMCFG_SECT_GS12 | 
                                MEMCFG_SECT_GS13 | MEMCFG_SECT_GS14 | MEMCFG_SECT_GS15, MEMCFG_GSRAMCONTROLLER_CPU2);

    /* 4. Xóa sạch vùng Shared Memory CPU1 sở hữu */
    memset((void *)C2000_SHM_CPU1_TO_CPU2_MSGRAM_PTR, 0, sizeof(C2000_SharedSensorFrame_t));
    memset((void *)C2000_SHM_GS0_SENSOR_PTR,          0, sizeof(C2000_SharedSensorFrame_t));

    /* 5. Đọc trạng thái CPU2 Boot ROM trước khi Boot */
    boot_sts_before = IPC_getBootStatus(IPC_CPU1_L_CPU2_R);
    c2000_scia_print_hex32("1. CPU2 BootStatus TRUOC Boot", boot_sts_before);
    if ((boot_sts_before & 0x00000002U) != 0U) {
        c2000_scia_print_str("   -> Boot ROM Trang thai: SYSTEM_READY (0x02) - CPU2 san sang!\r\n");
    } else {
        c2000_scia_print_str("   -> CHU Y: CPU2 chua SYSTEM_READY (Kiem tra Resume F8 CPU2 trong CCS)!\r\n");
    }

    /* 6. Gọi Device_bootCPU2 khởi động CPU2 vào Flash (Chỉ gọi 1 lần chuẩn TI) */
    c2000_scia_print_str("2. Dang goi Device_bootCPU2(BOOT_FROM_FLASH)...\r\n");
    boot_ret = Device_bootCPU2(C1C2_BROM_BOOTMODE_BOOT_FROM_FLASH);
    c2000_scia_print_hex32("   -> Ket qua Device_bootCPU2 (0=PASS, 1=FAIL)", (uint32_t)boot_ret);

    boot_sts_after = IPC_getBootStatus(IPC_CPU1_L_CPU2_R);
    c2000_scia_print_hex32("3. CPU2 BootStatus SAU Boot ", boot_sts_after);

    /* 7. Đồng bộ 4 bước bằng IPC_sync chuẩn TI DriverLib (có giám sát timeout báo lỗi) */
    c2000_scia_print_str("4. Bat dau bat tay IPC_sync(IPC_CPU1_L_CPU2_R, IPC_FLAG31)...\r\n");

    /* Bước 7a: Set cờ IPC_FLAG31 sang CPU2 */
    IPC_setFlagLtoR(IPC_CPU1_L_CPU2_R, IPC_FLAG31);

    /* Bước 7b: Chờ CPU2 phất cờ IPC_FLAG31 lại */
    while (!IPC_isFlagBusyRtoL(IPC_CPU1_L_CPU2_R, IPC_FLAG31)) {
        if (++sync_count > 500000UL) {
            c2000_scia_print_str("   -> [LOI TIMEOUT Buoc 7b]: CPU2 khong bat IPC_FLAG31! CPU2 chua vao duoc main().\r\n");
            break;
        }
        DEVICE_DELAY_US(10);
    }

    if (sync_count <= 500000UL) {
        /* Bước 7c: ACK cờ từ CPU2 */
        IPC_ackFlagRtoL(IPC_CPU1_L_CPU2_R, IPC_FLAG31);

        /* Bước 7d: Chờ CPU2 ACK cờ của CPU1 */
        sync_count = 0UL;
        while (IPC_isFlagBusyLtoR(IPC_CPU1_L_CPU2_R, IPC_FLAG31)) {
            if (++sync_count > 500000UL) {
                c2000_scia_print_str("   -> [LOI TIMEOUT Buoc 7d]: CPU2 khong ACK co cua CPU1!\r\n");
                break;
            }
            DEVICE_DELAY_US(10);
        }
        if (sync_count <= 500000UL) {
            sync_ok = true;
        }
    }

    if (sync_ok) {
        c2000_scia_print_str("   -> [THANH CONG]: CPU1 & CPU2 da bat tay IPC_sync 100% khoa dong bo!\r\n");
    } else {
        c2000_scia_print_str("   -> [CANH BAO]: Bat tay IPC chua hoan tat. Chuyen sang Fail-Safe san sang.\r\n");
    }

    /* 8. Kiểm tra Magic Number và thông điệp CPU2 gửi qua Message RAM */
    c2000_scia_print_hex32("5. CPU2 Magic tai 0x03F800", C2000_SHM_CPU2_TO_CPU1_MSGRAM_PTR->cpu2_ready_magic);
    c2000_scia_print_uint ("   -> CPU2 Boot Stage", (uint32_t)C2000_SHM_CPU2_TO_CPU1_MSGRAM_PTR->cpu2_boot_stage);
    c2000_scia_print_str  ("   -> CPU2 Status Msg : ");
    c2000_scia_print_str  ((const char *)C2000_SHM_CPU2_TO_CPU1_MSGRAM_PTR->cpu2_status_msg);
    c2000_scia_print_str  ("\r\n");

    /* 9. Self-Test: Bắn thử nghiệm cả 3 chế độ (Reset, Align, Step 5Hz Full) sang CPU2 để đo thời gian thực */
    c2000_scia_print_str("6. Bat dau Self-Test: Do thoi gian thuc thi CPU2 (Reset / Align / Step 5Hz)...\r\n");
    {
        HIL_TxPacket_t test_tx;
        HIL_RxPacket_t test_rx;
        uint32_t t_align_us = 0UL;
        uint32_t t_step_us  = 0UL;

        memset(&test_tx, 0, sizeof(test_tx));
        test_tx.sync_header = HIL_TX_SYNC_HEADER;
        test_tx.step_idx    = 0U;
        test_tx.cmd_mode    = HIL_CMD_RESET;
        test_tx.dt          = 0.01f;
        test_tx.lat_rad     = 0.36163212f;
        c2000_ipc_cpu1_dispatch_to_cpu2(&test_tx, 9.7867f, 0.0f, 0U, &test_rx);

        /* Test 6b: Chạy 1 bước esekf19_align */
        test_tx.step_idx      = 1U;
        test_tx.cmd_mode      = HIL_CMD_ALIGN;
        test_tx.flags_bitmask = 0x0FU;
        test_tx.accel_meas[2] = -9.7867f;
        test_tx.mag_meas[0]   = 0.40f;
        c2000_ipc_cpu1_dispatch_to_cpu2(&test_tx, 9.7867f, 0.0f, 0U, &test_rx);
        t_align_us = (uint32_t)test_rx.t_calc_us;

        /* Test 6c: Chạy 1 bước esekf19_step đầy đủ 4 cảm biến 5Hz (GNSS + Depth + DVL + MAG) */
        test_tx.step_idx      = 2U;
        test_tx.cmd_mode      = HIL_CMD_NAVIGATE;
        test_tx.flags_bitmask = 0x0FU;
        test_tx.gnss_meas[6]  = -999.0f;
        test_tx.dvl_meas[0]   = 1.50f;
        c2000_ipc_cpu1_dispatch_to_cpu2(&test_tx, 9.7867f, 1.50f, 0U, &test_rx);
        t_step_us = (uint32_t)test_rx.t_calc_us;

        c2000_scia_print_hex32("   -> CPU2 Phan hoi Magic   ", C2000_SHM_CPU2_TO_CPU1_MSGRAM_PTR->cpu2_ready_magic);
        c2000_scia_print_uint ("   -> CPU2 Ack Step Idx     ", (uint32_t)C2000_SHM_CPU2_TO_CPU1_MSGRAM_PTR->ack_step_idx);
        c2000_scia_print_uint ("   -> CPU2 Boot Stage       ", (uint32_t)C2000_SHM_CPU2_TO_CPU1_MSGRAM_PTR->cpu2_boot_stage);
        c2000_scia_print_uint ("   -> Thoi gian Align (us)  ", t_align_us);
        c2000_scia_print_uint ("   -> Thoi gian Step 5Hz(us)", t_step_us);
        c2000_scia_print_hex32("   -> Update Status Mask    ", (uint32_t)test_rx.update_status_mask);

        /* Reset sạch lại bộ lọc về Step 0 để sẵn sàng đón dữ liệu từ MATLAB */
        test_tx.step_idx      = 0U;
        test_tx.cmd_mode      = HIL_CMD_RESET;
        test_tx.flags_bitmask = 0U;
        c2000_ipc_cpu1_dispatch_to_cpu2(&test_tx, 9.7867f, 0.0f, 0U, &test_rx);

        if (t_step_us > 0UL && t_step_us < 5000UL && C2000_SHM_CPU2_TO_CPU1_MSGRAM_PTR->cpu2_ready_magic == C2000_SHM_CPU2_READY_MAGIC) {
            c2000_scia_print_str("   -> [SELF-TEST THANH CONG]: CPU2 giai xong esekf19_step trong thoi gian thuc!\r\n");
        } else {
            c2000_scia_print_str("   -> [SELF-TEST CANH BAO]: Kiem tra thoi gian CPU2 hoac trang thai IPC!\r\n");
        }
    }
    c2000_scia_print_str("============================================================\r\n");
    c2000_scia_print_str(">>> BO MACH SAN SANG CHO MATLAB HIL TAI 921600 BPS <<<\r\n\r\n");
}
#endif

#if !defined(CPU1) && !defined(BUILD_CPU1)
void c2000_shared_ipc_init_cpu2(void)
{
    /* 1. Xóa sạch cờ IPC */
    IPC_init(IPC_CPU2_L_CPU1_R);

    /* 2. Ghi checkpoint 1 */
    C2000_SHM_CPU2_TO_CPU1_MSGRAM_PTR->cpu2_boot_stage = 1U;

    /* 3. Khởi tạo bộ lọc ES-EKF 19 trạng thái */
    c2000_esekf_core_init(0.01f, 0.36163212f);

    /* 4. Khởi tạo vùng nhớ phản hồi */
    memset((void *)C2000_SHM_CPU2_TO_CPU1_MSGRAM_PTR, 0, sizeof(C2000_SharedNavState_t));
    C2000_SHM_CPU2_TO_CPU1_MSGRAM_PTR->cpu2_ready_magic = C2000_SHM_CPU2_READY_MAGIC;
    C2000_SHM_CPU2_TO_CPU1_MSGRAM_PTR->active_core_id   = 2U;
    C2000_SHM_CPU2_TO_CPU1_MSGRAM_PTR->cpu2_boot_stage = 2U;
    strncpy((char *)C2000_SHM_CPU2_TO_CPU1_MSGRAM_PTR->cpu2_status_msg, "CPU2: ESEKF INIT OK", 31);

    *C2000_SHM_GS1_NAV_PTR = *C2000_SHM_CPU2_TO_CPU1_MSGRAM_PTR;

    /* 5. Đồng bộ với CPU1 bằng IPC_sync chuẩn TI DriverLib */
    IPC_sync(IPC_CPU2_L_CPU1_R, IPC_FLAG31);

    /* 6. Ghi checkpoint 3 (đã đồng bộ xong) */
    C2000_SHM_CPU2_TO_CPU1_MSGRAM_PTR->cpu2_boot_stage = 3U;
    strncpy((char *)C2000_SHM_CPU2_TO_CPU1_MSGRAM_PTR->cpu2_status_msg, "CPU2: RUNNING 100HZ", 31);
}
#endif

#if defined(CPU1) || defined(BUILD_CPU1)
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
    uint32_t t_start;
    bool ack_ok = false;

    /* 1. Ghi khung dữ liệu cảm biến vào Shared Memory */
    c2000_copy_tx_to_shared_frame(in_pkt, cla_acc_norm, cla_dvl_norm, C2000_SHM_CPU1_TO_CPU2_MSGRAM_PTR);
    c2000_copy_tx_to_shared_frame(in_pkt, cla_acc_norm, cla_dvl_norm, C2000_SHM_GS0_SENSOR_PTR);

    /* 2. Đảm bảo cờ IPC_FLAG0 không bị kẹt trước khi bắn lệnh mới */
    if (IPC_isFlagBusyLtoR(IPC_CPU1_L_CPU2_R, IPC_FLAG0)) {
        IPC_clearFlagLtoR(IPC_CPU1_L_CPU2_R, IPC_FLAG0);
    }

    /* 3. Gửi lệnh sang CPU2 qua IPC_sendCommand chuẩn TI DriverLib */
    IPC_sendCommand(IPC_CPU1_L_CPU2_R,
                    IPC_FLAG0,
                    false,
                    (uint32_t)in_pkt->cmd_mode,
                    (uint32_t)in_pkt->step_idx,
                    (uint32_t)in_pkt->flags_bitmask);

    /* 4. Chờ CPU2 xử lý xong và ACK cờ IPC_FLAG0 bằng CPUTimer0
     *    Ngưỡng chờ tối đa: 9.5 ms (1,900,000 tick tại 200 MHz) */
    t_start = (uint32_t)CPUTimer_getTimerCount(CPUTIMER0_BASE);
    while ((t_start - (uint32_t)CPUTimer_getTimerCount(CPUTIMER0_BASE)) < 1900000UL) {
        if (!IPC_isFlagBusyLtoR(IPC_CPU1_L_CPU2_R, IPC_FLAG0)) {
            ack_ok = true;
            break;
        }
    }

    if (ack_ok) {
        /* Đọc nghiệm từ CPU2 */
        c2000_copy_shared_nav_to_rx(C2000_SHM_CPU2_TO_CPU1_MSGRAM_PTR, crc_err_count, out_pkt);
    } else {
        /* Fail-Safe: Giữ nguyên trạng thái dẫn đường hợp lệ gần nhất từ Shared Memory
         * (TUYỆT ĐỐI KHÔNG xóa align_done hay state_est về 0 để không làm gãy vòng kín!) */
        IPC_clearFlagLtoR(IPC_CPU1_L_CPU2_R, IPC_FLAG0);
        c2000_copy_shared_nav_to_rx(C2000_SHM_CPU2_TO_CPU1_MSGRAM_PTR, crc_err_count, out_pkt);
        out_pkt->step_idx      = in_pkt->step_idx;
        out_pkt->t_calc_us     = 9500.0f;
        out_pkt->max_calc_us   = 9500.0f;
        out_pkt->overrun_count = C2000_SHM_CPU2_TO_CPU1_MSGRAM_PTR->overrun_count + 1UL;
    }
}
#endif

#if !defined(CPU1) && !defined(BUILD_CPU1)
void c2000_ipc_cpu2_poll_and_execute(void)
{
    uint32_t cmd, step_idx, flags_mask;

    /* Đọc lệnh từ CPU1 qua IPC_readCommand chuẩn TI DriverLib */
    if (IPC_readCommand(IPC_CPU2_L_CPU1_R, IPC_FLAG0, false, &cmd, &step_idx, &flags_mask)) {
        C2000_SHM_CPU2_TO_CPU1_MSGRAM_PTR->cpu2_boot_stage = 10U;

        /* 1. Thực thi giải thuật ES-EKF 19 trạng thái trên FPU32+TMU0 */
        c2000_esekf_core_process_shared(C2000_SHM_CPU1_TO_CPU2_MSGRAM_PTR,
                                        C2000_SHM_CPU2_TO_CPU1_MSGRAM_PTR,
                                        2U);
        *C2000_SHM_GS1_NAV_PTR = *C2000_SHM_CPU2_TO_CPU1_MSGRAM_PTR;

        C2000_SHM_CPU2_TO_CPU1_MSGRAM_PTR->cpu2_boot_stage = 20U;

        /* 2. Xác nhận đã giải xong bằng cách ACK cờ IPC_FLAG0 về CPU1 */
        IPC_ackFlagRtoL(IPC_CPU2_L_CPU1_R, IPC_FLAG0);
    }
}
#endif
