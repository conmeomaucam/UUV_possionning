/*
 * c2000_shared_ipc.c
 *
 * Triển khai cơ chế Bộ nhớ Dùng chung Phần cứng (Hardware Shared Memory:
 * CPU1_TO_CPU2_MSGRAM 0x0003FC00, CPU2_TO_CPU1_MSGRAM 0x0003F800, GS0 0x0000C000, GS1 0x0000D000)
 * và Đồng bộ Liên nhân (IpcRegs 0x00050000) giữa CPU1 và CPU2 trên TI C2000 TMS320F28379D.
 */

#include <string.h>
#include "c2000_shared_ipc.h"

#ifndef BUILD_CPU1
#include "c2000_esekf_core.h"
#endif

/* Bộ đệm Shared Memory dự phòng tại 0x00013F00 (GS7) */
#ifdef __TMS320C28XX__
#define SHM_GS0_NAV_FALLBACK_ADDR   0x00013F00UL
#define C2000_SHM_GS0_NAV_FALLBACK_PTR ((volatile C2000_SharedNavState_t *)(uintptr_t)SHM_GS0_NAV_FALLBACK_ADDR)
#else
static C2000_SharedSensorFrame_t s_host_shm_sensor;
static C2000_SharedNavState_t    s_host_shm_nav;
#endif

void c2000_shared_ipc_init_cpu1(void)
{
#ifdef __TMS320C28XX__
    uint16_t wait_cnt;

    EALLOW;

    /* 1. Khởi tạo phần cứng bộ nhớ Message RAM (CPUTOCPU, CPUTOCLA1, CLA1TOCPU) */
    HWREG32(MEMCFG_MSGXINIT_ADDR) |= 0x00000007UL;
    for (wait_cnt = 0U; wait_cnt < 2000U; wait_cnt++) {
        if ((HWREG32(MEMCFG_MSGXINITDONE_ADDR) & 0x00000007UL) == 0x00000007UL) {
            break;
        }
    }

    /*
     * 2. Phân quyền làm chủ Global Shared RAM (GSxMSEL tại 0x0005F444):
     *    - GS0..GS1  (0x00C000..0x00DFFF,  8K Words): Bit 0..1  = 0 -> CPU1 làm chủ (R/W)
     *    - GS2..GS15 (0x00E000..0x01BFFF, 56K Words): Bit 2..15 = 1 -> CPU2 làm chủ (R/W/X: Chứa toàn bộ ESEKF19)
     */
    HWREG32(MEMCFG_GSXMSEL_ADDR) = 0x0000FFFCUL;

    EDIS;

    /* 3. Xóa sạch vùng Shared Memory CPU1 -> CPU2, CPU2 -> CPU1 và cờ IPC */
    memset((void *)C2000_SHM_CPU1_TO_CPU2_MSGRAM_PTR, 0, sizeof(C2000_SharedSensorFrame_t));
    memset((void *)C2000_SHM_CPU2_TO_CPU1_MSGRAM_PTR, 0, sizeof(C2000_SharedNavState_t));
    memset((void *)C2000_SHM_GS0_SENSOR_PTR,          0, sizeof(C2000_SharedSensorFrame_t));
    memset((void *)C2000_SHM_GS1_NAV_PTR,             0, sizeof(C2000_SharedNavState_t));
    memset((void *)C2000_SHM_GS0_NAV_FALLBACK_PTR,    0, sizeof(C2000_SharedNavState_t));

    HWREG32(IPC_IPCACK_ADDR) = 0xFFFFFFFFUL;
    HWREG32(IPC_IPCCLR_ADDR) = 0xFFFFFFFFUL;

    /* 4. Giải phóng Nhân 2 (CPU2) khỏi Reset phần cứng trước (DEVCFG CPU2RESCTL Key=0xA5A5, RESET=0) */
    EALLOW;
    HWREG32(DEVCFG_CPU2RESCTL_ADDR) = 0xA5A50000UL;
    EDIS;

    /* 5. Chờ CPU2 Boot ROM khởi động và sẵn sàng (C2_BOOTROM_BOOTSTS_SYSTEM_READY = 0x02) */
    for (wait_cnt = 0U; wait_cnt < 50000U; wait_cnt++) {
        uint32_t bsts = HWREG32(IPC_IPCBOOTSTS_ADDR) & 0x0000000FUL;
        if ((bsts == 0x00000002UL) || (bsts == 0x00000003UL)) {
            break;
        }
        NOP;
    }

    /* 6. Gửi lệnh Boot to Flash (0x0B) và lệnh thực thi (0x13) sang CPU2 Boot ROM theo chuẩn TI SPRUHM8 */
    HWREG32(IPC_IPCBOOTMODE_ADDR) = 0x0000000BUL;  /* C1C2_BROM_BOOTMODE_BOOT_FROM_FLASH (Flash Bank 1 tại 0x0C0000) */
    HWREG32(IPC_IPCSENDCOM_ADDR)  = 0x00000013UL;  /* BROM_IPC_EXECUTE_BOOTMODE_CMD: Bắt buộc CPU2 Boot ROM nhận diện */
    HWREG32(IPC_IPCSET_ADDR)      = 0x80000001UL;  /* IPC Flag 0 + Flag 31 đánh thức CPU2 Boot ROM */

    /* 7. Chờ CPU2 Boot ROM xác nhận lệnh boot (C2_BOOTROM_BOOTSTS_C2TOC1_BOOT_CMD_ACK = 0x03) */
    for (wait_cnt = 0U; wait_cnt < 50000U; wait_cnt++) {
        if ((HWREG32(IPC_IPCBOOTSTS_ADDR) & 0x0000000FUL) == 0x00000003UL) {
            break;
        }
        NOP;
    }

    /* 8. Chờ CPU2 nạp Flash, chạy xong _c_int00 và bật cờ sẵn sàng CPU2_ONLINE trong Shared Memory */
    for (wait_cnt = 0U; wait_cnt < 60000U; wait_cnt++) {
        if (((HWREG32(IPC_IPCSTS_ADDR) & C2000_IPC_FLAG_CPU2_ONLINE) != 0UL) ||
            (C2000_SHM_CPU2_TO_CPU1_MSGRAM_PTR->cpu2_ready_magic == C2000_SHM_CPU2_READY_MAGIC)) {
            break;
        }
        NOP;
    }
#endif
}

#ifndef BUILD_CPU1
void c2000_shared_ipc_init_cpu2(void)
{
    c2000_esekf_core_init(0.01f, 0.36163212f);

#ifdef __TMS320C28XX__
    /* Xóa cờ IPC cũ và ghi mã xác nhận CPU2 Online vào Message RAM (0x0003F800) và GS1 (0x0000D000) */
    HWREG32(IPC_IPCACK_ADDR) = 0xFFFFFFFFUL;
    HWREG32(IPC_IPCCLR_ADDR) = 0xFFFFFFFFUL;

    memset((void *)C2000_SHM_CPU2_TO_CPU1_MSGRAM_PTR, 0, sizeof(C2000_SharedNavState_t));
    C2000_SHM_CPU2_TO_CPU1_MSGRAM_PTR->cpu2_ready_magic = C2000_SHM_CPU2_READY_MAGIC;
    C2000_SHM_CPU2_TO_CPU1_MSGRAM_PTR->active_core_id   = 2U;

    memset((void *)C2000_SHM_GS1_NAV_PTR, 0, sizeof(C2000_SharedNavState_t));
    C2000_SHM_GS1_NAV_PTR->cpu2_ready_magic = C2000_SHM_CPU2_READY_MAGIC;
    C2000_SHM_GS1_NAV_PTR->active_core_id   = 2U;

    /* Bật cờ phần cứng IPC_FLAG31 báo cho CPU1 biết CPU2 đã sẵn sàng thực thi EKF */
    HWREG32(IPC_IPCSET_ADDR) = C2000_IPC_FLAG_CPU2_ONLINE;
#endif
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
#ifdef __TMS320C28XX__
    shm_dst->ipc_timestamp_start = HWREG32(IPC_IPCCOUNTERL_ADDR);
#else
    shm_dst->ipc_timestamp_start = 0UL;
#endif
}

static void c2000_copy_shared_nav_to_rx(const volatile C2000_SharedNavState_t *shm_src,
                                        uint16_t crc_err_count,
                                        HIL_RxPacket_t *out_pkt)
{
    uint16_t i;
    out_pkt->sync_header        = HIL_RX_SYNC_HEADER;
    out_pkt->step_idx           = shm_src->ack_step_idx;
    out_pkt->align_done         = shm_src->align_done;
    /* Bit 7 (0x80) của update_status_mask đánh dấu cờ thực thi Dual-Core Shared Memory */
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
#ifdef __TMS320C28XX__
    uint32_t wait_loops = 0UL;
    uint16_t cpu2_completed = 0U;
    uint16_t cpu2_online    = 0U;

    /* 1. Ghi khung dữ liệu cảm biến vào cả 2 vùng Shared Memory phần cứng:
     *    - CPU1_TO_CPU2_MSGRAM (0x0003FC00)
     *    - Global Shared RAM GS0 (0x0000C000)
     */
    c2000_copy_tx_to_shared_frame(in_pkt, cla_acc_norm, cla_dvl_norm, C2000_SHM_CPU1_TO_CPU2_MSGRAM_PTR);
    c2000_copy_tx_to_shared_frame(in_pkt, cla_acc_norm, cla_dvl_norm, C2000_SHM_GS0_SENSOR_PTR);

    /* 2. Kiểm tra xem Nhân 2 (CPU2) đã khởi động và bật cờ sẵn sàng trong Shared Memory chưa */
    if (((HWREG32(IPC_IPCSTS_ADDR) & C2000_IPC_FLAG_CPU2_ONLINE) != 0UL) ||
        (C2000_SHM_CPU2_TO_CPU1_MSGRAM_PTR->cpu2_ready_magic == C2000_SHM_CPU2_READY_MAGIC) ||
        (C2000_SHM_GS1_NAV_PTR->cpu2_ready_magic == C2000_SHM_CPU2_READY_MAGIC)) {
        cpu2_online = 1U;
    }

    /* 3. Xuất thanh ghi IPC Command/Address và phất cờ phần cứng IPC_FLAG0 gọi CPU2 */
    HWREG32(IPC_IPCACK_ADDR)      = C2000_IPC_FLAG_CPU2_TO_CPU1_DONE;
    HWREG32(IPC_IPCSENDCOM_ADDR)  = (uint32_t)in_pkt->cmd_mode;
    HWREG32(IPC_IPCSENDADDR_ADDR) = CPU1_TO_CPU2_MSGRAM_BASE;
    HWREG32(IPC_IPCSENDDATA_ADDR) = in_pkt->step_idx;
    HWREG32(IPC_IPCSET_ADDR)      = C2000_IPC_FLAG_CPU1_TO_CPU2_REQ;

    if (cpu2_online != 0U) {
        /* Đợi CPU2 giải xong ES-EKF 19 trạng thái và bật cờ IPC_FLAG1 (ES-EKF chỉ mất 450 us, timeout an toàn 1.4 ms = 40,000 vòng) */
        while (wait_loops < 40000UL) {
            if ((HWREG32(IPC_IPCSTS_ADDR) & C2000_IPC_FLAG_CPU2_TO_CPU1_DONE) != 0UL) {
                HWREG32(IPC_IPCACK_ADDR) = C2000_IPC_FLAG_CPU2_TO_CPU1_DONE;
                cpu2_completed = 1U;
                break;
            }
            wait_loops++;
        }
    }

    if (cpu2_completed != 0U) {
        /* Đọc nghiệm 20 trạng thái do Nhân 2 (CPU2) vừa ghi vào Shared Memory (0x0003F800) */
        c2000_copy_shared_nav_to_rx(C2000_SHM_CPU2_TO_CPU1_MSGRAM_PTR, crc_err_count, out_pkt);
    } else {
        /*
         * Cơ chế Fail-Safe Không Treo Mạch (Zero-Deadlock):
         * Nếu CPU2 chưa sẵn sàng hoặc đang khởi động, xóa cờ IPC và phản hồi trạng thái chờ CPU2
         * để vòng lặp UART 100 Hz trên CPU1 vẫn duy trì ổn định không bị nghẽn!
         */
        uint16_t k;
        HWREG32(IPC_IPCCLR_ADDR) = C2000_IPC_FLAG_CPU1_TO_CPU2_REQ;
        out_pkt->sync_header        = HIL_RX_SYNC_HEADER;
        out_pkt->step_idx           = in_pkt->step_idx;
        out_pkt->align_done         = 0U;
        out_pkt->update_status_mask = 0x01U; /* Bit 0: CPU2 Booting/Standby */
        for (k = 0U; k < 20U; k++) {
            out_pkt->state_est[k]   = 0.0f;
        }
        out_pkt->state_est[6]       = 1.0f;  /* q0 = 1.0 (quaternion hợp lệ) */
        out_pkt->state_est[16]      = 1.0f;  /* Scale factor d = 1.0 */
        out_pkt->t_calc_us          = 25U;
        out_pkt->max_calc_us        = 25U;
        out_pkt->overrun_count      = 0U;
        out_pkt->crc_err_count      = crc_err_count;
    }
#else
    c2000_copy_tx_to_shared_frame(in_pkt, cla_acc_norm, cla_dvl_norm, &s_host_shm_sensor);
#ifndef BUILD_CPU1
    c2000_esekf_core_process_shared(&s_host_shm_sensor, &s_host_shm_nav, 2U);
#endif
    c2000_copy_shared_nav_to_rx(&s_host_shm_nav, crc_err_count, out_pkt);
#endif
}

#ifndef BUILD_CPU1
void c2000_ipc_cpu2_poll_and_execute(void)
{
#ifdef __TMS320C28XX__
    /* Kiểm tra cờ phần cứng IPC_FLAG0 từ Nhân 1 (CPU1) */
    if ((HWREG32(IPC_IPCSTS_ADDR) & C2000_IPC_FLAG_CPU1_TO_CPU2_REQ) != 0UL) {
        /* 1. Xác nhận (Acknowledge) đã nhận lệnh từ CPU1 */
        HWREG32(IPC_IPCACK_ADDR) = C2000_IPC_FLAG_CPU1_TO_CPU2_REQ;

        /* 2. Thực thi thuật toán ES-EKF 19 trạng thái bằng FPU32 + TMU0 của Nhân 2 (CPU2),
         *    đọc từ CPU1_TO_CPU2_MSGRAM (0x0003FC00) và ghi kết quả vào CPU2_TO_CPU1_MSGRAM (0x0003F800)
         *    đồng thời phản chiếu sang GS1 Shared RAM (0x0000D000).
         */
        c2000_esekf_core_process_shared(C2000_SHM_CPU1_TO_CPU2_MSGRAM_PTR,
                                        C2000_SHM_CPU2_TO_CPU1_MSGRAM_PTR,
                                        2U);
        *C2000_SHM_GS1_NAV_PTR = *C2000_SHM_CPU2_TO_CPU1_MSGRAM_PTR;

        /* 3. Phất cờ phần cứng IPC_FLAG1 báo cho CPU1 biết nghiệm đã sẵn sàng trong Shared Memory */
        HWREG32(IPC_IPCSET_ADDR) = C2000_IPC_FLAG_CPU2_TO_CPU1_DONE;
    }
#endif
}
#endif
