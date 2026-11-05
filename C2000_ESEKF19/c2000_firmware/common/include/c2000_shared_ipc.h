/*
 * c2000_shared_ipc.h
 *
 * Cơ chế Bộ nhớ Dùng chung Phần cứng (Hardware Shared Memory: CPU1<->CPU2 Message RAM
 * tại 0x0003FC00 / 0x0003F800 & Global Shared RAM GS0/GS1 tại 0x0000C000 / 0x0000D000)
 * và Đồng bộ Liên nhân (Inter-Processor Communication - IpcRegs 0x00050000)
 * giữa Nhân 1 (CPU1: Giao tiếp SCIA + VCU-II CRC + CLA1 Tiền xử lý)
 * và Nhân 2 (CPU2: Chuyên trách giải thuật lọc dẫn đường ES-EKF 19 trạng thái với FPU32 + TMU0).
 */

#ifndef C2000_SHARED_IPC_H
#define C2000_SHARED_IPC_H

#include <stdint.h>
#include "c2000_hw_regs.h"
#include "c2000_hil_protocol.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Cờ phần cứng IpcRegs (0x00050000) điều phối đồng bộ 2 nhân CPU1 <-> CPU2 */
#define C2000_IPC_FLAG_CPU1_TO_CPU2_REQ   (1UL << 0)   /* IPC_FLAG0 : CPU1 báo đã ghi xong gói cảm biến vào Shared Memory */
#define C2000_IPC_FLAG_CPU2_TO_CPU1_DONE  (1UL << 1)   /* IPC_FLAG1 : CPU2 báo đã giải xong ES-EKF19 và ghi nghiệm vào Shared Memory */
#define C2000_IPC_FLAG_CPU2_ONLINE        (1UL << 31)  /* IPC_FLAG31: CPU2 báo đã khởi động xong và sẵn sàng nhận lệnh */

#define C2000_SHM_CPU1_FRAME_MAGIC        0xC10055AAUL
#define C2000_SHM_CPU2_READY_MAGIC        0xC2000202UL

/*
 * Khung dữ liệu Cảm biến đặt trong Bộ nhớ Dùng chung (CPU1 -> CPU2)
 * Địa chỉ vật lý:
 *   - CPU1_TO_CPU2_MSGRAM : 0x0003FC00 (Dual-Port Message RAM: CPU1 R/W, CPU2 R)
 *   - SHM_GS0_BASE        : 0x0000C000 (Global Shared RAM GS0: MSEL_GS0 = 0 -> CPU1 R/W, CPU2 R)
 */
typedef struct {
    uint32_t frame_magic;           /* 0xC10055AAUL xác nhận khung dữ liệu hợp lệ */
    uint32_t step_idx;              /* Chỉ số bước thời gian k (100 Hz) */
    uint16_t cmd_mode;              /* 0: Reset, 1: Align, 2: Navigate */
    uint16_t flags_bitmask;         /* Bit0:GNSS, Bit1:Depth, Bit2:DVL, Bit3:MAG, Bit4:LockCalib, Bit5:InjectYaw */
    float    gyro_meas[3];          /* Vận tốc góc IMU đã qua CLA1 kiểm tra (rad/s) */
    float    accel_meas[3];         /* Gia tốc riêng IMU đã qua CLA1 kiểm tra (m/s^2) */
    float    mag_meas[3];           /* Từ trường 3 trục khung thân (Gauss) */
    float    gnss_meas[7];          /* [pN, pE, pD, vN, vE, vD, yaw_gnss] */
    float    depth_meas;            /* Độ sâu áp kế Bar10XT (m) */
    float    dvl_meas[3];           /* Vận tốc DVL A125 khung cảm biến (m/s) */
    float    dt;                    /* Chu kỳ lấy mẫu (0.01 s) */
    float    lat_rad;               /* Vĩ độ địa lý (rad) */
    float    inject_yaw_rad;        /* Góc lệch hướng bơm vào EKF khi lặn (rad) */
    float    cla_acc_norm;          /* Chuẩn gia tốc |f_b| do CLA1 tiền xử lý */
    float    cla_dvl_norm;          /* Chuẩn vận tốc |v_dvl| do CLA1 tiền xử lý */
    uint32_t ipc_timestamp_start;   /* Giá trị bộ đếm IPCCOUNTERL lúc CPU1 đẩy sang CPU2 */
} C2000_SharedSensorFrame_t;

/*
 * Khung nghiệm Dẫn đường ES-EKF 19 trạng thái đặt trong Bộ nhớ Dùng chung (CPU2 -> CPU1)
 * Địa chỉ vật lý:
 *   - CPU2_TO_CPU1_MSGRAM : 0x0003F800 (Dual-Port Message RAM: CPU2 R/W, CPU1 R)
 *   - SHM_GS1_BASE        : 0x0000D000 (Global Shared RAM GS1: MSEL_GS1 = 1 -> CPU2 R/W, CPU1 R)
 */
typedef struct {
    uint32_t cpu2_ready_magic;      /* 0xC2000202UL xác nhận CPU2 đang thực thi */
    uint32_t ack_step_idx;          /* Bước thời gian k vừa được CPU2 giải xong */
    uint16_t align_done;            /* 1 nếu đã hoàn tất căn chỉnh tĩnh ban đầu */
    uint16_t update_status_mask;    /* Bitmask trạng thái chấp nhận đo lường [GNSS, Depth, DVL, MAG] */
    uint16_t active_core_id;        /* 2 = Giải trên CPU2 qua Shared Memory + IPC */
    uint16_t reserved_pad;
    float    state_est[20];         /* Nghiệm trạng thái danh định 20 chiều từ ES-EKF19 */
    float    nis_values[4];         /* Giá trị thống kê kiểm định Chi-square NIS [GNSS, Depth, DVL, MAG] */
    float    t_calc_cpu2_us;        /* Thời gian CPU2 giải ES-EKF19 đo bằng CpuTimer0/IPCCOUNTERL (us) */
    float    max_calc_cpu2_us;      /* Thời gian cực đại từ đầu phiên (us) */
    uint32_t overrun_count;         /* Số chu kỳ vượt quá 10,000 us (yêu cầu = 0) */
    uint32_t ipc_timestamp_done;    /* Giá trị bộ đếm IPCCOUNTERL lúc CPU2 hoàn tất */
} C2000_SharedNavState_t;

/* Con trỏ truy cập trực tiếp vào vùng Shared Memory phần cứng của TMS320F28379D */
#ifdef __TMS320C28XX__
#define C2000_SHM_CPU1_TO_CPU2_MSGRAM_PTR  ((volatile C2000_SharedSensorFrame_t *)(uintptr_t)CPU1_TO_CPU2_MSGRAM_BASE)
#define C2000_SHM_CPU2_TO_CPU1_MSGRAM_PTR  ((volatile C2000_SharedNavState_t *)(uintptr_t)CPU2_TO_CPU1_MSGRAM_BASE)
#define C2000_SHM_GS0_SENSOR_PTR           ((volatile C2000_SharedSensorFrame_t *)(uintptr_t)SHM_GS0_CPU1_TO_CPU2_BASE)
#define C2000_SHM_GS1_NAV_PTR              ((volatile C2000_SharedNavState_t *)(uintptr_t)SHM_GS1_CPU2_TO_CPU1_BASE)
#endif

/* Khởi tạo phân quyền Shared Memory GSxMSEL, Message RAM và đánh thức CPU2 từ CPU1 */
void c2000_shared_ipc_init_cpu1(void);

/* Khởi tạo phía Nhân 2 (CPU2): Ghi cờ sẵn sàng vào Shared Memory và bật IPC_FLAG31 */
void c2000_shared_ipc_init_cpu2(void);

/*
 * Nhân 1 (CPU1) đẩy khung cảm biến vào Shared Memory (0x0003FC00 & GS0 0x0000C000),
 * phất cờ phần cứng IPC_FLAG0 đánh thức Nhân 2 (CPU2), nhận kết quả từ Shared Memory
 * (0x0003F800 & GS1 0x0000D000) khi IPC_FLAG1 bật và đóng gói sang HIL_RxPacket_t.
 */
void c2000_ipc_cpu1_dispatch_to_cpu2(const HIL_TxPacket_t *in_pkt,
                                     float cla_acc_norm,
                                     float cla_dvl_norm,
                                     uint16_t crc_err_count,
                                     HIL_RxPacket_t *out_pkt);

/*
 * Nhân 2 (CPU2) lắng nghe cờ phần cứng IPC_FLAG0 từ CPU1, đọc gói cảm biến từ Shared Memory,
 * thực thi thuật toán ES-EKF 19 trạng thái bằng FPU32 + TMU0, ghi nghiệm 20x1 vào Shared Memory
 * và phất cờ IPC_FLAG1 báo hoàn tất về CPU1.
 */
void c2000_ipc_cpu2_poll_and_execute(void);

#ifdef __cplusplus
}
#endif

#endif /* C2000_SHARED_IPC_H */
