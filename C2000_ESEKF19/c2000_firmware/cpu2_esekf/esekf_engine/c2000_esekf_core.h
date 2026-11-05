/*
 * c2000_esekf_core.h
 *
 * Module Lõi Toán học Lọc dẫn đường ES-EKF 19 trạng thái (Error-State Extended Kalman Filter)
 * thực thi bằng bộ đồng xử lý dấu phẩy động FPU32 + bộ tăng tốc lượng giác TMU0 trên C2000.
 *
 * Hỗ trợ đọc trực tiếp gói cảm biến từ Bộ nhớ Dùng chung (Shared Memory: CPU1TOCPU2 MsgRAM / GS0)
 * và xuất nghiệm trạng thái 20x1 + thống kê thời gian thực thi sang Bộ nhớ Dùng chung
 * (CPU2TOCPU1 MsgRAM / GS1).
 */

#ifndef C2000_ESEKF_CORE_H
#define C2000_ESEKF_CORE_H

#include <stdint.h>
#include "c2000_shared_ipc.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Khởi tạo toàn bộ cấu trúc dữ liệu, ma trận hiệp phương sai P(19x19), Q(19x19) của bộ lọc */
void c2000_esekf_core_init(float dt, float lat_rad);

/*
 * Thực thi 1 chu kỳ lọc ES-EKF 19 trạng thái (100 Hz) trên dữ liệu từ Shared Memory:
 *   - Đọc khung cảm biến từ shm_in (CPU1_TO_CPU2_MSGRAM / GS0)
 *   - Thực thi căn chỉnh tĩnh esekf19_align() hoặc dự đoán/cập nhật esekf19_step()
 *   - Đo chính xác số chu kỳ xung nhịp phần cứng (CpuTimer0 / IPCCOUNTERL @ 200 MHz)
 *   - Ghi nghiệm trạng thái 20x1 và thống kê thời gian thực thi sang shm_out (CPU2_TO_CPU1_MSGRAM / GS1)
 */
void c2000_esekf_core_process_shared(const volatile C2000_SharedSensorFrame_t *shm_in,
                                     volatile C2000_SharedNavState_t *shm_out,
                                     uint16_t core_id);

#ifdef __cplusplus
}
#endif

#endif /* C2000_ESEKF_CORE_H */
