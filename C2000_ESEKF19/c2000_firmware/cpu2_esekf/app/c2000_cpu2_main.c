/*
 * c2000_cpu2_esekf_main.c
 *
 * Chương trình Điều hành Chuyên trách trên Nhân 2 (CPU2 Dedicated ES-EKF19 Co-Processor)
 * của vi điều khiển Dual-Core DSP TI C2000 (TMS320F28379D).
 *
 * Nhiệm vụ của Nhân 2 (CPU2):
 *   - Dành 100% tài nguyên tính toán dấu phẩy động FPU32 + bộ tăng tốc lượng giác TMU0 (200 MHz)
 *     cho giải thuật lọc dẫn đường ES-EKF 19 trạng thái (esekf19_align & esekf19_step).
 *   - Nhận gói dữ liệu cảm biến từ Nhân 1 (CPU1) qua Bộ nhớ Dùng chung phần cứng
 *     (CPU1_TO_CPU2_MSGRAM tại 0x0003FC00 & GS0 tại 0x0000C000) khi cờ IPC_FLAG0 bật.
 *   - Đo chính xác thời gian thực thi bằng bộ đếm phần cứng CpuTimer0 (200 MHz),
 *     ghi nghiệm trạng thái 20x1 vào Bộ nhớ Dùng chung (CPU2_TO_CPU1_MSGRAM tại 0x0003F800
 *     & GS1 tại 0x0000D000) và phất cờ IPC_FLAG1 báo hoàn tất về Nhân 1 (CPU1).
 */

#include <stdint.h>
#include "c2000_bsp_sys.h"
#include "c2000_shared_ipc.h"
#include "c2000_esekf_core.h"

int main(void)
{
    /* 0. Sao chép toàn bộ thuật toán ES-EKF (.TI.ramfunc) từ Flash sang RAM (0 wait-state)
     *    Lưu ý: CPU1 đã cấu hình Wait-State (RWAIT=3), Prefetch và cấp nguồn Flash Pump.
     *    CPU2 không truy cập bộ điều khiển Flash để tránh xung đột phần cứng. */
    c2000_bsp_copy_ramfuncs();

    /* 1. Khởi tạo Watchdog và bộ đếm thời gian thực CpuTimer0 (200 MHz) trên Nhân 2 (CPU2) */
    c2000_bsp_init_cpu2();

    /* 2. Khởi tạo bộ lọc ES-EKF 19 trạng thái và ghi cờ CPU2_READY_MAGIC (0xC2000202)
     *    vào Bộ nhớ Dùng chung (0x0003F800 & GS1 0x0000D000) kèm cờ phần cứng IPC_FLAG31 */
    c2000_shared_ipc_init_cpu2();

    /* 3. Vòng lặp thời gian thực chuyên trách trên CPU2:
     *    Đợi cờ IPC_FLAG0 từ CPU1 -> Giải ES-EKF19 trên Shared Memory -> Phất cờ IPC_FLAG1 về CPU1 */
    for (;;) {
        c2000_ipc_cpu2_poll_and_execute();
    }
}
