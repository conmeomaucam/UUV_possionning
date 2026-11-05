/*
 * c2000_bsp_sys.h
 *
 * Module Hệ thống & Xung nhịp (Board Support Package - BSP) cho TI C2000 TMS320F28379D:
 *   - Cấu hình PLL 200 MHz từ bộ dao động nội INTOSC2 (10 MHz)
 *   - Bật xung nhịp ngoại vi (CpuTimer0, SCIA, CLA1, VCU-II)
 *   - Khởi tạo bộ định thời phần cứng 32-bit CpuTimer0 (200 MHz, độ phân giải 5 ns)
 *   - Điều khiển đèn LED Xanh (LD2 - GPIO31) và LED Đỏ (LD3 - GPIO34) trên LAUNCHXL-F28379D
 */

#ifndef C2000_BSP_SYS_H
#define C2000_BSP_SYS_H

#include <stdint.h>
#include "c2000_hw_regs.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Khởi tạo hệ thống cho Nhân 1 (CPU1): PLL 200 MHz, GPIO LED, CpuTimer0, CLA1/SCIA Clocks */
void c2000_bsp_init_cpu1(void);

/* Khởi tạo hệ thống cho Nhân 2 (CPU2): Watchdog, CpuTimer0 200 MHz */
void c2000_bsp_init_cpu2(void);

/* Bật sáng LED Xanh LD2 (GPIO31 Active-Low) khi bắt đầu chu kỳ tính toán */
void c2000_bsp_led_blue_on(void);

/* Tắt LED Xanh LD2 và đảo trạng thái LED Đỏ LD3 (GPIO34) mỗi 10 chu kỳ */
void c2000_bsp_led_step_complete(uint32_t step_idx);

/* Nháy đèn LED báo hiệu khởi động Firmware thành công */
void c2000_bsp_blink_startup_leds(uint16_t toggle_count);

/* Sao chép toàn bộ section .TI.ramfunc từ Flash (LOAD) sang RAM (RUN).
 * BẮT BUỘC gọi đầu tiên trong main() trước mọi hàm nằm trong .TI.ramfunc. */
void c2000_bsp_copy_ramfuncs(void);

/* Cấu hình Flash: RWAIT = 3 @ 200 MHz, bật Prefetch + Data Cache (chạy từ RAM). */
void c2000_bsp_init_flash(void);

#ifdef __cplusplus
}
#endif

#endif /* C2000_BSP_SYS_H */
