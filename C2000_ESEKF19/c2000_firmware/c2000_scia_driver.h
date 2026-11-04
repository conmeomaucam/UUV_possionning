/*
 * c2000_scia_driver.h
 *
 * Trình điều khiển ngoại vi UART tốc độ cao SCIA (16-level Hardware FIFO)
 * trên kênh USB-UART XDS100v2 (GPIO42/GPIO43 - COM17) của LAUNCHXL-F28379D.
 *
 * Hỗ trợ:
 *   - Tốc độ cao 921600 bps (BRR = 26 @ LSPCLK = 200 MHz, truyền 104 bytes chỉ mất 1.12 ms,
 *     triệt tiêu hoàn toàn hiện tượng lệch tần số Hz giữa MATLAB và C2000 ở chu kỳ 100 Hz = 10 ms)
 *   - Tự động tương thích ngược 115200 bps (BRR = 216 @ LSPCLK = 200 MHz) trước khi khóa phiên.
 */

#ifndef C2000_SCIA_DRIVER_H
#define C2000_SCIA_DRIVER_H

#include <stdint.h>
#include "c2000_hw_regs.h"

#ifdef __cplusplus
extern "C" {
#endif

#define C2000_SCIA_BRR_921600   26U   /* 200,000,000 / (27 * 8) = 925,925 bps (sai số 0.47%) */
#define C2000_SCIA_BRR_115200   216U  /* 200,000,000 / (217 * 8) = 115,207 bps (sai số 0.006%) */

/* Khởi tạo chân GPIO42/43 và bộ đệm phần cứng 16-level FIFO của SCIA ở tốc độ 921600 bps */
void c2000_scia_init(void);

/* Đổi tốc độ Baudrate của SCIA theo giá trị thanh ghi BRR (26 = 921600 bps, 216 = 115200 bps) */
void c2000_scia_set_brr(uint16_t brr_val);

/* Khóa cố định Baudrate sau khi đã bắt tay thành công gói 0x55AA đầu tiên */
void c2000_scia_lock_baud(void);

/* Đọc 1 byte từ RX FIFO (tự động dò 921600 / 115200 bps nếu chưa khóa phiên) */
uint16_t c2000_scia_read_byte(void);

/* Đọc trọn vẹn 1 khung 104 bytes có đồng bộ Header 0x55 0xAA */
void c2000_scia_read_sync_frame(uint16_t *rx_buf, uint16_t frame_len);

/* Ghi mảng byte ra TX FIFO 16-level tốc độ cao */
void c2000_scia_write_frame(const uint16_t *tx_buf, uint16_t frame_len);

#ifdef __cplusplus
}
#endif

#endif /* C2000_SCIA_DRIVER_H */
