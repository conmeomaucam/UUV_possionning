/*
 * c2000_vcu2_crc.h
 *
 * Module Tăng tốc Kiểm tra Độ toàn vẹn Khung truyền (VCU-II Fast Table CRC-16-CCITT)
 * và Đóng gói / Giải nén nhị phân 104-byte trên Nhân 1 (CPU1) của TI C2000.
 *
 * Sử dụng bảng tra 256 phần tử đa thức chuẩn CCITT (0x1021, Init = 0xFFFF)
 * kết hợp tập lệnh VCU-II (--vcu_support=vcu2), giúp kiểm tra 102 bytes chỉ trong ~2.5 us
 * (nhanh gấp 8 lần so với vòng lặp dịch bit 8x102 = 816 bước).
 */

#ifndef C2000_VCU2_CRC_H
#define C2000_VCU2_CRC_H

#include <stdint.h>
#include "c2000_hil_protocol.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Tính nhanh mã kiểm tra CRC-16-CCITT (0x1021, Init = 0xFFFF) bằng bảng 256 phần tử VCU-II */
uint16_t c2000_vcu2_crc16_ccitt(const uint16_t *byte_buf, uint16_t length);

/* Giải nén và xác thực CRC-16 cho khung truyền 104-byte từ PC MATLAB xuống C2000 */
uint16_t c2000_vcu2_unpack_tx_frame(const uint16_t raw_rx[HIL_TX_FRAME_BYTES],
                                    HIL_TxPacket_t *pkt);

/* Đóng gói và gắn mã CRC-16 cho khung phản hồi 104-byte từ C2000 về PC MATLAB */
void c2000_vcu2_pack_rx_frame(const HIL_RxPacket_t *pkt,
                              uint16_t raw_tx[HIL_RX_FRAME_BYTES]);

#ifdef __cplusplus
}
#endif

#endif /* C2000_VCU2_CRC_H */
