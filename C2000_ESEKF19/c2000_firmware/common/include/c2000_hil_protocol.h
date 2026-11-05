/*
 * c2000_hil_protocol.h
 *
 * Giao thức truyền thông nhị phân tốc độ cao (Binary UART/SCI Protocol)
 * phục vụ kiểm thử vòng kín Hardware-in-the-Loop (Closed-Loop HIL) ở tần số 100 Hz
 * giữa PC MATLAB và DSP TI C2000 (TMS320F28379D).
 *
 * Hỗ trợ đầy đủ:
 *   - Truyền số đo cảm biến 100 Hz / 5 Hz (IMU, DVL, Depth, GNSS, MAG)
 *   - Cờ điều khiển khóa hiệu chuẩn khi lặn (Bit 4 = 0x10)
 *   - Bơm sai số góc hướng khi lặn (Fault Injection: Bit 5 = 0x20 + inject_yaw_rad)
 *     đồng bộ 100% với kịch bản TEST/run_simulink_remus100_esekf.m
 */

#ifndef C2000_HIL_PROTOCOL_H
#define C2000_HIL_PROTOCOL_H

#include <stdint.h>
#include <string.h>

#ifdef __cplusplus
extern "C" {
#endif

#define HIL_TX_SYNC_HEADER      0xAA55U   /* PC MATLAB -> C2000 (Little-Endian: 0x55, 0xAA) */
#define HIL_RX_SYNC_HEADER      0x55AAU   /* C2000 -> PC MATLAB (Little-Endian: 0xAA, 0x55) */

#define HIL_TX_FRAME_BYTES      104U      /* Kích thước khung truyền xuống C2000 (bytes) */
#define HIL_RX_FRAME_BYTES      104U      /* Kích thước khung phản hồi về PC (bytes)     */

#define HIL_CMD_RESET           0U        /* Khởi tạo lại toàn bộ trạng thái bộ lọc & bộ đếm */
#define HIL_CMD_ALIGN           1U        /* Thực thi căn chỉnh tĩnh esekf19_align()         */
#define HIL_CMD_NAVIGATE        2U        /* Thực thi lọc dẫn đường esekf19_step() 100 Hz    */

#define HIL_DEADLINE_US         10000.0f  /* Chu kỳ 100 Hz = 10,000 us */

typedef struct {
    uint16_t sync_header;       /* Bytes 0..1   : 0xAA55 */
    uint32_t step_idx;          /* Bytes 2..5   : Chỉ số bước mô phỏng k */
    uint16_t cmd_mode;          /* Byte  6      : 0: Reset, 1: Align, 2: Navigate */
    uint16_t flags_bitmask;     /* Byte  7      : Bit0:GNSS, Bit1:Depth, Bit2:DVL, Bit3:MAG, Bit4:LockCalib, Bit5:InjectYaw */
    float    gyro_meas[3];      /* Bytes 8..19  : Vận tốc góc IMU (rad/s) */
    float    accel_meas[3];     /* Bytes 20..31 : Gia tốc kế IMU (m/s^2) */
    float    mag_meas[3];       /* Bytes 32..43 : Từ kế 3 trục (Gauss) */
    float    gnss_meas[7];      /* Bytes 44..71 : [pN, pE, pD, vN, vE, vD, yaw_gnss] */
    float    depth_meas;        /* Bytes 72..75 : Độ sâu áp kế (m) */
    float    dvl_meas[3];       /* Bytes 76..87 : Vận tốc DVL khung cảm biến (m/s) */
    float    dt;                /* Bytes 88..91 : Chu kỳ lấy mẫu (0.01 s) */
    float    lat_rad;           /* Bytes 92..95 : Vĩ độ địa lý (rad) */
    float    inject_yaw_rad;    /* Bytes 96..99 : Góc lệch hướng bơm vào EKF khi lặn (rad) */
    uint16_t crc16;             /* Bytes 102..103: Mã kiểm tra CRC-16-CCITT */
} HIL_TxPacket_t;

typedef struct {
    uint16_t sync_header;       /* Bytes 0..1   : 0x55AA */
    uint32_t step_idx;          /* Bytes 2..5   : Phản hồi chỉ số bước k */
    uint16_t align_done;        /* Byte  6      : 1 nếu đã hoàn tất căn chỉnh ban đầu */
    uint16_t update_status_mask;/* Byte  7      : Bitmask trạng thái cập nhật cảm biến [GNSS, Depth, DVL, MAG] */
    float    state_est[20];     /* Bytes 8..87  : Trạng thái ước lượng 20x1 từ ES-EKF trên C2000 */
    float    t_calc_us;         /* Bytes 88..91 : Thời gian thực thi chu kỳ hiện tại đo bằng CpuTimer0 (us) */
    float    max_calc_us;       /* Bytes 92..95 : Thời gian thực thi cực đại từ đầu phiên (us) */
    uint32_t overrun_count;     /* Bytes 96..99 : Số chu kỳ vượt quá ngưỡng 10,000 us (yêu cầu = 0) */
    uint16_t crc_err_count;     /* Bytes 100..101: Số gói tin lỗi CRC16 */
    uint16_t crc16;             /* Bytes 102..103: Mã kiểm tra CRC-16-CCITT */
} HIL_RxPacket_t;

static inline uint16_t hil_crc16_ccitt(const uint16_t *byte_buf, uint16_t length)
{
    uint16_t crc = 0xFFFFU;
    uint16_t i, b;
    for (i = 0U; i < length; i++) {
        crc ^= ((uint16_t)(byte_buf[i] & 0x00FFU) << 8U);
        for (b = 0U; b < 8U; b++) {
            if ((crc & 0x8000U) != 0U) {
                crc = (uint16_t)((crc << 1U) ^ 0x1021U);
            } else {
                crc = (uint16_t)(crc << 1U);
            }
        }
    }
    return (uint16_t)(crc & 0xFFFFU);
}

static inline uint16_t hil_unpack_u16_le(const uint16_t *b)
{
    return (uint16_t)((b[0] & 0xFFU) | ((b[1] & 0xFFU) << 8U));
}

static inline uint32_t hil_unpack_u32_le(const uint16_t *b)
{
    return ((uint32_t)(b[0] & 0xFFU)) |
           ((uint32_t)(b[1] & 0xFFU) << 8U) |
           ((uint32_t)(b[2] & 0xFFU) << 16U) |
           ((uint32_t)(b[3] & 0xFFU) << 24U);
}

static inline float hil_unpack_f32_le(const uint16_t *b)
{
    uint32_t raw = hil_unpack_u32_le(b);
    float val;
    memcpy(&val, &raw, sizeof(float));
    return val;
}

static inline void hil_pack_u16_le(uint16_t val, uint16_t *b)
{
    b[0] = (uint16_t)(val & 0xFFU);
    b[1] = (uint16_t)((val >> 8U) & 0xFFU);
}

static inline void hil_pack_u32_le(uint32_t val, uint16_t *b)
{
    b[0] = (uint16_t)(val & 0xFFU);
    b[1] = (uint16_t)((val >> 8U) & 0xFFU);
    b[2] = (uint16_t)((val >> 16U) & 0xFFU);
    b[3] = (uint16_t)((val >> 24U) & 0xFFU);
}

static inline void hil_pack_f32_le(float val, uint16_t *b)
{
    uint32_t raw = 0U;
    memcpy(&raw, &val, sizeof(float));
    hil_pack_u32_le(raw, b);
}

static inline uint16_t hil_unpack_tx_frame(const uint16_t raw_rx[HIL_TX_FRAME_BYTES],
                                           HIL_TxPacket_t *pkt)
{
    uint16_t i;
    uint16_t calc_crc;

    pkt->sync_header = hil_unpack_u16_le(&raw_rx[0]);
    if (pkt->sync_header != HIL_TX_SYNC_HEADER) {
        return 0U;
    }

    pkt->crc16 = hil_unpack_u16_le(&raw_rx[102]);
    calc_crc   = hil_crc16_ccitt(raw_rx, 102U);
    if (pkt->crc16 != calc_crc) {
        return 0U;
    }

    pkt->step_idx      = hil_unpack_u32_le(&raw_rx[2]);
    pkt->cmd_mode      = (uint16_t)(raw_rx[6] & 0xFFU);
    pkt->flags_bitmask = (uint16_t)(raw_rx[7] & 0xFFU);

    for (i = 0U; i < 3U; i++) {
        pkt->gyro_meas[i]  = hil_unpack_f32_le(&raw_rx[8U  + 4U * i]);
        pkt->accel_meas[i] = hil_unpack_f32_le(&raw_rx[20U + 4U * i]);
        pkt->mag_meas[i]   = hil_unpack_f32_le(&raw_rx[32U + 4U * i]);
    }
    for (i = 0U; i < 7U; i++) {
        pkt->gnss_meas[i]  = hil_unpack_f32_le(&raw_rx[44U + 4U * i]);
    }
    pkt->depth_meas     = hil_unpack_f32_le(&raw_rx[72]);
    for (i = 0U; i < 3U; i++) {
        pkt->dvl_meas[i]   = hil_unpack_f32_le(&raw_rx[76U + 4U * i]);
    }
    pkt->dt             = hil_unpack_f32_le(&raw_rx[88]);
    pkt->lat_rad        = hil_unpack_f32_le(&raw_rx[92]);
    pkt->inject_yaw_rad = hil_unpack_f32_le(&raw_rx[96]);

    return 1U;
}

static inline void hil_pack_rx_frame(const HIL_RxPacket_t *pkt,
                                     uint16_t raw_tx[HIL_RX_FRAME_BYTES])
{
    uint16_t i;
    uint16_t crc;

    hil_pack_u16_le(HIL_RX_SYNC_HEADER, &raw_tx[0]);
    hil_pack_u32_le(pkt->step_idx, &raw_tx[2]);
    raw_tx[6] = (uint16_t)(pkt->align_done & 0xFFU);
    raw_tx[7] = (uint16_t)(pkt->update_status_mask & 0xFFU);

    for (i = 0U; i < 20U; i++) {
        hil_pack_f32_le(pkt->state_est[i], &raw_tx[8U + 4U * i]);
    }

    hil_pack_f32_le(pkt->t_calc_us,   &raw_tx[88]);
    hil_pack_f32_le(pkt->max_calc_us, &raw_tx[92]);
    hil_pack_u32_le(pkt->overrun_count, &raw_tx[96]);
    hil_pack_u16_le(pkt->crc_err_count, &raw_tx[100]);

    crc = hil_crc16_ccitt(raw_tx, 102U);
    hil_pack_u16_le(crc, &raw_tx[102]);
}

#ifdef __cplusplus
}
#endif

#endif /* C2000_HIL_PROTOCOL_H */
