/*
 * c2000_cla_preproc.h
 *
 * Module Tiền xử lý Cảm biến bằng Bộ đồng xử lý CLA1 (Control Law Accelerator)
 * và Bộ nhớ Thông điệp CPU1<->CLA1 Message RAM (0x00001500 / 0x00001480) trên TI C2000.
 *
 * Nhiệm vụ:
 *   - Chuyển dữ liệu thô IMU 100 Hz, DVL 5 Hz, Áp kế đo sâu Bar10XT 5 Hz, Từ kế 5 Hz
 *     vào vùng CPU1_TO_CLA1_MSGRAM (0x00001500)
 *   - Tính chuẩn gia tốc riêng |f_b|, chuẩn vận tốc đáy |v_dvl|, kiểm tra tính hợp lệ
 *     vật lý (Anti-Spike / Range Clamping) và xuất sang CLA1_TO_CPU1_MSGRAM (0x00001480)
 *     trước khi CPU1 đẩy khung cảm biến sang CPU2 qua Shared Memory.
 */

#ifndef C2000_CLA_PREPROC_H
#define C2000_CLA_PREPROC_H

#include <stdint.h>
#ifdef __TMS320C28XX__
#include "driverlib.h"
#endif
#include "c2000_hil_protocol.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    float    gyro_in[3];
    float    accel_in[3];
    float    dvl_in[3];
    float    depth_in;
    uint16_t flags_in;
    uint16_t reserved;
} C2000_ClaCpuToClaMsg_t;

typedef struct {
    float    acc_norm;
    float    dvl_norm;
    uint16_t valid_flags_out;
    uint16_t cla_task_done;
} C2000_ClaClaToCpuMsg_t;

/* Khởi tạo xung nhịp CLA1 và vùng nhớ Message RAM CPU1<->CLA1 (0x00001480 / 0x00001500) */
void c2000_cla_preproc_init(void);

/* Thực thi tiền xử lý cảm biến qua CPU1<->CLA1 Message RAM và trả về chuẩn |f_b|, |v_dvl| */
void c2000_cla_preproc_run(HIL_TxPacket_t *pkt, float *out_acc_norm, float *out_dvl_norm);

#ifdef __cplusplus
}
#endif

#endif /* C2000_CLA_PREPROC_H */
