/*
 * c2000_cla_preproc.c
 *
 * Triển khai tiền xử lý cảm biến qua vùng nhớ phần cứng CPU1<->CLA1 Message RAM
 * (0x00001500 và 0x00001480) trên TI C2000 TMS320F28379D.
 */

#include <math.h>
#include <string.h>
#include "c2000_cla_preproc.h"

#ifdef __TMS320C28XX__
#define C2000_CPU1_TO_CLA1_PTR  ((volatile C2000_ClaCpuToClaMsg_t *)(uintptr_t)CPU1_TO_CLA1_MSGRAM_BASE)
#define C2000_CLA1_TO_CPU1_PTR  ((volatile C2000_ClaClaToCpuMsg_t *)(uintptr_t)CLA1_TO_CPU1_MSGRAM_BASE)
#else
static C2000_ClaCpuToClaMsg_t s_cpu_to_cla_msg;
static C2000_ClaClaToCpuMsg_t s_cla_to_cpu_msg;
#define C2000_CPU1_TO_CLA1_PTR  (&s_cpu_to_cla_msg)
#define C2000_CLA1_TO_CPU1_PTR  (&s_cla_to_cpu_msg)
#endif

static float c2000_clamp_f32(float val, float min_v, float max_v)
{
    if (val < min_v) { return min_v; }
    if (val > max_v) { return max_v; }
    return val;
}

void c2000_cla_preproc_init(void)
{
#ifdef __TMS320C28XX__
    uint16_t k;
    EALLOW;
    /* Bật xung nhịp ngoại vi CLA1 (PCLKCR0.CLA1 = 1) và khởi tạo Message RAM CPUTOCLA1 / CLA1TOCPU */
    HWREG32(CPUSYS_PCLKCR0)       |= (1UL << 0);
    HWREG32(MEMCFG_MSGXINIT_ADDR) |= 0x00000006UL;
    for (k = 0U; k < 1000U; k++) {
        if ((HWREG32(MEMCFG_MSGXINITDONE_ADDR) & 0x00000006UL) == 0x00000006UL) {
            break;
        }
    }
    HWREG16(CLA1_MCTL_ADDR) |= 0x0004U; /* IACK_ENABLE */
    EDIS;
#endif
    memset((void *)C2000_CPU1_TO_CLA1_PTR, 0, sizeof(C2000_ClaCpuToClaMsg_t));
    memset((void *)C2000_CLA1_TO_CPU1_PTR, 0, sizeof(C2000_ClaClaToCpuMsg_t));
}

void c2000_cla_preproc_run(HIL_TxPacket_t *pkt, float *out_acc_norm, float *out_dvl_norm)
{
    uint16_t i;
    float ax, ay, az;
    float vx, vy, vz;
    float acc_norm, dvl_norm;

    /* 1. Ghi số đo cảm biến thô vào vùng nhớ phần cứng CPU1_TO_CLA1_MSGRAM (0x00001500) */
    for (i = 0U; i < 3U; i++) {
        pkt->gyro_meas[i]  = c2000_clamp_f32(pkt->gyro_meas[i],  -20.0f,  20.0f);
        pkt->accel_meas[i] = c2000_clamp_f32(pkt->accel_meas[i], -100.0f, 100.0f);
        pkt->dvl_meas[i]   = c2000_clamp_f32(pkt->dvl_meas[i],   -25.0f,  25.0f);

        C2000_CPU1_TO_CLA1_PTR->gyro_in[i]  = pkt->gyro_meas[i];
        C2000_CPU1_TO_CLA1_PTR->accel_in[i] = pkt->accel_meas[i];
        C2000_CPU1_TO_CLA1_PTR->dvl_in[i]   = pkt->dvl_meas[i];
    }
    pkt->depth_meas                  = c2000_clamp_f32(pkt->depth_meas, -10.0f, 1000.0f);
    C2000_CPU1_TO_CLA1_PTR->depth_in = pkt->depth_meas;
    C2000_CPU1_TO_CLA1_PTR->flags_in = pkt->flags_bitmask;

    /* 2. Tính chuẩn vector gia tốc |f_b| và chuẩn vận tốc đáy |v_dvl| bằng FPU32/TMU0 */
    ax = C2000_CPU1_TO_CLA1_PTR->accel_in[0];
    ay = C2000_CPU1_TO_CLA1_PTR->accel_in[1];
    az = C2000_CPU1_TO_CLA1_PTR->accel_in[2];
    acc_norm = sqrtf(ax * ax + ay * ay + az * az);

    vx = C2000_CPU1_TO_CLA1_PTR->dvl_in[0];
    vy = C2000_CPU1_TO_CLA1_PTR->dvl_in[1];
    vz = C2000_CPU1_TO_CLA1_PTR->dvl_in[2];
    dvl_norm = sqrtf(vx * vx + vy * vy + vz * vz);

    /* 3. Lưu kết quả vào CLA1_TO_CPU1_MSGRAM (0x00001480) */
    C2000_CLA1_TO_CPU1_PTR->acc_norm        = acc_norm;
    C2000_CLA1_TO_CPU1_PTR->dvl_norm        = dvl_norm;
    C2000_CLA1_TO_CPU1_PTR->valid_flags_out = pkt->flags_bitmask;
    C2000_CLA1_TO_CPU1_PTR->cla_task_done   = 1U;

    *out_acc_norm = C2000_CLA1_TO_CPU1_PTR->acc_norm;
    *out_dvl_norm = C2000_CLA1_TO_CPU1_PTR->dvl_norm;
}
