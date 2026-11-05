/*
 * c2000_hil_main.c
 *
 * Chương trình Điều hành Chính trên Nhân 1 (CPU1 Master Executive) của vi điều khiển
 * Dual-Core DSP TI C2000 (TMS320F28379D).
 *
 * Kiến trúc Module hóa Đa nhân (CPU1 + CPU2 + CLA1 + FPU32 + TMU0 + VCU-II + Shared Memory):
 *   1. [c2000_bsp_sys]     : Khởi tạo PLL 200 MHz, CpuTimer0 (5 ns), LED Xanh LD2 / Đỏ LD3
 *   2. [c2000_scia_driver] : Giao tiếp UART SCIA 16-level FIFO tốc độ cao 921600 bps (tự động tương thích 115200 bps)
 *   3. [c2000_vcu2_crc]    : Giải nén & đóng gói khung 104-byte kèm bảng tra nhanh VCU-II CRC-16-CCITT
 *   4. [c2000_cla_preproc] : Tiền xử lý cảm biến & kiểm tra ngưỡng vật lý qua CPU1<->CLA1 Message RAM
 *   5. [c2000_shared_ipc]  : Đẩy gói cảm biến sang Nhân 2 (CPU2) qua Bộ nhớ Dùng chung phần cứng
 *                            (CPU1TOCPU2 MsgRAM 0x0003FC00 & GS0 0x0000C000) + cờ phần cứng IpcRegs (0x00050000),
 *                            và thu nhận nghiệm 20 trạng thái từ CPU2TOCPU1 MsgRAM (0x0003F800) & GS1 (0x0000D000).
 */

#include <stdint.h>
#include "c2000_hil_protocol.h"
#include "c2000_bsp_sys.h"
#include "c2000_scia_driver.h"
#include "c2000_vcu2_crc.h"
#include "c2000_cla_preproc.h"
#include "c2000_shared_ipc.h"

static uint16_t       g_rx_raw_buf[HIL_TX_FRAME_BYTES];
static uint16_t       g_tx_raw_buf[HIL_RX_FRAME_BYTES];
static HIL_TxPacket_t g_tx_pkt;
static HIL_RxPacket_t g_rx_pkt;
static uint16_t       g_crc_err_count = 0U;

/*
 * Hàm xử lý 1 bước HIL hoàn chỉnh trên Nhân 1 (CPU1):
 *   Tiền xử lý CLA1 -> Chuyển giao Shared Memory + IPC sang Nhân 2 (CPU2) -> Xuất gói phản hồi
 */
void c2000_hil_process_step(const HIL_TxPacket_t *in_pkt, HIL_RxPacket_t *out_pkt)
{
    HIL_TxPacket_t work_pkt = *in_pkt;
    float cla_acc_norm = 0.0f;
    float cla_dvl_norm = 0.0f;

    /* 1. Bật đèn LED Xanh LD2 (GPIO31) báo hiệu bắt đầu chu kỳ xử lý phần cứng */
    c2000_bsp_led_blue_on();

    /* 2. Tiền xử lý cảm biến qua bộ nhớ thông điệp CPU1<->CLA1 Message RAM (0x00001500 / 0x00001480) */
    c2000_cla_preproc_run(&work_pkt, &cla_acc_norm, &cla_dvl_norm);

    /* 3. Chuyển giao khung cảm biến sang Nhân 2 (CPU2) qua Bộ nhớ Dùng chung (0x0003FC00 & GS0 0x0000C000)
     *    và nhận nghiệm 20 trạng thái từ Shared Memory (0x0003F800 & GS1 0x0000D000) qua cờ phần cứng IpcRegs */
    c2000_ipc_cpu1_dispatch_to_cpu2(&work_pkt,
                                    cla_acc_norm,
                                    cla_dvl_norm,
                                    g_crc_err_count,
                                    out_pkt);

    /* 4. Tắt LED Xanh LD2 và đảo trạng thái LED Đỏ LD3 (GPIO34) mỗi 10 chu kỳ */
    c2000_bsp_led_step_complete(work_pkt.step_idx);
}

#ifdef __TMS320C28XX__
int main(void)
{
    /* 0. Sao chép .TI.ramfunc Flash -> RAM (phải làm trước mọi hàm chạy từ RAM) */
    c2000_bsp_copy_ramfuncs();

    /* 1. Khởi tạo xung nhịp PLL 200 MHz, CpuTimer0 và GPIO LED trên CPU1 */
    c2000_bsp_init_cpu1();

    /* 1b. Flash CPU1: RWAIT=3 + Prefetch + Cache (mặc định sau reset là 15 wait-state, cực chậm) */
    c2000_bsp_init_flash();

    /* 2. Khởi tạo vùng nhớ CPU1<->CLA1 Message RAM cho tầng tiền xử lý cảm biến */
    c2000_cla_preproc_init();

    /* 3. Khởi tạo Bộ nhớ Dùng chung (GS0/GS1 & CPU1<->CPU2 Message RAM) và đánh thức Nhân 2 (CPU2) */
    c2000_shared_ipc_init_cpu1();

    /* 4. Khởi tạo ngoại vi SCIA UART 16-level FIFO ở tốc độ cao 921600 bps (tự động nhận diện 115200 bps) */
    c2000_scia_init();

    /* 5. Nháy đèn LED Xanh + Đỏ 6 lần báo hiệu Firmware Dual-Core đã sẵn sàng trên mạch */
    c2000_bsp_blink_startup_leds(12U);

    /* 6. Vòng lặp chính thời gian thực 100 Hz trên CPU1 */
    for (;;) {
        c2000_scia_read_sync_frame(g_rx_raw_buf, HIL_TX_FRAME_BYTES);

        if (c2000_vcu2_unpack_tx_frame(g_rx_raw_buf, &g_tx_pkt) == 1U) {
            /* Khóa cố định Baudrate ngay sau khi xác thực thành công gói CRC-16 đầu tiên */
            c2000_scia_lock_baud();

            /* Đẩy sang chuỗi xử lý CLA1 -> Shared Memory IPC -> CPU2 ES-EKF19 */
            c2000_hil_process_step(&g_tx_pkt, &g_rx_pkt);

            /* Đóng gói khung phản hồi 104-byte kèm VCU-II CRC-16 và đẩy ra TX FIFO */
            c2000_vcu2_pack_rx_frame(&g_rx_pkt, g_tx_raw_buf);
            c2000_scia_write_frame(g_tx_raw_buf, HIL_RX_FRAME_BYTES);
        } else {
            g_crc_err_count++;
        }
    }
}
#endif
