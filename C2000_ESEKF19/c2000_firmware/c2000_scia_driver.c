/*
 * c2000_scia_driver.c
 *
 * Triển khai trình điều khiển UART SCIA 16-level FIFO tốc độ cao (921600 bps / 115200 bps)
 * cho nhân giao tiếp CPU1 của vi điều khiển TI C2000 TMS320F28379D.
 */

#include "c2000_scia_driver.h"

static uint16_t s_current_brr    = C2000_SCIA_BRR_921600;
static uint16_t s_baud_locked    = 0U;
static uint16_t s_unsync_counter = 0U;

void c2000_scia_set_brr(uint16_t brr_val)
{
    s_current_brr = brr_val;
#ifdef __TMS320C28XX__
    HWREG16(SCIA_SCICTL1)  = 0x0003U;              /* Giữ SCI trong trạng thái SW Reset khi đổi BRR */
    HWREG16(SCIA_SCIHBAUD) = (uint16_t)((brr_val >> 8U) & 0x00FFU);
    HWREG16(SCIA_SCILBAUD) = (uint16_t)(brr_val & 0x00FFU);
    HWREG16(SCIA_SCIFFTX)  = 0xE040U;              /* Reset & Enable TX FIFO */
    HWREG16(SCIA_SCIFFRX)  = 0x2044U;              /* Reset & Enable RX FIFO */
    HWREG16(SCIA_SCIFFCT)  = 0x0000U;
    HWREG16(SCIA_SCICTL1)  = 0x0023U;              /* Giải phóng SCI khỏi Reset */
#endif
}

void c2000_scia_lock_baud(void)
{
    s_baud_locked    = 1U;
    s_unsync_counter = 0U;
}

void c2000_scia_init(void)
{
    s_baud_locked    = 0U;
    s_unsync_counter = 0U;
#ifdef __TMS320C28XX__
    EALLOW;
    /*
     * Cấu hình chân SCIA USB-UART trên LAUNCHXL-F28379D (COM17):
     *   - GPIO43 = SCIRXDA (GMUX1[23:22]=3, MUX1[23:22]=3)
     *   - GPIO42 = SCITXDA (GMUX1[21:20]=3, MUX1[21:20]=3)
     *   - Tắt chế độ USB Analog trên GPIO42/43 (GPBAMSEL[11:10] = 0)
     */
    HWREG32(GPIOCTRL_GPBAMSEL) &= ~((1UL << 10) | (1UL << 11));
    HWREG32(GPIOCTRL_GPBPUD)   &= ~((1UL << 10) | (1UL << 11));
    HWREG32(GPIOCTRL_GPBQSEL1) |= (3UL << 22);
    HWREG32(GPIOCTRL_GPBGMUX1) |= (3UL << 20) | (3UL << 22);
    HWREG32(GPIOCTRL_GPBMUX1)  |= (3UL << 20) | (3UL << 22);
    EDIS;

    HWREG16(SCIA_SCICCR) = 0x0007U; /* 1 stop bit, No parity, 8-bit char */
    /* Khởi tạo mặc định ở tốc độ cao 921600 bps (BRR = 26) để khóa 100.0 Hz không trễ */
    c2000_scia_set_brr(C2000_SCIA_BRR_921600);
#endif
}

static void c2000_scia_toggle_autobaud_if_unlocked(void)
{
    if (s_baud_locked == 0U) {
        if (s_current_brr == C2000_SCIA_BRR_921600) {
            c2000_scia_set_brr(C2000_SCIA_BRR_115200);
        } else {
            c2000_scia_set_brr(C2000_SCIA_BRR_921600);
        }
        s_unsync_counter = 0U;
    }
}

uint16_t c2000_scia_read_byte(void)
{
#ifdef __TMS320C28XX__
    while ((HWREG16(SCIA_SCIFFRX) & 0x1F00U) == 0U) {
        /* Kiểm tra cờ lỗi khung truyền (FE / OE / BRKDT) trong SCIRXST */
        if ((HWREG16(SCIA_SCIRXST) & 0x0080U) != 0U) {
            HWREG16(SCIA_SCICTL1) = 0x0003U;
            HWREG16(SCIA_SCICTL1) = 0x0023U;
            c2000_scia_toggle_autobaud_if_unlocked();
        }
    }
    return (uint16_t)(HWREG16(SCIA_SCIRXBUF) & 0x00FFU);
#else
    return 0U;
#endif
}

void c2000_scia_read_sync_frame(uint16_t *rx_buf, uint16_t frame_len)
{
    uint16_t b0, b1, idx;

    for (;;) {
        b0 = c2000_scia_read_byte();
        if (b0 != 0x55U) {
            s_unsync_counter++;
            if (s_unsync_counter >= 32U) {
                c2000_scia_toggle_autobaud_if_unlocked();
            }
            continue;
        }
        b1 = c2000_scia_read_byte();
        if (b1 != 0xAAU) {
            s_unsync_counter++;
            if (s_unsync_counter >= 32U) {
                c2000_scia_toggle_autobaud_if_unlocked();
            }
            continue;
        }

        rx_buf[0] = b0;
        rx_buf[1] = b1;
        for (idx = 2U; idx < frame_len; idx++) {
            rx_buf[idx] = c2000_scia_read_byte();
        }
        return;
    }
}

void c2000_scia_write_frame(const uint16_t *tx_buf, uint16_t frame_len)
{
#ifdef __TMS320C28XX__
    uint16_t i;
    for (i = 0U; i < frame_len; i++) {
        while (((HWREG16(SCIA_SCIFFTX) >> 8U) & 0x1FU) >= 16U) {
            /* Đợi khi TX FIFO 16 mức đầy */
        }
        HWREG16(SCIA_SCITXBUF) = (uint16_t)(tx_buf[i] & 0x00FFU);
    }
#else
    (void)tx_buf;
    (void)frame_len;
#endif
}
