/*
 * c2000_scia_driver.c
 *
 * Triển khai trình điều khiển SCIA UART FIFO tốc độ cao bằng TI DriverLib
 */

#include "c2000_scia_driver.h"

static uint16_t s_current_brr    = C2000_SCIA_BRR_921600;
static uint16_t s_baud_locked    = 1U;
static uint16_t s_unsync_counter = 0U;

void c2000_scia_set_brr(uint16_t brr_val)
{
    s_current_brr = brr_val;
    SCI_disableModule(SCIA_BASE);
    /* Cấu hình 921600 hoặc 115200 với LSPCLK 200 MHz (DEVICE_SYSCLK_FREQ) */
    if (brr_val == C2000_SCIA_BRR_921600) {
        SCI_setConfig(SCIA_BASE, DEVICE_SYSCLK_FREQ, 921600, (SCI_CONFIG_WLEN_8 | SCI_CONFIG_STOP_ONE | SCI_CONFIG_PAR_NONE));
    } else {
        SCI_setConfig(SCIA_BASE, DEVICE_SYSCLK_FREQ, 115200, (SCI_CONFIG_WLEN_8 | SCI_CONFIG_STOP_ONE | SCI_CONFIG_PAR_NONE));
    }
    SCI_resetChannels(SCIA_BASE);
    SCI_resetRxFIFO(SCIA_BASE);
    SCI_resetTxFIFO(SCIA_BASE);
    SCI_clearInterruptStatus(SCIA_BASE, SCI_INT_RXFF | SCI_INT_TXFF);
    SCI_enableFIFO(SCIA_BASE);
    SCI_enableModule(SCIA_BASE);
}

void c2000_scia_lock_baud(void)
{
    s_baud_locked    = 1U;
    s_unsync_counter = 0U;
}

void c2000_scia_print_str(const char *str)
{
    while (*str != '\0') {
        SCI_writeCharBlockingFIFO(SCIA_BASE, (uint16_t)(*str));
        str++;
    }
}

void c2000_scia_print_hex32(const char *label, uint32_t val)
{
    char buf[12];
    int16_t i;
    c2000_scia_print_str(label);
    c2000_scia_print_str(": 0x");
    for (i = 7; i >= 0; i--) {
        uint16_t nibble = (uint16_t)((val >> (i * 4)) & 0x0FU);
        buf[7 - i] = (nibble < 10U) ? ('0' + nibble) : ('A' + nibble - 10U);
    }
    buf[8] = '\r'; buf[9] = '\n'; buf[10] = '\0';
    c2000_scia_print_str(buf);
}

void c2000_scia_print_uint(const char *label, uint32_t val)
{
    char buf[16];
    char temp[16];
    int16_t i = 0, j = 0;
    c2000_scia_print_str(label);
    c2000_scia_print_str(": ");
    if (val == 0UL) {
        c2000_scia_print_str("0\r\n");
        return;
    }
    while (val > 0UL) {
        temp[i++] = (char)('0' + (val % 10UL));
        val /= 10UL;
    }
    while (i > 0) {
        buf[j++] = temp[--i];
    }
    buf[j++] = '\r'; buf[j++] = '\n'; buf[j] = '\0';
    c2000_scia_print_str(buf);
}

void c2000_scia_init(void)
{
    s_baud_locked    = 1U;
    s_unsync_counter = 0U;

    /* Cấu hình LSPCLK = SYSCLK / 1 = 200 MHz để 921600 bps đạt độ chuẩn xác 99.53% (sai số 0.47%) */
    SysCtl_setLowSpeedClock(SYSCTL_LSPCLK_PRESCALE_1);

    /* Cấu hình chân GPIO43 (RX) và GPIO42 (TX) */
    GPIO_setPinConfig(GPIO_43_SCIRXDA);
    GPIO_setDirectionMode(43, GPIO_DIR_MODE_IN);
    GPIO_setPadConfig(43, GPIO_PIN_TYPE_STD);
    GPIO_setQualificationMode(43, GPIO_QUAL_ASYNC);

    GPIO_setPinConfig(GPIO_42_SCITXDA);
    GPIO_setDirectionMode(42, GPIO_DIR_MODE_OUT);
    GPIO_setPadConfig(42, GPIO_PIN_TYPE_STD);
    GPIO_setQualificationMode(42, GPIO_QUAL_ASYNC);

    /* Cấu hình SCIA 921600 bps 8N1 FIFO */
    c2000_scia_set_brr(C2000_SCIA_BRR_921600);
}

uint16_t c2000_scia_read_byte(void)
{
    while (SCI_getRxFIFOStatus(SCIA_BASE) == SCI_FIFO_RX0) {
        /* Tự động phục hồi nếu có nhiễu đường truyền / lỗi Framing */
        if ((SCI_getRxStatus(SCIA_BASE) & SCI_RXSTATUS_ERROR) != 0U) {
            SCI_performSoftwareReset(SCIA_BASE);
        }
        if (SCI_getOverflowStatus(SCIA_BASE)) {
            SCI_clearOverflowStatus(SCIA_BASE);
            SCI_resetRxFIFO(SCIA_BASE);
        }
    }
    return (uint16_t)SCI_readCharNonBlocking(SCIA_BASE);
}

void c2000_scia_read_sync_frame(uint16_t *rx_buf, uint16_t frame_len)
{
    uint16_t b0, b1, idx;

    for (;;) {
        b0 = c2000_scia_read_byte();
        if (b0 != 0x55U) {
            continue;
        }
        b1 = c2000_scia_read_byte();
        if (b1 != 0xAAU) {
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
    uint16_t i;
    for (i = 0U; i < frame_len; i++) {
        SCI_writeCharBlockingFIFO(SCIA_BASE, (uint16_t)(tx_buf[i] & 0x00FFU));
    }
}
