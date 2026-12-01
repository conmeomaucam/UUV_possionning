/*
 * c2000_scia_driver.h
 *
 * Driver UART SCIA Chuẩn TI DriverLib (TMS320F28379D)
 */

#ifndef C2000_SCIA_DRIVER_H
#define C2000_SCIA_DRIVER_H

#include <stdint.h>

#include "driverlib.h"
#include "device.h"

#ifdef __cplusplus
extern "C" {
#endif

#define C2000_SCIA_BRR_921600   26U   /* 921600 bps */
#define C2000_SCIA_BRR_115200   216U  /* 115200 bps */

void c2000_scia_init(void);
void c2000_scia_set_brr(uint16_t brr_val);
void c2000_scia_lock_baud(void);
void c2000_scia_print_str(const char *str);
void c2000_scia_print_hex32(const char *label, uint32_t val);
void c2000_scia_print_uint(const char *label, uint32_t val);
uint16_t c2000_scia_read_byte(void);
void c2000_scia_read_sync_frame(uint16_t *rx_buf, uint16_t frame_len);
void c2000_scia_write_frame(const uint16_t *tx_buf, uint16_t frame_len);

#ifdef __cplusplus
}
#endif

#endif /* C2000_SCIA_DRIVER_H */
