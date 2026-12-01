/*
 * c2000_bsp_sys.h
 *
 * Module BSP Chuẩn TI C2000Ware DriverLib (TMS320F28379D)
 */

#ifndef C2000_BSP_SYS_H
#define C2000_BSP_SYS_H

#include <stdint.h>

#ifdef __TMS320C28XX__
#include "driverlib.h"
#include "device.h"
#endif

#ifdef __cplusplus
extern "C" {
#endif

void c2000_bsp_init_cpu1(void);
void c2000_bsp_init_cpu2(void);
void c2000_bsp_led_blue_on(void);
void c2000_bsp_led_step_complete(uint32_t step_idx);
void c2000_bsp_blink_startup_leds(uint16_t toggle_count);
void c2000_bsp_copy_ramfuncs(void);
void c2000_bsp_init_flash(void);

#ifdef __cplusplus
}
#endif

#endif /* C2000_BSP_SYS_H */
