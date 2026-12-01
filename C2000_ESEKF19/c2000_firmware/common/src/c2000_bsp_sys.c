/*
 * c2000_bsp_sys.c
 *
 * Khởi tạo hệ thống, xung nhịp, Flash và GPIO chuẩn TI DriverLib
 */

#include "c2000_bsp_sys.h"
#include <string.h>

#ifdef __TMS320C28XX__
extern uint16_t RamfuncsLoadStart;
extern uint16_t RamfuncsLoadSize;
extern uint16_t RamfuncsRunStart;
#endif

void c2000_bsp_copy_ramfuncs(void)
{
#ifdef __TMS320C28XX__
    memcpy(&RamfuncsRunStart, &RamfuncsLoadStart, (size_t)&RamfuncsLoadSize);
#endif
}

#ifdef __TMS320C28XX__
#pragma CODE_SECTION(c2000_bsp_init_flash, ".TI.ramfunc")
#endif
void c2000_bsp_init_flash(void)
{
#if (defined(CPU1) || defined(BUILD_CPU1)) && defined(__TMS320C28XX__)
    Flash_initModule(FLASH0CTRL_BASE, FLASH0ECC_BASE, 3);
#endif
}

void c2000_bsp_init_cpu1(void)
{
#ifdef __TMS320C28XX__
    /* 1. Khởi tạo xung nhịp 200 MHz, Watchdog, Flash chuẩn TI */
    Device_init();

    /* 2. Khởi tạo GPIO */
    Device_initGPIO();

    /* 3. Cấu hình GPIO31 (LED Xanh LD2) và GPIO34 (LED Đỏ LD3) */
    GPIO_setPinConfig(GPIO_31_GPIO31);
    GPIO_setDirectionMode(31, GPIO_DIR_MODE_OUT);
    GPIO_setPadConfig(31, GPIO_PIN_TYPE_STD);
    GPIO_writePin(31, 1); /* Tắt LED */

    GPIO_setPinConfig(GPIO_34_GPIO34);
    GPIO_setDirectionMode(34, GPIO_DIR_MODE_OUT);
    GPIO_setPadConfig(34, GPIO_PIN_TYPE_STD);
    GPIO_writePin(34, 1); /* Tắt LED */

    /* 4. Khởi tạo CpuTimer0 đếm tự do 200 MHz */
    CPUTimer_setPeriod(CPUTIMER0_BASE, 0xFFFFFFFFUL);
    CPUTimer_setPreScaler(CPUTIMER0_BASE, 0);
    CPUTimer_stopTimer(CPUTIMER0_BASE);
    CPUTimer_reloadTimerCounter(CPUTIMER0_BASE);
    CPUTimer_setEmulationMode(CPUTIMER0_BASE, CPUTIMER_EMULATIONMODE_RUNFREE);
    CPUTimer_startTimer(CPUTIMER0_BASE);
#endif
}

void c2000_bsp_init_cpu2(void)
{
#ifdef __TMS320C28XX__
    /* Khởi tạo CPU2: Tắt Watchdog, cấu hình Timer0 */
    SysCtl_disableWatchdog();

    CPUTimer_setPeriod(CPUTIMER0_BASE, 0xFFFFFFFFUL);
    CPUTimer_setPreScaler(CPUTIMER0_BASE, 0);
    CPUTimer_stopTimer(CPUTIMER0_BASE);
    CPUTimer_reloadTimerCounter(CPUTIMER0_BASE);
    CPUTimer_setEmulationMode(CPUTIMER0_BASE, CPUTIMER_EMULATIONMODE_RUNFREE);
    CPUTimer_startTimer(CPUTIMER0_BASE);
#endif
}

void c2000_bsp_led_blue_on(void)
{
#ifdef __TMS320C28XX__
    GPIO_writePin(31, 0); /* Active-Low */
#endif
}

void c2000_bsp_led_step_complete(uint32_t step_idx)
{
#ifdef __TMS320C28XX__
    GPIO_writePin(31, 1); /* Tắt LED xanh */
    if ((step_idx % 10UL) == 0UL) {
        GPIO_togglePin(34); /* Đảo LED đỏ */
    }
#else
    (void)step_idx;
#endif
}

void c2000_bsp_blink_startup_leds(uint16_t toggle_count)
{
#ifdef __TMS320C28XX__
    uint16_t i;
    for (i = 0U; i < toggle_count; i++) {
        GPIO_togglePin(31);
        GPIO_togglePin(34);
        DEVICE_DELAY_US(50000);
    }
    GPIO_writePin(31, 1);
    GPIO_writePin(34, 1);
#else
    (void)toggle_count;
#endif
}
