/*
 * c2000_bsp_sys.c
 *
 * Triển khai khởi tạo hệ thống PLL 200 MHz, CpuTimer0 và điều khiển LED trạng thái
 * trên vi điều khiển Dual-Core DSP TI C2000 (TMS320F28379D).
 */

#include <string.h>
#include "c2000_bsp_sys.h"

#ifdef __TMS320C28XX__
static void c2000_bsp_delay_loops(volatile uint32_t loops)
{
    while (loops > 0UL) {
        loops--;
    }
}

/* Ký hiệu do Linker sinh ra cho section .TI.ramfunc (xem file .cmd của từng nhân) */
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

/*
 * Hàm cấu hình Flash PHẢI chạy từ RAM (không được đổi wait-state khi đang fetch lệnh từ Flash).
 * Theo TI InitFlash() (F2837xD_SysCtrl.c): RWAIT = 3 cho SYSCLK 200 MHz, bật Prefetch + Data Cache.
 * Mỗi nhân (CPU1/CPU2) có bộ điều khiển Flash riêng -> cả 2 nhân đều phải gọi.
 */
#ifdef __TMS320C28XX__
#pragma CODE_SECTION(c2000_bsp_init_flash, ".TI.ramfunc")
#endif
void c2000_bsp_init_flash(void)
{
#ifdef __TMS320C28XX__
    EALLOW;
    /* Thời gian ổn định nguồn bank Flash */
    HWREG32(FLASH_FBAC_ADDR)       = (HWREG32(FLASH_FBAC_ADDR) & ~0x000000FFUL) | 0x14UL;
    /* Bật bơm (pump) và bank ở chế độ Active */
    HWREG32(FLASH_FPAC1_ADDR)     |= 0x00000001UL;
    HWREG32(FLASH_FBFALLBACK_ADDR) = (HWREG32(FLASH_FBFALLBACK_ADDR) & ~0x00000003UL) | 0x3UL;
    /* Tắt Prefetch + Cache trước khi đổi wait-state */
    HWREG32(FLASH_FRD_INTF_CTRL_ADDR) &= ~0x00000003UL;
    /* RWAIT = 3 (bits 11:8) cho 200 MHz */
    HWREG32(FLASH_FRDCNTL_ADDR)    = (HWREG32(FLASH_FRDCNTL_ADDR) & ~0x00000F00UL) | (3UL << 8);
    /* Bật Prefetch (bit0) + Data Cache (bit1) */
    HWREG32(FLASH_FRD_INTF_CTRL_ADDR) |= 0x00000003UL;
    /* Giữ ECC bật */
    HWREG32(FLASH_ECC_ENABLE_ADDR) = (HWREG32(FLASH_ECC_ENABLE_ADDR) & ~0x0000000FUL) | 0xAUL;
    EDIS;
    __asm(" RPT #7 || NOP");
#endif
}

void c2000_bsp_init_cpu1(void)
{
#ifdef __TMS320C28XX__
    uint16_t k;

    DINT;
    EALLOW;

    /* 1. Tắt Watchdog Timer */
    HWREG16(WD_WDCR_ADDR) = 0x0068U;

    /* 2. Bật quyền sử dụng ngoại vi SCI_A (DC7) và FPU/TMU/VCU/CLA1 (DC1) */
    HWREG32(DEVCFG_DC1_ADDR) |= 0x000000FFUL;
    HWREG32(DEVCFG_DC7_ADDR) |= 0x0000000FUL;

    /* 3. Cấu hình PLL lên 200 MHz từ thạch anh ngoài XTAL (10.000 MHz) trên LAUNCHXL-F28379D */
    HWREG16(CLKCFG_SYSPLLCTL1) &= ~0x0002U; /* Bypass PLL */
    c2000_bsp_delay_loops(200UL);

    /* Bật mạch dao động thạch anh ngoài: Clear bit 4 (XTALOFF = 0) */
    HWREG16(CLKCFG_CLKSRCCTL1) &= ~(1U << 4);
    /* Chờ dao động thạch anh 10 MHz ổn định */
    c2000_bsp_delay_loops(10000UL);

    /* Chọn nguồn clock đầu vào OSCCLKSRCSEL = 1 (XTAL 10 MHz) */
    HWREG16(CLKCFG_CLKSRCCTL1) = (HWREG16(CLKCFG_CLKSRCCTL1) & ~0x0003U) | 0x0001U;
    c2000_bsp_delay_loops(200UL);

    HWREG16(CLKCFG_SYSCLKDIVSEL) = 2U;      /* Chia tạm /4 khi khóa PLL */
    HWREG32(CLKCFG_SYSPLLMULT)   = 40UL;    /* 10 MHz * 40 = 400 MHz VCO */
    HWREG16(CLKCFG_SYSPLLCTL1)  |= 0x0001U; /* Bật PLLEN */

    for (k = 0U; k < 50000U; k++) {
        if ((HWREG16(CLKCFG_SYSPLLSTS) & 0x0001U) != 0U) {
            break;
        }
    }

    HWREG16(CLKCFG_SYSCLKDIVSEL) = 1U;      /* 400 MHz / 2 = 200 MHz SYSCLK */
    HWREG16(CLKCFG_SYSPLLCTL1)  |= 0x0002U; /* Chuyển SYSCLK sang PLL */
    c2000_bsp_delay_loops(200UL);

    /* LSPCLK = SYSCLK = 200 MHz (LOSPCP = 0) để đạt Baudrate cao chính xác */
    HWREG16(CLKCFG_LOSPCP) = 0x0000U;

    /* 4. Bật xung nhịp ngoại vi cho CLA1 (Bit 0), CpuTimer0 (Bit 3) và SCIA (PCLKCR7 Bit 0) */
    HWREG32(CPUSYS_PCLKCR0) |= (1UL << 0) | (1UL << 3);
    HWREG32(CPUSYS_PCLKCR7) |= 1UL;

    /* 5. Cấu hình GPIO31 (LED Xanh LD2) và GPIO34 (LED Đỏ LD3) làm Output */
    HWREG32(GPIOCTRL_GPAGMUX2) &= ~(3UL << 30);
    HWREG32(GPIOCTRL_GPAMUX2)  &= ~(3UL << 30);
    HWREG32(GPIOCTRL_GPADIR)   |= (1UL << 31);

    HWREG32(GPIOCTRL_GPBGMUX1) &= ~(3UL << 4);
    HWREG32(GPIOCTRL_GPBMUX1)  &= ~(3UL << 4);
    HWREG32(GPIOCTRL_GPBDIR)   |= (1UL << 2);

    EDIS;

    /* 6. Khởi tạo CpuTimer0 32-bit đếm tự do ở 200 MHz */
    HWREG32(CPUTIMER0_PRD)  = 0xFFFFFFFFUL;
    HWREG16(CPUTIMER0_TPR)  = 0x0000U;
    HWREG16(CPUTIMER0_TPRH) = 0x0000U;
    HWREG16(CPUTIMER0_TCR)  = 0x0030U; /* TSS=1, TRB=1 */
    HWREG16(CPUTIMER0_TCR)  = 0x0800U; /* FREE=1, TSS=0 (Start Timer) */
#endif
}

void c2000_bsp_init_cpu2(void)
{
#ifdef __TMS320C28XX__
    DINT;
    EALLOW;

    /* 1. Tắt Watchdog Timer của CPU2 */
    HWREG16(WD_WDCR_ADDR) = 0x0068U;

    /* 2. Bật xung nhịp CpuTimer0 và CLA1 trên CPU2 */
    HWREG32(CPUSYS_PCLKCR0) |= (1UL << 0) | (1UL << 3);

    EDIS;

    /* 3. Khởi tạo CpuTimer0 32-bit đếm tự do ở 200 MHz trên CPU2 */
    HWREG32(CPUTIMER0_PRD)  = 0xFFFFFFFFUL;
    HWREG16(CPUTIMER0_TPR)  = 0x0000U;
    HWREG16(CPUTIMER0_TPRH) = 0x0000U;
    HWREG16(CPUTIMER0_TCR)  = 0x0030U;
    HWREG16(CPUTIMER0_TCR)  = 0x0800U;
#endif
}

void c2000_bsp_led_blue_on(void)
{
#ifdef __TMS320C28XX__
    HWREG32(GPIODATA_GPACLEAR) = (1UL << 31);
#endif
}

void c2000_bsp_led_step_complete(uint32_t step_idx)
{
#ifdef __TMS320C28XX__
    HWREG32(GPIODATA_GPASET) = (1UL << 31);
    if ((step_idx % 5UL) == 0UL) {
        HWREG32(GPIODATA_GPBTOGGLE) = (1UL << 2);
    }
#else
    (void)step_idx;
#endif
}

void c2000_bsp_blink_startup_leds(uint16_t toggle_count)
{
#ifdef __TMS320C28XX__
    uint16_t k;
    for (k = 0U; k < toggle_count; k++) {
        HWREG32(GPIODATA_GPATOGGLE) = (1UL << 31);
        HWREG32(GPIODATA_GPBTOGGLE) = (1UL << 2);
        c2000_bsp_delay_loops(4000000UL); /* ~0.2 s mỗi lần đảo -> nhìn rõ bằng mắt */
    }
#else
    (void)toggle_count;
#endif
}
