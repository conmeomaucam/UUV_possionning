/*
 * c2000_hw_regs.h
 *
 * Định nghĩa tập trung toàn bộ thanh ghi phần cứng Bare-Metal cho DSP Dual-Core
 * TI C2000 TMS320F28379D (CPU1, CPU2, CLA1, IPC, Shared Memory GSx/MsgRAM, SCIA, CpuTimer0).
 *
 * Đối chiếu chính xác 100% từ cơ sở dữ liệu XML/GEL gốc của TI CCS 21 (C:\ti\ccs2101):
 *   - f28379d.xml, f28379d_cpu1.gel, f28379d_cpu2.gel
 *   - F28x7x_ipc_regs_cpu1.xml      (IpcRegs Base   : 0x00050000)
 *   - F28x7x_mem_cfg_regs.xml       (MemCfgRegs Base: 0x0005F400)
 *   - f2837xd_clk_cfg_regs.xml      (ClkCfgRegs Base: 0x0005D200)
 *   - f2837xd_cpu_sys_regs.xml      (CpuSysRegs Base: 0x0005D300)
 *   - f2837xd_dev_cfg_regs.xml      (DevCfgRegs Base: 0x0005D000)
 *   - F28x7x_sci_regs.xml           (SciaRegs Base  : 0x00007200)
 *   - F28x7x_cputimer_regs.xml      (CpuTimer0 Base : 0x00000C00)
 *   - F28x7x_cla_regs.xml           (Cla1Regs Base  : 0x00001400)
 */

#ifndef C2000_HW_REGS_H
#define C2000_HW_REGS_H

#include <stdint.h>

#ifdef __TMS320C28XX__
#ifndef EALLOW
#define EALLOW __asm(" EALLOW")
#endif
#ifndef EDIS
#define EDIS   __asm(" EDIS")
#endif
#ifndef DINT
#define DINT   __asm(" setc INTM")
#endif
#ifndef NOP
#define NOP    __asm(" NOP")
#endif

#define HWREG16(addr) (*((volatile uint16_t *)(uintptr_t)(addr)))
#define HWREG32(addr) (*((volatile uint32_t *)(uintptr_t)(addr)))

/* 1. Watchdog Registers (Base: 0x00007000) */
#define WD_WDCR_ADDR                    0x00007029UL

/* 2. Device Config, Clock & System Control Registers */
#define DEVCFG_DC0_ADDR                 0x0005D010UL
#define DEVCFG_DC1_ADDR                 0x0005D012UL  /* CPU2_CLA1, CPU1_CLA1, VCU, FPU, TMU */
#define DEVCFG_DC7_ADDR                 0x0005D01EUL  /* SCI_A..D */
#define DEVCFG_CPU2RESCTL_ADDR          0x0005D122UL

#define CLKCFG_CLKSRCCTL1               0x0005D208UL
#define CLKCFG_SYSPLLCTL1               0x0005D20EUL
#define CLKCFG_SYSPLLMULT               0x0005D214UL
#define CLKCFG_SYSPLLSTS                0x0005D216UL
#define CLKCFG_SYSCLKDIVSEL             0x0005D222UL
#define CLKCFG_LOSPCP                   0x0005D22CUL

#define CPUSYS_PCLKCR0                  0x0005D322UL  /* Bit 0: CLA1, Bit 3: CPUTIMER0 */
#define CPUSYS_PCLKCR7                  0x0005D330UL  /* Bit 0: SCI_A */

/* 3. CpuTimer0 Registers (Base: 0x00000C00) */
#define CPUTIMER0_TIM                   0x00000C00UL
#define CPUTIMER0_PRD                   0x00000C02UL
#define CPUTIMER0_TCR                   0x00000C04UL
#define CPUTIMER0_TPR                   0x00000C06UL
#define CPUTIMER0_TPRH                  0x00000C07UL

/* 4. GPIO Control (Base: 0x00007C00) & GPIO Data (Base: 0x00007F00) */
#define GPIOCTRL_GPAQSEL2               0x00007C04UL
#define GPIOCTRL_GPAMUX2                0x00007C08UL
#define GPIOCTRL_GPADIR                 0x00007C0AUL
#define GPIOCTRL_GPAPUD                 0x00007C0CUL
#define GPIOCTRL_GPAGMUX2               0x00007C22UL

#define GPIOCTRL_GPBQSEL1               0x00007C42UL
#define GPIOCTRL_GPBMUX1                0x00007C46UL
#define GPIOCTRL_GPBDIR                 0x00007C4AUL
#define GPIOCTRL_GPBPUD                 0x00007C4CUL
#define GPIOCTRL_GPBAMSEL               0x00007C54UL
#define GPIOCTRL_GPBGMUX1               0x00007C60UL

#define GPIODATA_GPADAT                 0x00007F00UL
#define GPIODATA_GPASET                 0x00007F02UL
#define GPIODATA_GPACLEAR               0x00007F04UL
#define GPIODATA_GPATOGGLE              0x00007F06UL

#define GPIODATA_GPBDAT                 0x00007F08UL
#define GPIODATA_GPBSET                 0x00007F0AUL
#define GPIODATA_GPBCLEAR               0x00007F0CUL
#define GPIODATA_GPBTOGGLE              0x00007F0EUL

/* 5. SCIA UART Registers (Base: 0x00007200) */
#define SCIA_SCICCR                     0x00007200UL
#define SCIA_SCICTL1                    0x00007201UL
#define SCIA_SCIHBAUD                   0x00007202UL
#define SCIA_SCILBAUD                   0x00007203UL
#define SCIA_SCICTL2                    0x00007204UL
#define SCIA_SCIRXST                    0x00007205UL
#define SCIA_SCIRXBUF                   0x00007207UL
#define SCIA_SCITXBUF                   0x00007209UL
#define SCIA_SCIFFTX                    0x0000720AUL
#define SCIA_SCIFFRX                    0x0000720BUL
#define SCIA_SCIFFCT                    0x0000720CUL

/* 6. Memory Configuration Registers (MemCfgRegs Base: 0x0005F400) */
#define MEMCFG_DXINIT_ADDR              0x0005F412UL
#define MEMCFG_DXINITDONE_ADDR          0x0005F414UL
#define MEMCFG_LSXMSEL_ADDR             0x0005F424UL  /* Master Select for LS0..LS5 (0=CPU, 1=CLA1) */
#define MEMCFG_LSXCLAPGM_ADDR           0x0005F426UL  /* CLA1 Program/Data Select for LS0..LS5 */
#define MEMCFG_LSXINIT_ADDR             0x0005F432UL
#define MEMCFG_LSXINITDONE_ADDR         0x0005F434UL
#define MEMCFG_GSXMSEL_ADDR             0x0005F444UL  /* Master Select for GS0..GS15 (0=CPU1, 1=CPU2) */
#define MEMCFG_GSXINIT_ADDR             0x0005F452UL
#define MEMCFG_GSXINITDONE_ADDR         0x0005F454UL
#define MEMCFG_MSGXINIT_ADDR            0x0005F492UL  /* Bit0: CPUTOCPU, Bit1: CPUTOCLA1, Bit2: CLA1TOCPU */
#define MEMCFG_MSGXINITDONE_ADDR        0x0005F494UL

/* 7. Inter-Processor Communication Registers (IpcRegs Base: 0x00050000) */
#define IPC_IPCACK_ADDR                 0x00050000UL  /* Acknowledge remote flag */
#define IPC_IPCSTS_ADDR                 0x00050002UL  /* Remote to Local status flags */
#define IPC_IPCSET_ADDR                 0x00050004UL  /* Set Local to Remote flag */
#define IPC_IPCCLR_ADDR                 0x00050006UL  /* Clear Local to Remote flag */
#define IPC_IPCFLG_ADDR                 0x00050008UL  /* Local to Remote flag status */
#define IPC_IPCCOUNTERL_ADDR            0x0005000CUL  /* Shared 64-bit IPC Counter Low 32-bit */
#define IPC_IPCCOUNTERH_ADDR            0x0005000EUL  /* Shared 64-bit IPC Counter High 32-bit */
#define IPC_IPCSENDCOM_ADDR             0x00050010UL  /* Local to Remote IPC Command */
#define IPC_IPCSENDADDR_ADDR            0x00050012UL  /* Local to Remote IPC Shared Address */
#define IPC_IPCSENDDATA_ADDR            0x00050014UL  /* Local to Remote IPC Data */
#define IPC_IPCRECVCOM_ADDR             0x00050018UL  /* Remote to Local IPC Command */
#define IPC_IPCRECVADDR_ADDR            0x0005001AUL  /* Remote to Local IPC Shared Address */
#define IPC_IPCRECVDATA_ADDR            0x0005001CUL  /* Remote to Local IPC Data */
#define IPC_IPCBOOTSTS_ADDR             0x00050020UL  /* CPU2 Boot Status */
#define IPC_IPCBOOTMODE_ADDR            0x00050022UL  /* CPU1 to CPU2 Boot Mode */

/* 8. CLA1 Control Registers (Cla1Regs Base: 0x00001400) */
#define CLA1_MCTL_ADDR                  0x00001410UL
#define CLA1_MIFR_ADDR                  0x00001420UL
#define CLA1_MICLR_ADDR                 0x00001422UL
#define CLA1_MIFRC_ADDR                 0x00001424UL
#define CLA1_MIER_ADDR                  0x00001426UL

/* 9. Hardware Shared Memory Base Addresses (f28379d_cpu1.gel / f28379d_cpu2.gel) */
#define CLA1_TO_CPU1_MSGRAM_BASE        0x00001480UL  /* 128 Words (256 Bytes) CLA1 -> CPU1 */
#define CPU1_TO_CLA1_MSGRAM_BASE        0x00001500UL  /* 128 Words (256 Bytes) CPU1 -> CLA1 */
#define CPU2_TO_CPU1_MSGRAM_BASE        0x0003F800UL  /* 1024 Words (2 KB)     CPU2 -> CPU1 */
#define CPU1_TO_CPU2_MSGRAM_BASE        0x0003FC00UL  /* 1024 Words (2 KB)     CPU1 -> CPU2 */
#define SHM_GS0_CPU1_TO_CPU2_BASE       0x00013E00UL  /* Shared Window at top of GS7 (Master: CPU1) */
#define SHM_GS1_CPU2_TO_CPU1_BASE       0x0001BE00UL  /* Shared Window at top of GS15 (Master: CPU2) */

/* 10. Flash Controller (Mỗi CPU có bộ điều khiển Flash riêng tại cùng địa chỉ - f2837xd_flash_ctrl_regs.xml)
 *     Sau Reset: RWAIT = 15 chu kỳ chờ, Prefetch + Data Cache TẮT -> chạy code từ Flash chậm ~10 lần!
 *     Ở SYSCLK 200 MHz, TI yêu cầu tối thiểu RWAIT = 3 (datasheet SPRS880). */
#define FLASH_FRDCNTL_ADDR              0x0005F800UL  /* RWAIT bits 11:8 */
#define FLASH_FBAC_ADDR                 0x0005F81EUL  /* VREADST bits 7:0 */
#define FLASH_FBFALLBACK_ADDR           0x0005F820UL  /* BNKPWR0 bits 1:0 */
#define FLASH_FPAC1_ADDR                0x0005F824UL  /* PMPPWR bit 0 */
#define FLASH_FRD_INTF_CTRL_ADDR        0x0005F980UL  /* PREFETCH_EN bit 0, DATA_CACHE_EN bit 1 */
#define FLASH_ECC_ENABLE_ADDR           0x0005FB00UL  /* ENABLE bits 3:0 (0xA = bật ECC) */

#endif /* __TMS320C28XX__ */

#endif /* C2000_HW_REGS_H */
