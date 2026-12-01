/*
 * 2837xD_FLASH_cpu1.cmd
 *
 * File cấu hình bộ nhớ Flash Linker Command cho Nhân 1 (CPU1 Master)
 * trên vi điều khiển DSP TI C2000 TMS320F28379D (Flash CPU1: 0x080000..0x0BFFFF).
 *
 * Chạy độc lập Stand-Alone: Tự động khởi động ngay khi cấp nguồn (Boot to Flash).
 * Các section Flash căn chỉnh 128-bit (ALIGN(8)) theo yêu cầu ECC/Flash API F2837xD.
 */

MEMORY
{
PAGE 0 :   /* Program Memory (Flash Bank 0) */
   BEGIN                 : origin = 0x080000, length = 0x000002
   FLASH_BANK0           : origin = 0x080008, length = 0x03FFD8
   RESET                 : origin = 0x3FFFC0, length = 0x000002
   RAMD0_D1              : origin = 0x00B000, length = 0x001000   /* RUN của .TI.ramfunc */

PAGE 1 :   /* Data & Shared Memory (CPU1) */
   BOOT_RSVD             : origin = 0x000002, length = 0x000120
   RAMM0                 : origin = 0x000122, length = 0x0002DE
   RAMM1                 : origin = 0x000400, length = 0x000400
   CLA1_TO_CPU1_MSGRAM   : origin = 0x001480, length = 0x000080
   CPU1_TO_CLA1_MSGRAM   : origin = 0x001500, length = 0x000080
   RAMLS0_LS1            : origin = 0x008000, length = 0x001000
   RAMLS2_LS5            : origin = 0x009000, length = 0x002000
   RAMGS0                : origin = 0x00C000, length = 0x001000
   RAMGS1                : origin = 0x00D000, length = 0x001000
   CPU2_TO_CPU1_MSGRAM   : origin = 0x03F800, length = 0x000400
   CPU1_TO_CPU2_MSGRAM   : origin = 0x03FC00, length = 0x000400
}

SECTIONS
{
   codestart        : > BEGIN,          PAGE = 0
   .text            : > FLASH_BANK0,    PAGE = 0, ALIGN(8)
   .cinit           : > FLASH_BANK0,    PAGE = 0, ALIGN(8)
   .pinit           : > FLASH_BANK0,    PAGE = 0, ALIGN(8)
   .init_array      : > FLASH_BANK0,    PAGE = 0, ALIGN(8)
   .switch          : > FLASH_BANK0,    PAGE = 0, ALIGN(8)
   .econst          : > FLASH_BANK0,    PAGE = 0, ALIGN(8)
   .const           : > FLASH_BANK0,    PAGE = 0, ALIGN(8)
   .reset           : > RESET,          PAGE = 0, TYPE = DSECT

   /* Hàm chạy từ RAM (InitFlash): nạp ở Flash, chạy ở RAMD0_D1 (EABI: không có dấu _) */
#ifdef __TI_EABI__
   .TI.ramfunc      : LOAD = FLASH_BANK0, RUN = RAMD0_D1,
                      LOAD_START(RamfuncsLoadStart), LOAD_SIZE(RamfuncsLoadSize),
                      RUN_START(RamfuncsRunStart),
                      PAGE = 0, ALIGN(8)
#else
   .TI.ramfunc      : LOAD = FLASH_BANK0, RUN = RAMD0_D1,
                      LOAD_START(_RamfuncsLoadStart), LOAD_SIZE(_RamfuncsLoadSize),
                      RUN_START(_RamfuncsRunStart),
                      PAGE = 0, ALIGN(8)
#endif

   .stack           : > RAMLS0_LS1,     PAGE = 1
   .ebss            : > RAMLS2_LS5,     PAGE = 1
   .bss             : > RAMLS2_LS5,     PAGE = 1
   .data            : > RAMLS2_LS5,     PAGE = 1
   .esysmem         : > RAMM1,          PAGE = 1
   .sysmem          : > RAMM1,          PAGE = 1
}
