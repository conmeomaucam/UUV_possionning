/*
 * 2837xD_RAM_ESEKF19_lnk_cpu1.cmd
 *
 * File cấu hình bộ nhớ Linker Command cho Nhân 1 (CPU1) trong kiến trúc Dual-Core Shared Memory
 * trên vi điều khiển DSP TI C2000 TMS320F28379D.
 *
 * Phân chia Bộ nhớ Không Xung Đột giữa CPU1 và CPU2:
 *   - RAMLS0_LS1 (0x008000, 4K Words) : Ngăn xếp .stack riêng của CPU1 (nằm dưới 64K thấp)
 *   - RAMLS2_LS5 + RAMD0_D1 (0x009000..0x00BFFF, 12K Words): Dữ liệu .bss/.const/.cinit riêng của CPU1
 *   - RAMGS0_GS7 (0x00C000..0x013DFF, 31.5K Words)         : Mã lệnh .text của CPU1 (MSEL=0)
 *   - SHM_GS7    (0x013E00..0x013FFF, 512 Words)           : Cửa sổ Shared Memory GS của CPU1 -> CPU2
 *   - CPU1_TO_CPU2_MSGRAM (0x03FC00, 1K Words)             : Dual-Port Message RAM CPU1 -> CPU2
 *   - CPU2_TO_CPU1_MSGRAM (0x03F800, 1K Words)             : Dual-Port Message RAM CPU2 -> CPU1
 */

MEMORY
{
PAGE 0 :   /* Program Memory (CPU1) */
   BEGIN                 : origin = 0x000000, length = 0x000002
   RAMM0                 : origin = 0x000122, length = 0x0002DE
   RAMGS0_GS7            : origin = 0x00C000, length = 0x007E00
   RESET                 : origin = 0x3FFFC0, length = 0x000002

PAGE 1 :   /* Data & Shared Memory (CPU1) */
   BOOT_RSVD             : origin = 0x000002, length = 0x000120
   RAMM1                 : origin = 0x000400, length = 0x000400
   CLA1_TO_CPU1_MSGRAM   : origin = 0x001480, length = 0x000080
   CPU1_TO_CLA1_MSGRAM   : origin = 0x001500, length = 0x000080
   RAMLS0_LS1            : origin = 0x008000, length = 0x001000
   RAMLS2_D1             : origin = 0x009000, length = 0x003000
   SHM_GS7_CPU1_TO_CPU2  : origin = 0x013E00, length = 0x000200
   CPU2_TO_CPU1_MSGRAM   : origin = 0x03F800, length = 0x000400
   CPU1_TO_CPU2_MSGRAM   : origin = 0x03FC00, length = 0x000400
}

SECTIONS
{
   codestart        : > BEGIN,       PAGE = 0
   .text            : > RAMGS0_GS7,  PAGE = 0
   .cinit           : > RAMM0,       PAGE = 0
   .pinit           : > RAMM0,       PAGE = 0
   .init_array      : > RAMM0,       PAGE = 0
   .switch          : > RAMGS0_GS7,  PAGE = 0
   .reset           : > RESET,       PAGE = 0, TYPE = DSECT

   .stack           : > RAMLS0_LS1,  PAGE = 1
   .ebss            : > RAMLS2_D1,   PAGE = 1
   .bss             : > RAMLS2_D1,   PAGE = 1
   .data            : > RAMLS2_D1,   PAGE = 1
   .econst          : > RAMLS2_D1,   PAGE = 1
   .const           : > RAMLS2_D1,   PAGE = 1
   .esysmem         : > RAMM1,       PAGE = 1
   .sysmem          : > RAMM1,       PAGE = 1
}
