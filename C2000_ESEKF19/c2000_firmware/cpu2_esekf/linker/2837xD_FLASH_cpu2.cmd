/*
 * 2837xD_FLASH_cpu2.cmd
 *
 * File cấu hình bộ nhớ Flash Linker Command cho Nhân 2 (CPU2 Dedicated ES-EKF)
 * trên vi điều khiển DSP TI C2000 TMS320F28379D.
 *
 * LƯU Ý KIẾN TRÚC F2837xD: Mỗi CPU có Flash 512 KB RIÊNG, cùng dải địa chỉ 0x080000..0x0BFFFF
 * trong bản đồ bộ nhớ của chính nó (CPU2 boot-to-flash nhảy tới 0x080000 của Flash CPU2).
 * -> Không có xung đột với Flash CPU1 dù trùng địa chỉ.
 *
 * Biên dịch COFF ABI: double = 32-bit -> toàn bộ ES-EKF chạy trên FPU32 phần cứng
 * (EABI double = 64-bit giả lập phần mềm, chậm ~30-50 lần).
 * Ký hiệu linker trong COFF có tiền tố '_'.
 *
 * Toàn bộ mã ES-EKF được biên dịch với --ramfunc=on -> section .TI.ramfunc:
 * nạp ở Flash, chạy ở RAMGS (0 wait-state), sao chép trong main() bằng c2000_bsp_copy_ramfuncs().
 */

MEMORY
{
PAGE 0 :   /* Program Memory (CPU2 On-Chip Flash riêng + RAM chạy code) */
   BEGIN                 : origin = 0x080000, length = 0x000002
   FLASH_CPU2            : origin = 0x080008, length = 0x03FFD8
   RAMGS_CODE            : origin = 0x00E000, length = 0x008000   /* GS2..GS9  (32K words) */
   RESET                 : origin = 0x3FFFC0, length = 0x000002

PAGE 1 :   /* Data & Shared Memory (CPU2) */
   BOOT_RSVD             : origin = 0x000002, length = 0x000120
   RAMM0                 : origin = 0x000122, length = 0x0002DE
   RAMM1                 : origin = 0x000400, length = 0x000400
   RAMLS0_LS3            : origin = 0x008000, length = 0x002000   /* Stack 8K words (< 64K bắt buộc) */
   RAMLS4_LS5            : origin = 0x00A000, length = 0x001000
   RAMD0_D1              : origin = 0x00B000, length = 0x001000
   RAMGS_DATA            : origin = 0x016000, length = 0x005E00   /* GS10..GS15 trừ cửa sổ 0x01BE00 */
   CPU2_TO_CPU1_MSGRAM   : origin = 0x03F800, length = 0x000400
   CPU1_TO_CPU2_MSGRAM   : origin = 0x03FC00, length = 0x000400
}

SECTIONS
{
   codestart        : > BEGIN,          PAGE = 0
   .text            : > FLASH_CPU2,     PAGE = 0, ALIGN(8)
   .cinit           : > FLASH_CPU2,     PAGE = 0, ALIGN(8)
   .pinit           : > FLASH_CPU2,     PAGE = 0, ALIGN(8)
   .init_array      : > FLASH_CPU2,     PAGE = 0, ALIGN(8)
   .switch          : > FLASH_CPU2,     PAGE = 0, ALIGN(8)
   .econst          : > FLASH_CPU2,     PAGE = 0, ALIGN(8)
   .const           : > FLASH_CPU2,     PAGE = 0, ALIGN(8)
   .reset           : > RESET,          PAGE = 0, TYPE = DSECT

   .TI.ramfunc      : LOAD = FLASH_CPU2, RUN = RAMGS_CODE,
                      LOAD_START(_RamfuncsLoadStart), LOAD_SIZE(_RamfuncsLoadSize),
                      RUN_START(_RamfuncsRunStart),
                      PAGE = 0, ALIGN(8)

   .stack           : > RAMLS0_LS3,     PAGE = 1
   .ebss            : >> RAMGS_DATA | RAMLS4_LS5 | RAMD0_D1, PAGE = 1
   .bss             : >> RAMGS_DATA | RAMLS4_LS5 | RAMD0_D1, PAGE = 1
   .data            : >> RAMGS_DATA | RAMLS4_LS5 | RAMD0_D1, PAGE = 1
   .esysmem         : > RAMM1,          PAGE = 1
   .sysmem          : > RAMM1,          PAGE = 1
}
