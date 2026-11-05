/*
 * 2837xD_RAM_ESEKF19_lnk_cpu2.cmd
 *
 * File cấu hình bộ nhớ Linker Command cho Nhân 2 (CPU2) chuyên trách giải thuật
 * lọc dẫn đường ES-EKF 19 trạng thái trên vi điều khiển DSP TI C2000 TMS320F28379D.
 *
 * Phân chia Bộ nhớ Dành riêng cho CPU2 (Không Xung Đột với CPU1):
 *   - Program Memory (PAGE 0):
 *       * RAMGS2_GS15 (0x00E000..0x01BDFF, 56.5K Words): Toàn bộ mã lệnh .text của thuật toán ES-EKF19
 *       * RAMLS4_LS5  (0x00A000..0x00AFFF, 4K Words)   : Vùng tràn .text và các bảng .cinit / .pinit
 *   - Data Memory (PAGE 1):
 *       * RAMLS0_LS1  (0x008000..0x008FFF, 4K Words)   : Ngăn xếp .stack riêng của CPU2
 *       * RAMLS2_LS3  (0x009000..0x009FFF, 4K Words)   : Ma trận hiệp phương sai P, ma trận F, A (.bss/.data)
 *       * RAMD0_D1    (0x00B000..0x00BFFF, 4K Words)   : Hằng số lượng giác và bảng tra (.const/.econst)
 *       * RAMM1       (0x000400..0x0007FF, 1K Words)   : Bộ nhớ heap động .sysmem
 *   - Shared Memory Hardware (Dual-Port Message RAM):
 *       * CPU1_TO_CPU2_MSGRAM (0x03FC00, 1K Words)     : Đọc khung cảm biến từ CPU1
 *       * CPU2_TO_CPU1_MSGRAM (0x03F800, 1K Words)     : Ghi nghiệm trạng thái 20x1 sang CPU1
 *       * SHM_GS15    (0x01BE00..0x01BFFF, 512 Words)  : Cửa sổ Shared Memory phản chiếu sang CPU1
 */

MEMORY
{
PAGE 0 :   /* Program Memory (CPU2) */
   BEGIN                 : origin = 0x000000, length = 0x000002
   RAMM0                 : origin = 0x000122, length = 0x0002DE
   RAMLS4_LS5            : origin = 0x00A000, length = 0x001000
   RAMGS2_GS15           : origin = 0x00E000, length = 0x00DE00
   RESET                 : origin = 0x3FFFC0, length = 0x000002

PAGE 1 :   /* Data & Shared Memory (CPU2) */
   BOOT_RSVD             : origin = 0x000002, length = 0x000120
   RAMM1                 : origin = 0x000400, length = 0x000400
   RAMLS0_LS1            : origin = 0x008000, length = 0x001000
   RAMLS2_LS3            : origin = 0x009000, length = 0x001000
   RAMD0_D1              : origin = 0x00B000, length = 0x001000
   SHM_GS15_CPU2_TO_CPU1 : origin = 0x01BE00, length = 0x000200
   CPU2_TO_CPU1_MSGRAM   : origin = 0x03F800, length = 0x000400
   CPU1_TO_CPU2_MSGRAM   : origin = 0x03FC00, length = 0x000400
}

SECTIONS
{
   codestart        : > BEGIN,                          PAGE = 0
   .text            : >> RAMGS2_GS15 | RAMLS4_LS5,      PAGE = 0
   .cinit           : > RAMLS4_LS5,                     PAGE = 0
   .pinit           : > RAMLS4_LS5,                     PAGE = 0
   .init_array      : > RAMLS4_LS5,                     PAGE = 0
   .switch          : > RAMGS2_GS15,                    PAGE = 0
   .reset           : > RESET,                          PAGE = 0, TYPE = DSECT

   .stack           : > RAMLS0_LS1,                     PAGE = 1
   .ebss            : >> RAMLS2_LS3 | RAMD0_D1,         PAGE = 1
   .bss             : >> RAMLS2_LS3 | RAMD0_D1,         PAGE = 1
   .data            : >> RAMLS2_LS3 | RAMD0_D1,         PAGE = 1
   .econst          : >> RAMD0_D1 | RAMLS2_LS3,         PAGE = 1
   .const           : >> RAMD0_D1 | RAMLS2_LS3,         PAGE = 1
   .esysmem         : > RAMM1,                          PAGE = 1
   .sysmem          : > RAMM1,                          PAGE = 1
}
