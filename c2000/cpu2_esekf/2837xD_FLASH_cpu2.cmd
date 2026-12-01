--entry_point=code_start
--stack_size=0x1800

MEMORY
{
PAGE 0 :
   BEGIN           	: origin = 0x080000, length = 0x000002
   RAMM0           	: origin = 0x0000A2, length = 0x00035E
   RAMLS0          	: origin = 0x008000, length = 0x000800
   RAMGS_EXEC       : origin = 0x010000, length = 0x00BFF8     /* RAMGS4..RAMGS15 (48K words = 96 KB) chay RAM 200 MHz */

   RESET       		: origin = 0x3FFFC0, length = 0x000002

   /* Flash sectors */
   FLASHA           : origin = 0x080002, length = 0x001FFE	/* on-chip Flash */
   FLASHB           : origin = 0x082000, length = 0x002000	/* on-chip Flash */
   FLASHC           : origin = 0x084000, length = 0x002000	/* on-chip Flash */
   FLASHD           : origin = 0x086000, length = 0x002000	/* on-chip Flash */
   FLASHE           : origin = 0x088000, length = 0x008000	/* on-chip Flash */
   FLASHF           : origin = 0x090000, length = 0x008000	/* on-chip Flash */
   FLASH_GHI        : origin = 0x098000, length = 0x018000	/* Contiguous Sectors G+H+I (96K words) for .TI.ramfunc LOAD */
   FLASHJ           : origin = 0x0B0000, length = 0x008000	/* on-chip Flash */
   FLASHK           : origin = 0x0B8000, length = 0x002000	/* on-chip Flash */
   FLASHL           : origin = 0x0BA000, length = 0x002000	/* on-chip Flash */
   FLASHM           : origin = 0x0BC000, length = 0x002000	/* on-chip Flash */
   FLASHN           : origin = 0x0BE000, length = 0x001FF0	/* on-chip Flash */

PAGE 1 :
   BOOT_RSVD       : origin = 0x000002, length = 0x0000A0     /* Part of M0, BOOT rom will use this for stack */
   RAMM1           : origin = 0x000400, length = 0x0003F8     /* on-chip RAM block M1 */
   RAMLS_STACK     : origin = 0x008800, length = 0x002000     /* Stack 8K words (16 KB) for ES-EKF matrix math */
   RAMD0           : origin = 0x00B000, length = 0x000800
   RAMD1           : origin = 0x00B800, length = 0x000800

   RAMLS5          : origin = 0x00A800, length = 0x000800

   RAMGS0          : origin = 0x00C000, length = 0x001000
   RAMGS1          : origin = 0x00D000, length = 0x001000
   RAMGS2          : origin = 0x00E000, length = 0x001000
   RAMGS3          : origin = 0x00F000, length = 0x001000

   CPU2TOCPU1RAM   : origin = 0x03F800, length = 0x000400
   CPU1TOCPU2RAM   : origin = 0x03FC00, length = 0x000400
}

SECTIONS
{
   /* Allocate program areas: */
   .cinit              : > FLASHB | FLASHC | FLASHD | FLASHE | FLASHF PAGE = 0, ALIGN(8)
   .text               : >> FLASHB | FLASHC | FLASHD | FLASHE      PAGE = 0, ALIGN(8)
   codestart           : > BEGIN       PAGE = 0, ALIGN(8)

   /* Allocate uninitalized data sections: */
   .stack              : > RAMLS_STACK  PAGE = 1

   /* Initalized sections go in Flash */
   .switch             : >> FLASHB | FLASHC | FLASHD | FLASHE      PAGE = 0, ALIGN(8)
   .reset              : > RESET,      PAGE = 0, TYPE = DSECT

#if defined(__TI_EABI__)
   .init_array         : >> FLASHB | FLASHC | FLASHD,              PAGE = 0, ALIGN(8)
   .bss                : >> RAMLS5 | RAMD0 | RAMD1 | RAMGS2,       PAGE = 1
   .bss:output         : > RAMLS5,       PAGE = 1
   .bss:cio            : > RAMLS5,       PAGE = 1
   .data               : > RAMLS5,       PAGE = 1
   .sysmem             : > RAMLS5,       PAGE = 1
   /* Initalized sections go in Flash */
   .const              : > FLASHF,       PAGE = 0,       ALIGN(8)
#else
   .pinit              : >> FLASHB | FLASHC | FLASHD | FLASHE,     PAGE = 0, ALIGN(8)
   .ebss               : >> RAMLS5 | RAMGS0 | RAMGS1,    PAGE = 1
   .esysmem            : > RAMLS5,       PAGE = 1
   .cio                : > RAMLS5,       PAGE = 1
   /* Initalized sections go in Flash */
   .econst             : >> FLASHF       PAGE = 0, ALIGN(8)
#endif

   SHARERAMGS0		: > RAMGS0,		PAGE = 1, type = NOINIT
   SHARERAMGS1		: > RAMGS1,		PAGE = 1, type = NOINIT
   SHARERAMGS2		: > RAMGS2,		PAGE = 1, type = NOINIT

#ifdef __TI_COMPILER_VERSION__
    #if __TI_COMPILER_VERSION__ >= 15009000
        #if defined(__TI_EABI__)
            .TI.ramfunc : LOAD = FLASH_GHI,
                          RUN = RAMGS_EXEC,
                          LOAD_START(RamfuncsLoadStart),
                          LOAD_SIZE(RamfuncsLoadSize),
                          LOAD_END(RamfuncsLoadEnd),
                          RUN_START(RamfuncsRunStart),
                          RUN_SIZE(RamfuncsRunSize),
                          RUN_END(RamfuncsRunEnd),
                          PAGE = 0, ALIGN(8)
            {
                *(.TI.ramfunc)
                esekf19_step.obj (.text)
                esekf19_align.obj (.text)
                esekf19_init.obj (.text)
                gravity_fossen.obj (.text)
                diag.obj (.text)
                eye.obj (.text)
                esekf19_align_initialize.obj (.text)
                c2000_esekf_core.obj (.text)
                mldivide.obj (.text)
                mrdivide_helper.obj (.text)
                esekf19_dvl_model.obj (.text)
                esekf19_inject_error.obj (.text)
                norm.obj (.text)
                xgetrf.obj (.text)
                -lrts2800_fpu32_eabi.lib<fd_mpy28.asm.obj fd_add28.asm.obj fd_sub28.asm.obj fd_div28.asm.obj fd_cmp28.asm.obj fd_neg28.asm.obj fd_tofsfpu32.asm.obj fs_tofdfpu32.asm.obj fs_div28.asm.obj i_tofd28.asm.obj l_tofd28.asm.obj fd_toi28.asm.obj fd_tol28.asm.obj s_sin.c.obj s_cos.c.obj s_tan.c.obj k_sin.c.obj k_cos.c.obj k_tan.c.obj e_atan2.c.obj s_atan.c.obj e_sqrt.c.obj e_asin.c.obj e_acos.c.obj e_exp.c.obj e_pow.c.obj e_rem_pio2.c.obj k_rem_pio2.c.obj s_scalbn.c.obj s_copysign.c.obj s_floor.c.obj s_ceil.c.obj ti_fmax.c.obj> (.text)
            }
        #else
            .TI.ramfunc : LOAD = FLASHB | FLASHC | FLASHD | FLASHE,
                          RUN = RAMGS_EXEC,
                          LOAD_START(_RamfuncsLoadStart),
                          LOAD_SIZE(_RamfuncsLoadSize),
                          LOAD_END(_RamfuncsLoadEnd),
                          RUN_START(_RamfuncsRunStart),
                          RUN_SIZE(_RamfuncsRunSize),
                          RUN_END(_RamfuncsRunEnd),
                          PAGE = 0, ALIGN(8)
            {
                *(.TI.ramfunc)
                esekf19_step.obj (.text)
                esekf19_align.obj (.text)
                c2000_esekf_core.obj (.text)
                mldivide.obj (.text)
                mrdivide_helper.obj (.text)
                esekf19_dvl_model.obj (.text)
                esekf19_inject_error.obj (.text)
                norm.obj (.text)
                xgetrf.obj (.text)
            }
        #endif
    #else
   ramfuncs            : LOAD = FLASHB | FLASHC | FLASHD | FLASHE,
                         RUN = RAMGS_EXEC,
                         LOAD_START(_RamfuncsLoadStart),
                         LOAD_SIZE(_RamfuncsLoadSize),
                         LOAD_END(_RamfuncsLoadEnd),
                         RUN_START(_RamfuncsRunStart),
                         RUN_SIZE(_RamfuncsRunSize),
                         RUN_END(_RamfuncsRunEnd),
                         PAGE = 0, ALIGN(8)
    #endif
#endif

   /* The following section definitions are required when using the IPC API Drivers */
    GROUP : > CPU2TOCPU1RAM, PAGE = 1
    {
        PUTBUFFER
        PUTWRITEIDX
        GETREADIDX
    }

    GROUP : > CPU1TOCPU2RAM, PAGE = 1
    {
        GETBUFFER :    TYPE = DSECT
        GETWRITEIDX :  TYPE = DSECT
        PUTREADIDX :   TYPE = DSECT
    }

   MSGRAM_CPU1_TO_CPU2 : > CPU1TOCPU2RAM, PAGE = 1, type = NOINIT
   MSGRAM_CPU2_TO_CPU1 : > CPU2TOCPU1RAM, PAGE = 1, type = NOINIT
}
