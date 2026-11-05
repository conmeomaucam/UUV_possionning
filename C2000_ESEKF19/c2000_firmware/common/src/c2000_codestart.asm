;/*
; * c2000_codestart.asm
; * Entry point branch for TI C2000 TMS320F28379D Boot ROM to jump to _c_int00
; * codestart dat tai BEGIN (2 words: 0x080000 hoac 0x0C0000)
; * wd_disable dat tai .text (Flash Bank) de vo hieu hoa Watchdog truoc _c_int00
; */
    .ref _c_int00
    .def code_start
    .def _code_start

    .sect "codestart"
code_start:
_code_start:
    LB wd_disable

    .sect ".text"
wd_disable:
    SETC OBJMODE
    EALLOW
    MOVZ DP, #7029h>>6
    MOV @7029h, #0068h
    EDIS
    LB _c_int00



