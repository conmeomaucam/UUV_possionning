@echo off
chcp 65001 >nul
echo =========================================================================
echo   BIEN DICH & NAP FIRMWARE DUAL-CORE (CPU1 + CPU2) TMS320F28379D
echo   Kien truc: Shared Memory + IPC + CLA1 + FPU32 + TMU0 + VCU-II
echo =========================================================================

set "FW_DIR=%~dp0"
set "SRC_DIR=%FW_DIR%..\codegen_src"
set "CL2000=C:\ti\ccs2101\ccs\tools\compiler\ti-cgt-c2000_25.11.1.LTS\bin\cl2000.exe"
set "CGT_INC=C:\ti\ccs2101\ccs\tools\compiler\ti-cgt-c2000_25.11.1.LTS\include"
set "RTS_LIB=C:\ti\ccs2101\ccs\tools\compiler\ti-cgt-c2000_25.11.1.LTS\lib\rts2800_fpu32_eabi.lib"
set "DSLITE=C:\ti\ccs2101\ccs\ccs_base\DebugServer\bin\DSLite.exe"
set "TI_APPDATA_DIR=%LOCALAPPDATA%"

set "SHARED_SRCS="%SRC_DIR%\diag.c" "%SRC_DIR%\esekf19_align.c" "%SRC_DIR%\esekf19_align_data.c" "%SRC_DIR%\esekf19_align_initialize.c" "%SRC_DIR%\esekf19_align_terminate.c" "%SRC_DIR%\esekf19_dvl_model.c" "%SRC_DIR%\esekf19_init.c" "%SRC_DIR%\esekf19_inject_error.c" "%SRC_DIR%\esekf19_step.c" "%SRC_DIR%\eye.c" "%SRC_DIR%\gravity_fossen.c" "%SRC_DIR%\mldivide.c" "%SRC_DIR%\mrdivide_helper.c" "%SRC_DIR%\norm.c" "%SRC_DIR%\xgetrf.c""

echo.
echo [1/4] Bien dich Firmware NHAN 1 (CPU1 Master Executive: SCIA 921600 bps + VCU2 + CLA1 + IPC)...
"%CL2000%" -v28 -ml -mt --float_support=fpu32 --tmu_support=tmu0 --vcu_support=vcu2 --cla_support=cla1 --fp_mode=relaxed --abi=eabi -O3 --opt_for_speed=5 --diag_suppress=1558,2614 --advice:performance=none -DBUILD_CPU1 ^
  --include_path="%CGT_INC%" --include_path="%FW_DIR%" ^
  --obj_directory="%FW_DIR%" ^
  "%FW_DIR%c2000_hil_main.c" ^
  "%FW_DIR%c2000_bsp_sys.c" ^
  "%FW_DIR%c2000_scia_driver.c" ^
  "%FW_DIR%c2000_vcu2_crc.c" ^
  "%FW_DIR%c2000_cla_preproc.c" ^
  "%FW_DIR%c2000_shared_ipc.c" ^
  --run_linker --heap_size=0x400 --stack_size=0x800 ^
  --output_file="%FW_DIR%esekf19_c2000_hil.out" ^
  --map_file="%FW_DIR%esekf19_c2000_hil.map" ^
  "%RTS_LIB%" "%FW_DIR%2837xD_RAM_ESEKF19_lnk_cpu1.cmd"

if %ERRORLEVEL% NEQ 0 (
    echo [LOI] Bien dich CPU1 that bai!
    pause
    exit /b 1
)
echo   -^> Da tao thanh cong: %FW_DIR%esekf19_c2000_hil.out

echo.
echo [2/4] Bien dich Firmware NHAN 2 (CPU2 Dedicated ES-EKF19 Co-Processor: FPU32 + TMU0 + Shared Memory)...
"%CL2000%" -v28 -ml -mt --float_support=fpu32 --tmu_support=tmu0 --fp_mode=relaxed --abi=eabi -O3 --opt_for_speed=3 --diag_suppress=1558,2614 --advice:performance=none -DBUILD_CPU2 ^
  --include_path="%CGT_INC%" --include_path="%SRC_DIR%" --include_path="%FW_DIR%" ^
  --obj_directory="%FW_DIR%" ^
  "%FW_DIR%c2000_cpu2_esekf_main.c" ^
  "%FW_DIR%c2000_bsp_sys.c" ^
  "%FW_DIR%c2000_shared_ipc.c" ^
  "%FW_DIR%c2000_esekf_core.c" ^
  %SHARED_SRCS% ^
  --run_linker --heap_size=0x400 --stack_size=0x1000 ^
  --output_file="%FW_DIR%esekf19_c2000_cpu2.out" ^
  --map_file="%FW_DIR%esekf19_c2000_cpu2.map" ^
  "%RTS_LIB%" "%FW_DIR%2837xD_RAM_ESEKF19_lnk_cpu2.cmd"

if %ERRORLEVEL% NEQ 0 (
    echo [LOI] Bien dich CPU2 that bai!
    pause
    exit /b 1
)
echo   -^> Da tao thanh cong: %FW_DIR%esekf19_c2000_cpu2.out

echo.
echo [3/4] Nap Firmware CPU1 xuong chip qua JTAG XDS100v2 (DSLite.exe)...
"%DSLITE%" load -c "%FW_DIR%TMS320F28379D_XDS100v2.ccxml" -f "%FW_DIR%esekf19_c2000_hil.out"
if %ERRORLEVEL% NEQ 0 (
    echo   -^> Thu lenh flash:
    "%DSLITE%" flash -c "%FW_DIR%TMS320F28379D_XDS100v2.ccxml" -e -u "%FW_DIR%esekf19_c2000_hil.out"
)

echo.
echo [4/4] Nap Firmware CPU2 xuong RAM CPU2 qua JTAG (Tuy chon Dual-Core)...
"%DSLITE%" load -c "%FW_DIR%TMS320F28379D_XDS100v2.ccxml" -f "%FW_DIR%esekf19_c2000_cpu2.out"
if %ERRORLEVEL% NEQ 0 (
    echo   -^> CPU1 se tu danh thuc CPU2 qua IPC BOOTROM boot tu GS RAM!
)

echo.
echo =========================================================================
echo   HOAN TAT! Quan sat den LED Do (LD3) va Xanh (LD2) nhay tren mach C2000!
echo =========================================================================
