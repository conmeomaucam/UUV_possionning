@echo off
setlocal
echo =========================================================================
echo   [CPU1] BIEN DICH NHAN 1 (MASTER EXECUTIVE) - TMS320F28379D
echo   Nhiem vu: SCIA 921600 bps + VCU-II CRC-16 + CLA1 + Shared Memory IPC
echo =========================================================================

set "FW_ROOT=C:\Users\Thinkpad\Desktop\BORESIGHT_ES_EKF\C2000_ESEKF19\c2000_firmware"
set "CPU1_DIR=%FW_ROOT%\cpu1_master"
set "COMMON_DIR=%FW_ROOT%\common"
set "TARGET_DIR=%FW_ROOT%\target_config"
set "BUILD_DIR=%FW_ROOT%\build"
set "BUILD_CPU1=%BUILD_DIR%\cpu1"
set "BUILD_BIN=%BUILD_DIR%\bin"

set "CL2000=C:\ti\ccs2101\ccs\tools\compiler\ti-cgt-c2000_25.11.1.LTS\bin\cl2000.exe"
set "CGT_INC=C:\ti\ccs2101\ccs\tools\compiler\ti-cgt-c2000_25.11.1.LTS\include"
set "RTS_LIB=C:\ti\ccs2101\ccs\tools\compiler\ti-cgt-c2000_25.11.1.LTS\lib\rts2800_fpu32_eabi.lib"
set "DSLITE=C:\ti\ccs2101\ccs\ccs_base\DebugServer\bin\DSLite.exe"
set "TI_APPDATA_DIR=%LOCALAPPDATA%"

if not exist "%BUILD_CPU1%" mkdir "%BUILD_CPU1%"
if not exist "%BUILD_BIN%" mkdir "%BUILD_BIN%"

echo.
echo [CPU1] Dang bien dich ma nguon CPU1 vao thu muc build\cpu1...
"%CL2000%" -v28 -ml -mt --float_support=fpu32 --tmu_support=tmu0 --vcu_support=vcu2 --cla_support=cla1 --fp_mode=relaxed --abi=eabi -O3 --opt_for_speed=5 --diag_suppress=1558,2614 --advice:performance=none -DBUILD_CPU1 --include_path="%CGT_INC%" --include_path="%COMMON_DIR%\include" --include_path="%CPU1_DIR%\drivers" --include_path="%CPU1_DIR%\app" --obj_directory="%BUILD_CPU1%" "%CPU1_DIR%\app\c2000_cpu1_main.c" "%COMMON_DIR%\src\c2000_bsp_sys.c" "%COMMON_DIR%\src\c2000_shared_ipc.c" "%CPU1_DIR%\drivers\c2000_scia_driver.c" "%CPU1_DIR%\drivers\c2000_vcu2_crc.c" "%CPU1_DIR%\drivers\c2000_cla_preproc.c" --run_linker --heap_size=0x400 --stack_size=0x800 --output_file="%BUILD_BIN%\cpu1_master.out" --map_file="%BUILD_BIN%\cpu1_master.map" "%RTS_LIB%" "%CPU1_DIR%\linker\2837xD_RAM_cpu1.cmd"

if errorlevel 1 (
    echo [LOI] Bien dich CPU1 that bai!
    exit /b 1
)
echo   -^> Da tao thanh cong: %BUILD_BIN%\cpu1_master.out

copy /Y "%BUILD_BIN%\cpu1_master.out" "%BUILD_BIN%\esekf19_c2000_hil.out" >nul
copy /Y "%BUILD_BIN%\cpu1_master.map" "%BUILD_BIN%\esekf19_c2000_hil.map" >nul

if "%~1"=="flash" (
    echo [CPU1] Dang nap firmware CPU1 qua JTAG XDS100v2...
    "%DSLITE%" load -c "%TARGET_DIR%\TMS320F28379D_XDS100v2.ccxml" -f "%BUILD_BIN%\cpu1_master.out"
)
exit /b 0
