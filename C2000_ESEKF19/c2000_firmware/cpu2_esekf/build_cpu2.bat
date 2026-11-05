@echo off
setlocal
echo =========================================================================
echo   [CPU2] BIEN DICH NHAN 2 (DEDICATED ES-EKF19 ENGINE) - TMS320F28379D
echo   Nhiem vu: FPU32 + TMU0 + Giai thuat toan ES-EKF 19 trang thai
echo =========================================================================

set "FW_ROOT=C:\Users\Thinkpad\Desktop\BORESIGHT_ES_EKF\C2000_ESEKF19\c2000_firmware"
set "CPU2_DIR=%FW_ROOT%\cpu2_esekf"
set "COMMON_DIR=%FW_ROOT%\common"
set "TARGET_DIR=%FW_ROOT%\target_config"
set "CODEGEN_DIR=%FW_ROOT%\..\codegen_src"
set "BUILD_DIR=%FW_ROOT%\build"
set "BUILD_CPU2=%BUILD_DIR%\cpu2"
set "BUILD_BIN=%BUILD_DIR%\bin"

set "CL2000=C:\ti\ccs2101\ccs\tools\compiler\ti-cgt-c2000_25.11.1.LTS\bin\cl2000.exe"
set "CGT_INC=C:\ti\ccs2101\ccs\tools\compiler\ti-cgt-c2000_25.11.1.LTS\include"
set "RTS_LIB=C:\ti\ccs2101\ccs\tools\compiler\ti-cgt-c2000_25.11.1.LTS\lib\rts2800_fpu32_eabi.lib"
set "DSLITE=C:\ti\ccs2101\ccs\ccs_base\DebugServer\bin\DSLite.exe"
set "TI_APPDATA_DIR=%LOCALAPPDATA%"

if not exist "%BUILD_CPU2%" mkdir "%BUILD_CPU2%"
if not exist "%BUILD_BIN%" mkdir "%BUILD_BIN%"

set "MATH_SRCS="%CODEGEN_DIR%\diag.c" "%CODEGEN_DIR%\esekf19_align.c" "%CODEGEN_DIR%\esekf19_align_data.c" "%CODEGEN_DIR%\esekf19_align_initialize.c" "%CODEGEN_DIR%\esekf19_align_terminate.c" "%CODEGEN_DIR%\esekf19_dvl_model.c" "%CODEGEN_DIR%\esekf19_init.c" "%CODEGEN_DIR%\esekf19_inject_error.c" "%CODEGEN_DIR%\esekf19_step.c" "%CODEGEN_DIR%\eye.c" "%CODEGEN_DIR%\gravity_fossen.c" "%CODEGEN_DIR%\mldivide.c" "%CODEGEN_DIR%\mrdivide_helper.c" "%CODEGEN_DIR%\norm.c" "%CODEGEN_DIR%\xgetrf.c""

echo.
echo [CPU2] Dang bien dich ma nguon CPU2 vao thu muc build\cpu2...
"%CL2000%" -v28 -ml -mt --float_support=fpu32 --tmu_support=tmu0 --fp_mode=relaxed --abi=eabi -O3 --opt_for_speed=3 --diag_suppress=1558,2614 --advice:performance=none -DBUILD_CPU2 --include_path="%CGT_INC%" --include_path="%COMMON_DIR%\include" --include_path="%CPU2_DIR%\esekf_engine" --include_path="%CPU2_DIR%\app" --include_path="%CODEGEN_DIR%" --obj_directory="%BUILD_CPU2%" "%CPU2_DIR%\app\c2000_cpu2_main.c" "%COMMON_DIR%\src\c2000_bsp_sys.c" "%COMMON_DIR%\src\c2000_shared_ipc.c" "%CPU2_DIR%\esekf_engine\c2000_esekf_core.c" %MATH_SRCS% --run_linker --heap_size=0x400 --stack_size=0x1000 --output_file="%BUILD_BIN%\cpu2_esekf.out" --map_file="%BUILD_BIN%\cpu2_esekf.map" "%RTS_LIB%" "%CPU2_DIR%\linker\2837xD_RAM_cpu2.cmd"

if errorlevel 1 (
    echo [LOI] Bien dich CPU2 that bai!
    exit /b 1
)
echo   -^> Da tao thanh cong: %BUILD_BIN%\cpu2_esekf.out

copy /Y "%BUILD_BIN%\cpu2_esekf.out" "%BUILD_BIN%\esekf19_c2000_cpu2.out" >nul
copy /Y "%BUILD_BIN%\cpu2_esekf.map" "%BUILD_BIN%\esekf19_c2000_cpu2.map" >nul

if "%~1"=="flash" (
    echo [CPU2] Dang nap firmware CPU2 qua JTAG XDS100v2...
    "%DSLITE%" load -c "%TARGET_DIR%\TMS320F28379D_XDS100v2.ccxml" -f "%BUILD_BIN%\cpu2_esekf.out"
)
exit /b 0
