@echo off
setlocal

rem ==============================================================================
rem flash_c2000.bat - TI C2000 Dual-Core Flash Programming Utility
rem Nap truc tiep ca 2 nhan CPU1 va CPU2 xuong On-Chip Flash qua JTAG DSLite.exe
rem ==============================================================================

set "FW_ROOT=%~dp0"
if "%FW_ROOT:~-1%"=="\" set "FW_ROOT=%FW_ROOT:~0,-1%"

set "TI_APPDATA_DIR=%FW_ROOT%\build\ti_appdata"
if not exist "%TI_APPDATA_DIR%" mkdir "%TI_APPDATA_DIR%"

set "DSLITE=C:\ti\ccs2101\ccs\ccs_base\DebugServer\bin\DSLite.exe"
set "CCXML=%FW_ROOT%\target_config\TMS320F28379D_XDS100v2.ccxml"
set "CPU1_OUT=%FW_ROOT%\build\bin\cpu1_master.out"
set "CPU2_OUT=%FW_ROOT%\build\bin\cpu2_esekf.out"

if not exist "%DSLITE%" (
    echo [LOI] Khong tim thay DSLite.exe tai: %DSLITE%
    exit /b 1
)
if not exist "%CCXML%" (
    echo [LOI] Khong tim thay file CCXML tai: %CCXML%
    exit /b 1
)
if not exist "%CPU1_OUT%" (
    echo [LOI] File nhan CPU1 chua duoc bien dich: %CPU1_OUT%
    exit /b 1
)
if not exist "%CPU2_OUT%" (
    echo [LOI] File nhan CPU2 chua duoc bien dich: %CPU2_OUT%
    exit /b 1
)

echo =========================================================================
echo [1/2] Dang nap CPU2 vao On-Chip Flash (Core 2: C28xx_CPU2, 0x080000)...
echo =========================================================================
"%DSLITE%" flash -c "%CCXML%" -n 2 -e "%CPU2_OUT%"

echo.
echo =========================================================================
echo [2/2] Dang nap CPU1 vao On-Chip Flash (Core 0: C28xx_CPU1, 0x080000) va Reset Run...
echo =========================================================================
"%DSLITE%" flash -c "%CCXML%" -n 0 -e -r 1 -u "%CPU1_OUT%"

echo.
echo =========================================================================
echo [FLASH HOAN TAT] Ca 2 nhan CPU1 va CPU2 da duoc nap thanh cong vao Flash!
echo   Quan sat 2 den LED LD2 (Xanh) va LD3 (Do) tren mach nhay 6 lan de xac nhan.
echo =========================================================================
exit /b 0
