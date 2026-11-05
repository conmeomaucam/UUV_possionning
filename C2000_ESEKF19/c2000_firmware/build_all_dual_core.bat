@echo off
setlocal
echo =========================================================================
echo   TI C2000 TMS320F28379D - DUAL-CORE HIL FIRMWARE BUILD & FLASH MASTER
echo   Kien truc: CPU1 (Master I/O) + CPU2 (Dedicated ES-EKF19) + Shared Memory
echo =========================================================================

call "%~dp0make.bat" all
if errorlevel 1 (
    echo [LOI] Bien dich dual-core that bai!
    exit /b 1
)

if "%~1"=="flash" (
    call "%~dp0make.bat" flash
)
exit /b %errorlevel%
