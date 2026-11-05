@echo off
setlocal
set "TI_APPDATA_DIR=%LOCALAPPDATA%"
if "%TI_APPDATA_DIR%"=="" set "TI_APPDATA_DIR=%USERPROFILE%\AppData\Local"
rem ==============================================================================
rem make.bat - TI C2000 Build System Command-Line Tool
rem Usage:
rem   make.bat [all]      - Compile CPU1 and CPU2
rem   make.bat cpu1       - Compile CPU1 master
rem   make.bat cpu2       - Compile CPU2 ES-EKF
rem   make.bat flash      - Flash CPU1 and CPU2 via JTAG
rem   make.bat flash-cpu1 - Flash CPU1
rem   make.bat flash-cpu2 - Flash CPU2
rem   make.bat clean      - Clean build directory
rem   make.bat help       - Show help
rem ==============================================================================

set "FW_ROOT=%~dp0"
if "%FW_ROOT:~-1%"=="\" set "FW_ROOT=%FW_ROOT:~0,-1%"

set "GMAKE=C:\ti\ccs2101\ccs\utils\bin\gmake.exe"

if not exist "%GMAKE%" (
    where gmake.exe >nul 2>&1
    if not errorlevel 1 (
        set "GMAKE=gmake"
    ) else (
        where make.exe >nul 2>&1
        if not errorlevel 1 (
            set "GMAKE=make"
        ) else (
            echo [LOI] Khong tim thay gmake hoac make! Vui long kiem tra TI CCS tai C:\ti\ccs2101!
            exit /b 1
        )
    )
)

if "%~1"=="" (
    "%GMAKE%" -f "%FW_ROOT%\Makefile" all
) else (
    "%GMAKE%" -f "%FW_ROOT%\Makefile" %*
)

exit /b %errorlevel%
