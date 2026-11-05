@echo off
setlocal

set "PRJ_ROOT=%~dp0"
if "%PRJ_ROOT:~-1%"=="\" set "PRJ_ROOT=%PRJ_ROOT:~0,-1%"

cd /d "%PRJ_ROOT%\C2000_ESEKF19\c2000_firmware"
call flash_c2000.bat
exit /b %errorlevel%
