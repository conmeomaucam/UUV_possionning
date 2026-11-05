@echo off
setlocal
call "%~dp0make.bat" flash %*
exit /b %errorlevel%
