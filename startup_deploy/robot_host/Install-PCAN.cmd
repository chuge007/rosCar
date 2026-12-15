@echo off
setlocal
powershell -NoProfile -ExecutionPolicy Bypass -File "%~dp0install_pcan.ps1" %*
set RC=%ERRORLEVEL%
echo.
echo ExitCode=%RC%
if not "%1"=="-CheckOnly" pause
exit /b %RC%
