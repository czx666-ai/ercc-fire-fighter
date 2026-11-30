@echo off
setlocal
powershell.exe -NoLogo -NoProfile -ExecutionPolicy Bypass -File "%~dp0setup-windows.ps1" %*
set "result=%ERRORLEVEL%"
if not "%result%"=="0" echo Setup failed. Exit code %result%.
pause
exit /b %result%
