@echo off
setlocal
powershell -NoProfile -ExecutionPolicy Bypass -File "%~dp0gateway_restart.ps1" %*
set "EC=%ERRORLEVEL%"
endlocal & exit /b %EC%
