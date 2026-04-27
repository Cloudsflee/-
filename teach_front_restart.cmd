@echo off
setlocal
powershell -NoProfile -ExecutionPolicy Bypass -File "%~dp0teach_front_restart.ps1" %*
set "EC=%ERRORLEVEL%"
endlocal & exit /b %EC%
