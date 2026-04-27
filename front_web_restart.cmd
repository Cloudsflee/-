@echo off
setlocal
powershell -NoProfile -ExecutionPolicy Bypass -File "%~dp0front_web_restart.ps1" %*
set "EC=%ERRORLEVEL%"
endlocal & exit /b %EC%
