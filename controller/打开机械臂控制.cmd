@echo off
setlocal
set "armPort=%~1"
if not defined armPort set "armPort=COM3"
powershell.exe -NoProfile -File "%~dp0Control-Arm.ps1" -Port "%armPort%"
set "armResult=%ERRORLEVEL%"
if not "%armResult%"=="0" pause
exit /b %armResult%
