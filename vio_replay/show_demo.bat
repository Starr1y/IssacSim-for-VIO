@echo off
setlocal
chcp 65001 >nul
if not defined ISAAC_WSL_DISTRO set "ISAAC_WSL_DISTRO=Ubuntu-22.04"
wsl.exe -d "%ISAAC_WSL_DISTRO%" --cd "%~dp0." --exec bash ./show_demo.sh
if errorlevel 1 pause
