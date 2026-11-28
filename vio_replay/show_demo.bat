@echo off
chcp 65001 >nul
wsl.exe -d Ubuntu-22.04 -- bash "/mnt/d/IssacProjects/IsaacSim_OpenVINS_基础环境/vio_replay/show_demo.sh"
if errorlevel 1 pause
