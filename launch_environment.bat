@echo off
setlocal
set "PYTHONPATH=D:\isaac-sim-standalone-6.2.0\site"
set "CARB_APP_PATH=D:\isaac-sim-standalone-6.2.0\kit"
set "ISAAC_PATH=D:\isaac-sim-standalone-6.2.0"
set "EXP_PATH=D:\isaac-sim-standalone-6.2.0\apps"
"D:\isaac-sim-standalone-6.2.0\kit\python\python.exe" -u "%~dp0launch_environment.py" %*
if errorlevel 1 pause
