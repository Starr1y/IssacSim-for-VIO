@echo off
setlocal
"D:\isaac-sim-standalone-6.2.0\kit\python\python.exe" "%~dp0set_trajectory.py" %*
if errorlevel 1 pause
