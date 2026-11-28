@echo off
chcp 65001 >nul
"D:\isaac-sim-standalone-6.2.0\kit\python\python.exe" -u "%~dp0manual_flight.py" %*
pause
