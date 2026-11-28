@echo off
chcp 65001 >nul
call "%~dp0..\scripts\isaac_python.bat" "%~dp0manual_flight.py" %*
pause
