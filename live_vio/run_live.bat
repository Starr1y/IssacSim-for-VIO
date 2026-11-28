@echo off
chcp 65001 >nul
call "%~dp0..\scripts\isaac_python.bat" "%~dp0run_live.py" %*
if errorlevel 1 pause
