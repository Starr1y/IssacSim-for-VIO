@echo off
setlocal
call "%~dp0scripts\isaac_python.bat" "%~dp0launch_environment.py" %*
if errorlevel 1 pause
