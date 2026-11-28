@echo off
setlocal
call "%~dp0scripts\isaac_python.bat" "%~dp0set_trajectory.py" %*
if errorlevel 1 pause
