@echo off
setlocal
call "%~dp0scripts\isaac_python.bat" "%~dp0validate_euroc.py" %*
if errorlevel 1 pause
