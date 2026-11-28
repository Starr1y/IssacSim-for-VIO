@echo off
setlocal
if "%~1"=="" (
 echo Usage: evaluate_zone.bat rich^|repeating^|weak [height_m]
 exit /b 1
)
if "%~2"=="" (
 "D:\isaac-sim-standalone-6.2.0\kit\python\python.exe" -u "%~dp0run_evaluation_zone.py" --zone "%~1"
) else (
 "D:\isaac-sim-standalone-6.2.0\kit\python\python.exe" -u "%~dp0run_evaluation_zone.py" --zone "%~1" --height "%~2"
)
if errorlevel 1 pause
