@echo off
chcp 65001 >nul
if "%~1"=="" (
  echo Drag a completed sequence folder onto this BAT to run OpenVINS.
  pause
  exit /b 2
)
call "%~dp0scripts\isaac_python.bat" "%~dp0run_and_evaluate.py" "%~1" --result "%~1\openvins_evaluation"
pause
