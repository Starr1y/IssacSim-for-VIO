@echo off
chcp 65001 >nul
if "%~1"=="" (
  echo Drag a completed mono or stereo sequence folder onto this BAT.
  pause
  exit /b 2
)
call "%~dp0evaluate_sequence.bat" "%~1"
