@echo off
chcp 65001 >nul
if not "%~1"=="" (
  call "%~dp0manual_control\manual_flight.bat" %*
  exit /b
)
echo Stereo cameras: 752x480 each, 20 Hz; IMU: 200 Hz; baseline: 0.20 m
echo 1. Ground station + autonomous PID flight + OpenVINS + RViz
echo 2. Manual recording, export after Stop
echo 3. Fixed trajectory capture
echo 4. Offline scene and trajectory replay
choice /c 1234 /n /m "Select mode [1-4]: "
if errorlevel 4 goto replay
if errorlevel 3 goto fixed
if errorlevel 2 goto manual
call "%~dp0live_vio\run_live.bat"
exit /b
:manual
call "%~dp0manual_control\manual_flight.bat"
exit /b
:fixed
call "%~dp0capture_play.bat"
exit /b
:replay
call "%~dp0vio_replay\show_demo.bat"
