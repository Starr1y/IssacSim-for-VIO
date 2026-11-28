@echo off
setlocal
if not defined ISAAC_SIM_ROOT set "ISAAC_SIM_ROOT=%ISAAC_PATH%"
if not defined ISAAC_SIM_ROOT set "ISAAC_SIM_ROOT=D:\isaac-sim-standalone-6.2.0"
set "ISAAC_PYTHON=%ISAAC_SIM_ROOT%\kit\python\python.exe"
if not exist "%ISAAC_PYTHON%" (
  echo Isaac Sim Python not found: "%ISAAC_PYTHON%" 1>&2
  echo Set ISAAC_SIM_ROOT to your Isaac Sim installation folder. 1>&2
  exit /b 2
)
set "PYTHONPATH=%ISAAC_SIM_ROOT%\site"
set "CARB_APP_PATH=%ISAAC_SIM_ROOT%\kit"
set "ISAAC_PATH=%ISAAC_SIM_ROOT%"
set "EXP_PATH=%ISAAC_SIM_ROOT%\apps"
"%ISAAC_PYTHON%" -u %*
exit /b %ERRORLEVEL%
