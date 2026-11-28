@echo off
setlocal
if not defined ISAAC_WSL_DISTRO set "ISAAC_WSL_DISTRO=Ubuntu-22.04"
wsl.exe -d "%ISAAC_WSL_DISTRO%" -- bash -lc "export ROS_DOMAIN_ID=37; source /opt/ros/humble/setup.bash; ros2 service call /vio_replay/toggle_pause std_srvs/srv/Trigger {}"
pause
