@echo off
wsl.exe -d Ubuntu-22.04 -- bash -lc "export ROS_DOMAIN_ID=37; source /opt/ros/humble/setup.bash; ros2 service call /vio_replay/toggle_pause std_srvs/srv/Trigger {}"
pause
