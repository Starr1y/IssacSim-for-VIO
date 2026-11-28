#!/usr/bin/env bash
set -e
source /opt/ros/humble/setup.bash
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
exec 9>/tmp/isaac_live_vio.lock
flock -n 9 || { echo 'Live VIO already running. Close the current session first.'; exit 1; }
exec /opt/isaac-vio-runtime/bin/python "$HERE/receiver_stack.py" "$@"
