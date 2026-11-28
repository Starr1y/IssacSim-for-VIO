#!/usr/bin/env bash
set -e
export ROS_DOMAIN_ID=37
source /opt/ros/humble/setup.bash
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
exec 9>/tmp/isaac_vio_replay.lock
flock -n 9 || { echo 'A VIO replay window is already running. Close it first.'; exit 1; }
META="$HERE/../live_vio/last_live_session.json"
if [ ! -f "$META" ]; then
  echo 'No saved online session in this checkout. Run and save mode 1 before replaying.' >&2
  exit 1
fi
SEQ_WIN=$(python3 -c 'import json,sys;print(json.load(open(sys.argv[1]))["capture"]["sequence"])' "$META")
RESULT_WIN=$(python3 -c 'import json,sys;print(json.load(open(sys.argv[1]))["run"])' "$META")
SEQ=$(wslpath -u "$SEQ_WIN")
RESULT=$(wslpath -u "$RESULT_WIN")
SCENE="$RESULT/scene.json"
if [ ! -f "$SCENE" ]; then SCENE="$HERE/../scene/rviz_scene.json"; fi
python3 "$HERE/replay.py" --sequence "$SEQ" --result "$RESULT" --scene "$SCENE" &
REPLAY_PID=$!
trap 'kill "$REPLAY_PID" 2>/dev/null || true' EXIT
rviz2 -d "$HERE/demo.rviz" --ros-args -p use_sim_time:=true
