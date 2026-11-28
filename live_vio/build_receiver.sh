#!/usr/bin/env bash
set -euo pipefail
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source /opt/ros/humble/setup.bash
SRC="$HOME/isaac_openvins/open_vins-master"
BUILD="$HOME/isaac_openvins/build"
if [ ! -f "$SRC/ov_msckf/CMakeLists.txt" ]; then
 mkdir -p "$SRC"
 git -C "$SRC" init
 git -C "$SRC" fetch --depth 1 https://github.com/rpng/open_vins.git 69488123ed9362dd44b6f28e7f4680abbff1442b
 git -C "$SRC" checkout --detach FETCH_HEAD
fi
/opt/isaac-vio-runtime/bin/python "$HERE/prepare_tracking_source.py"
SRC="$HOME/isaac_openvins/landmark_tracking_source"
BUILD="$HOME/isaac_openvins/landmark_tracking_build"
cmake -S "$SRC/ov_msckf" -B "$BUILD" -DENABLE_ROS=OFF -DENABLE_ARUCO_TAGS=OFF -DCMAKE_BUILD_TYPE=Release
cmake --build "$BUILD" --target ov_msckf_lib -j2
cmake -S "$HERE" -B "$HOME/isaac_openvins/live_features_build" -DOPENVINS_SOURCE="$SRC" -DOPENVINS_BUILD="$BUILD"
cmake --build "$HOME/isaac_openvins/live_features_build" -j2
