#!/usr/bin/env bash
# Day 1–3: only start the RealSense driver.
set -e
source /opt/ros/jazzy/setup.bash
base="$(cd "$(dirname "$0")/../.." && pwd)/install/rs-local"
rs="$base/opt/ros/jazzy"
if ! ros2 pkg prefix realsense2_camera >/dev/null 2>&1 && [[ -d "$rs" ]]; then
    export AMENT_PREFIX_PATH="$rs:$AMENT_PREFIX_PATH"
    export LD_LIBRARY_PATH="$rs/lib:$rs/lib/x86_64-linux-gnu:$base/usr/lib/x86_64-linux-gnu:${LD_LIBRARY_PATH:-}"
    export PYTHONPATH="$rs/lib/python3.12/site-packages:${PYTHONPATH:-}"
fi
exec ros2 launch realsense2_camera rs_launch.py enable_sync:=true align_depth.enable:=true \
    depth_module.depth_profile:=640x480x30 rgb_camera.color_profile:=640x480x30 "$@"
