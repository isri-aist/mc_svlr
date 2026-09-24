#!/usr/bin/env bash
# Launch the RealSense camera ROS 2 node inside the devcontainer.
#
# Extra arguments are forwarded to rs_launch.py, e.g.:
#   scripts/camera.sh align_depth.enable:=true pointcloud.enable:=true
set -eo pipefail

source "${HOME}/.mc_svlr_env"

exec ros2 launch realsense2_camera rs_launch.py "$@"
