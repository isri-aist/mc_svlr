#!/usr/bin/env bash
set -euo pipefail

export MPLCONFIGDIR="/tmp/matplotlib-${USER}"
mkdir -p "${MPLCONFIGDIR}"

unset COLCON_CURRENT_PREFIX
unset AMENT_CURRENT_PREFIX

set +u
source /opt/ros/jazzy/setup.bash
set -u

SVLR_DIR="${HOME}/mc_svlr/svlr_tools/svlr_private"

ROS_PYTHONPATH="/opt/ros/jazzy/lib/python3.12/site-packages"
SVLR_MSGS_PYTHONPATH="${HOME}/workspace/install/lib/python3.12/site-packages"

cd "${SVLR_DIR}"

exec pixi run env \
  PYTHONPATH="${SVLR_DIR}/third_party/Grounded-SAM-2:${ROS_PYTHONPATH}:${SVLR_MSGS_PYTHONPATH}" \
  LD_LIBRARY_PATH="/opt/ros/jazzy/lib:${HOME}/workspace/install/lib:${LD_LIBRARY_PATH:-}" \
  python main.py \
    --robot_name UR7e \
    --ros_publisher /actions_topic \
    --ros_subscriber /end_of_actions \
    --camera_topic /camera/camera/color/image_raw \
    --disable-startup-init-pose \
    --segmentation-use-vlm-image \
    --gradio-server-name 0.0.0.0 \
    --gradio-port 7860 \
    "$@"
