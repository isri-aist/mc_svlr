#!/usr/bin/env bash
set -euo pipefail

PROJECT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"

unset COLCON_CURRENT_PREFIX
unset AMENT_CURRENT_PREFIX

set +u
source /opt/ros/jazzy/setup.bash
set -u

export PYTHONPATH="${HOME}/workspace/install/lib/python3.12/site-packages:${PYTHONPATH:-}"
export LD_LIBRARY_PATH="${HOME}/workspace/install/lib:${LD_LIBRARY_PATH:-}"

exec /usr/bin/python3 \
  "${PROJECT_DIR}/scripts/svlr_bridge.py" \
  --host 127.0.0.1 \
  --port 8000 \
  --robot-ip "${ROBOT_IP:?set ROBOT_IP to the robot IP address}" \
  --gripper-port 63352 \
  --gripper-speed 255 \
  --gripper-force 64
