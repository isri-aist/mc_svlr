#!/usr/bin/env bash
set -euo pipefail

unset COLCON_CURRENT_PREFIX
unset AMENT_CURRENT_PREFIX

set +u
source /opt/ros/jazzy/setup.bash
set -u

export PYTHONPATH="${HOME}/workspace/install/lib/python3.12/site-packages:${PYTHONPATH:-}"
export LD_LIBRARY_PATH="${HOME}/workspace/install/lib:${LD_LIBRARY_PATH:-}"

exec /usr/bin/python3 \
  "${HOME}/mc_svlr/scripts/svlr_bridge.py" \
  --host 127.0.0.1 \
  --port 8000 \
  --robot-ip 150.18.227.205 \
  --gripper-port 63352 \
  --gripper-speed 255 \
  --gripper-force 64
