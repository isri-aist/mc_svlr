#!/usr/bin/env bash
# Launch the mc_rtc controller inside the devcontainer.
#
# Usage: scripts/controller.sh [sim|real] [mc_rtc config]
#   sim   run with mc_rtc_ticker (no robot, default)
#   real  run on the UR robot through MCControlRtde; the config needs an
#         RTDE section with the robot IP (see readme.md)
# The config defaults to etc/mc_rtc_calib.yaml (HandEye calibration).
set -eo pipefail

PROJECT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
MODE="${1:-sim}"
CONFIG="${2:-${PROJECT_DIR}/etc/mc_rtc_calib.yaml}"

source "${HOME}/.mc_svlr_env"

case "${MODE}" in
  sim) exec mc_rtc_ticker -f "${CONFIG}" ;;
  real) exec MCControlRtde -f "${CONFIG}" ;;
  *)
    echo "Usage: $0 [sim|real] [mc_rtc config]" >&2
    exit 1
    ;;
esac
