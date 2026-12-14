#!/usr/bin/env bash
# Launch the mc_rtc controller inside the devcontainer.
#
# Usage: scripts/controller.sh [sim|real] [mc_rtc config]
#   sim   run with mc_rtc_ticker (no robot, default)
#   real  run on the UR robot through MCControlRtde. Needs ROBOT_IP: every
#         <ROBOT_IP> in the config is replaced with it, in a generated copy
#         (see docs/adding-a-robot.md)
# The config defaults to etc/mc_rtc_svlr.yaml.
set -eo pipefail

PROJECT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
MODE="${1:-sim}"
CONFIG="${2:-${PROJECT_DIR}/etc/mc_rtc_svlr.yaml}"

source "${HOME}/.mc_svlr_env"

# Print the path of a copy of CONFIG with <ROBOT_IP> replaced by ROBOT_IP.
render_config() {
  if [[ -z "${ROBOT_IP:-}" ]]; then
    echo "ERROR: set ROBOT_IP to the robot IP address." >&2
    return 1
  fi
  local content rendered
  content="$(< "${CONFIG}")"
  rendered="$(mktemp --tmpdir mc_svlr-XXXXXX.yaml)"
  # Quoted replacement: taken literally, even with bash 5.2 patsub_replacement.
  printf '%s\n' "${content//"<ROBOT_IP>"/"${ROBOT_IP}"}" > "${rendered}"
  echo "${rendered}"
}

case "${MODE}" in
  sim) exec mc_rtc_ticker -f "${CONFIG}" ;;
  real)
    RENDERED="$(render_config)"
    echo "Running MCControlRtde with ${RENDERED} (${CONFIG}, ROBOT_IP=${ROBOT_IP})"
    exec MCControlRtde -f "${RENDERED}"
    ;;
  *)
    echo "Usage: $0 [sim|real] [mc_rtc config]" >&2
    exit 1
    ;;
esac
