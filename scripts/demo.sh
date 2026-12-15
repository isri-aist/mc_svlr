#!/usr/bin/env bash
# Launch the complete mc_svlr demo stack.
# Motion remains blocked by the MCSVLRController WaitForStart GUI state.
set -euo pipefail

PROJECT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
SVLR_DIR="${PROJECT_DIR}/svlr_tools/svlr"
CONFIG="${MC_RTC_CONFIG:-${PROJECT_DIR}/etc/mc_rtc_svlr.yaml}"
LOG_DIR="${SVLR_DEMO_LOG_DIR:-/tmp/mc_svlr-demo}"

mkdir -p "${LOG_DIR}"

PIDS=()
NAMES=()

start_process() {
  local name="$1"
  shift

  echo "==> Starting ${name}"
  setsid "$@" >"${LOG_DIR}/${name}.log" 2>&1 &
  PIDS+=("$!")
  NAMES+=("${name}")
  echo "    PID $! | log: ${LOG_DIR}/${name}.log"
}

cleanup()
{
  local status=$?
  trap - EXIT INT TERM

  echo
  echo "==> Closing demo processes"

  for pid in "${PIDS[@]}"; do
    if kill -0 "${pid}" 2>/dev/null; then
      kill -INT -- "-${pid}" 2>/dev/null || true
    fi
  done

  # Allow up to five seconds for graceful shutdown.
  for _ in {1..25}; do
    local running=false

    for pid in "${PIDS[@]}"; do
      if kill -0 "${pid}" 2>/dev/null; then
        # A zombie has exited but still needs to be reaped.
        if [[ "$(ps -o stat= -p "${pid}" 2>/dev/null)" == Z* ]]; then
          wait "${pid}" 2>/dev/null || true
        else
          running=true
        fi
      fi
    done

    if [[ "${running}" == false ]]; then
      echo "==> Demo processes stopped"
      exit "${status}"
    fi

    sleep 0.2
  done

  echo "WARNING: Some processes did not stop after SIGINT:" >&2

  for i in "${!PIDS[@]}"; do
    if kill -0 "${PIDS[$i]}" 2>/dev/null; then
      echo "  ${NAMES[$i]}: PID ${PIDS[$i]}" >&2
    fi
  done

  # Reap every child that has exited.
  for pid in "${PIDS[@]}"; do
    if ! kill -0 "${pid}" 2>/dev/null; then
      wait "${pid}" 2>/dev/null || true
    fi
  done

  exit "${status}"
}

trap cleanup EXIT INT TERM

for file in \
  "${PROJECT_DIR}/scripts/controller.sh" \
  "${PROJECT_DIR}/scripts/bridge.sh" \
  "${PROJECT_DIR}/scripts/run_svlr.sh"
do
  if [[ ! -x "${file}" ]]; then
    echo "ERROR: required executable is missing: ${file}" >&2
    exit 1
  fi
done

if [[ ! -f "${CONFIG}" ]]; then
  echo "ERROR: mc_rtc configuration is missing: ${CONFIG}" >&2
  exit 1
fi

# The robot IP is not committed: the controller and the bridge read ROBOT_IP.
if [[ -z "${ROBOT_IP:-}" ]]; then
  echo "ERROR: set ROBOT_IP to the robot IP address." >&2
  exit 1
fi

# Refuse to launch the real controller unless the GUI motion gate is configured.
FSM_CONFIG="${PROJECT_DIR}/etc/MCSVLRController.in.yaml"
if [[ ! -f "${FSM_CONFIG}" ]] \
   || ! grep -Eq '^[[:space:]]*init:[[:space:]]*SVLR::WaitForStart[[:space:]]*$' "${FSM_CONFIG}"; then
  echo "ERROR: the FSM initial state is not SVLR::WaitForStart." >&2
  echo "Refusing to launch the real robot without the GUI motion gate." >&2
  exit 1
fi

command -v ros2 >/dev/null 2>&1 || {
  echo "ERROR: ros2 is not available in PATH" >&2
  exit 1
}

if [[ -z "${DISPLAY:-}" ]]; then
  echo "ERROR: DISPLAY is unset; RViz cannot start" >&2
  exit 1
fi

# Ollama comes from SVLR's one-time setup (vendor/bin), unless a server is
# already running or it is installed system-wide.
if ! curl -fsS http://127.0.0.1:11434/api/tags >/dev/null 2>&1 \
   && [[ ! -x "${SVLR_DIR}/vendor/bin/ollama" ]] \
   && ! command -v ollama >/dev/null 2>&1; then
  echo "ERROR: Ollama is not installed. Run SVLR's one-time setup first:" >&2
  echo "  cd '${SVLR_DIR}' && pixi run setup-svlr" >&2
  exit 1
fi

start_process controller \
  "${PROJECT_DIR}/scripts/controller.sh" real "${CONFIG}"

sleep 2
if ! kill -0 "${PIDS[0]}" 2>/dev/null; then
  echo "ERROR: controller exited during startup" >&2
  tail -n 50 "${LOG_DIR}/controller.log" >&2 || true
  exit 1
fi

start_process rviz \
  ros2 launch mc_rtc_ticker display.launch

start_process bridge \
  "${PROJECT_DIR}/scripts/bridge.sh"

# Reuse an existing Ollama server when available; otherwise launch the
# project-provided Ollama executable through Pixi.
if curl -fsS http://127.0.0.1:11434/api/tags >/dev/null 2>&1; then
  echo "==> Reusing existing Ollama server on 127.0.0.1:11434"
else
  start_process ollama \
    bash -lc "cd '${SVLR_DIR}' && exec pixi run ollama serve"
fi

# Wait briefly for the bridge and Ollama APIs before starting SVLR.
for _ in $(seq 1 50); do
  if curl -fsS http://127.0.0.1:8000/status >/dev/null 2>&1; then
    break
  fi
  sleep 0.2
done
curl -fsS http://127.0.0.1:8000/status >/dev/null || {
  echo "ERROR: SVLR bridge did not become ready" >&2
  tail -n 50 "${LOG_DIR}/bridge.log" >&2 || true
  exit 1
}

for _ in $(seq 1 100); do
  if curl -fsS http://127.0.0.1:11434/api/tags >/dev/null 2>&1; then
    break
  fi
  sleep 0.2
done
curl -fsS http://127.0.0.1:11434/api/tags >/dev/null || {
  echo "ERROR: Ollama did not become ready" >&2
  [[ -f "${LOG_DIR}/ollama.log" ]] && tail -n 50 "${LOG_DIR}/ollama.log" >&2
  exit 1
}

start_process svlr \
  "${PROJECT_DIR}/scripts/run_svlr.sh"

echo
echo "Demo stack is running."
echo "  SVLR UI: http://0.0.0.0:7860"
echo "  Logs:    ${LOG_DIR}"
echo "  Safety:  robot motion is blocked until 'Enable initial motion' (SVLR > Safety) is pressed in RViz."
echo "Press Ctrl+C to stop all processes started by this script."

# Stop the whole stack if any managed process exits.
set +e
wait -n "${PIDS[@]}"
status=$?
set -e

echo "ERROR: a demo process exited (status ${status}). Check ${LOG_DIR}." >&2
exit "${status}"
