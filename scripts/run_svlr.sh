#!/usr/bin/env bash
set -euo pipefail

export MPLCONFIGDIR="/tmp/matplotlib-${USER}"
mkdir -p "${MPLCONFIGDIR}"

PROJECT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
SVLR_DIR="${PROJECT_DIR}/svlr_tools/svlr_private"
cd "${SVLR_DIR}"

exec pixi run python main.py \
  --robot_name UR7e \
  --http_server 127.0.0.1 \
  --port 8000 \
  --use_camera_without_ros \
  --use_depth_camera \
  --disable-startup-init-pose \
  --gradio-server-name 0.0.0.0 \
  --gradio-port 7860 \
  \
  --segmentation-backend grounded_sam2 \
  --llm_name qwen3.5:27b \
  --vlm_name qwen3.5:27b \
  --vlm_object_preset none \
  --enable-candidate-vlm-refinement \
  --candidate-refinement-prompt-file "${SVLR_DIR}/config/ur7e_candidate_region_prompt.txt" \
  --enable-manual-control \
  \
  --enable-voice-command \
  --voice-mic-button \
  --voice-translate false \
  --voice-auto-run \
  --enable-llm-retry \
  "$@"
