#!/usr/bin/env bash
# Start the MCP server on 127.0.0.1:8001 inside the devcontainer.
# Needs the controller (scripts/controller.sh) to run commands.
set -eo pipefail

PROJECT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
# Created by .devcontainer/post-create.sh
VENV_DIR="${HOME}/.local/mc_svlr-mcp-venv"

source "${HOME}/.mc_svlr_env"
# svlr_msgs
export PYTHONPATH="${HOME}/workspace/install/lib/python3.12/site-packages:${PYTHONPATH:-}"

exec "${VENV_DIR}/bin/python" "${PROJECT_DIR}/scripts/svlr_mcp_server.py"
