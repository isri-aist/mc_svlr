#!/usr/bin/env bash
# Runs once after the devcontainer is created: imports the SVLR repository,
# writes the shell environment, builds the SVLR dependencies and creates the MCP
# server's virtual environment.
set -euo pipefail

export PATH="/opt/pixi/bin:${PATH}"

PROJECT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
SVLR_DIR="${PROJECT_DIR}/svlr_tools"
INSTALL_DIR="${HOME}/workspace/install"
EXTRA_DEPS_PREFIX="${HOME}/.local/mc_svlr-deps"
PIXI_ENVS_DIR="${HOME}/.pixi-envs"
ENV_FILE="${HOME}/.mc_svlr_env"
PIXI_BIN="/opt/pixi/bin/pixi"
MCP_VENV_DIR="${HOME}/.local/mc_svlr-mcp-venv"

BUILD_JOBS="${BUILD_JOBS:-$(nproc)}"
export CMAKE_BUILD_PARALLEL_LEVEL="${BUILD_JOBS}"

# ── Directories ──────────────────────────────────────────────────────────────
#
# Named volumes (and the mount points Docker creates for them) are root-owned
# when fresh; DevPod does not fix this, so take ownership here.
sudo mkdir -p "${INSTALL_DIR}" "${SVLR_DIR}" "${PIXI_ENVS_DIR}" \
  "${HOME}/.cache/rattler" \
  "${HOME}/.cache/huggingface" \
  "${HOME}/.ollama"
sudo chown -R "$(id -u):$(id -g)" \
  "${HOME}/workspace" "${PIXI_ENVS_DIR}" "${HOME}/.cache" "${HOME}/.ollama"

# ── SVLR ─────────────────────────────────────────────────────────────────────
echo "==> Configuring Pixi"

if [ ! -x "${PIXI_BIN}" ]; then
  echo "ERROR: Pixi executable does not exist at ${PIXI_BIN}" >&2
  echo "PATH=${PATH}" >&2
  exit 1
fi

echo "==> Using Pixi: ${PIXI_BIN}"
"${PIXI_BIN}" --version

PIXI_CONFIG_DIR="${HOME}/.config/pixi"
PIXI_CONFIG_FILE="${PIXI_CONFIG_DIR}/config.toml"

mkdir -p "${PIXI_CONFIG_DIR}"

cat > "${PIXI_CONFIG_FILE}" <<EOF
detached-environments = "${PIXI_ENVS_DIR}"
EOF

echo "==> Pixi configuration"
cat "${PIXI_CONFIG_FILE}"

"${PIXI_BIN}" config list | grep -F detached-environments

# ── Git ──────────────────────────────────────────────────────────────────────
#
# Some repositories need a git identity; fall back to a placeholder if none was
# forwarded from the host.
if [ -z "$(git config --global user.email || true)" ]; then
  git config --global user.name "mc_svlr devcontainer"
  git config --global user.email "devcontainer@mc_svlr.local"
fi

echo "==> Importing SVLR"
vcs import "${SVLR_DIR}" < "${PROJECT_DIR}/svlr.repos"

echo "==> Initializing repository submodules"

while IFS= read -r git_dir; do
  repo_dir="$(dirname "${git_dir}")"

  echo "==> Updating submodules in ${repo_dir}"

  git -C "${repo_dir}" submodule sync --recursive
  git -C "${repo_dir}" submodule update --init --recursive
done < <(find "${SVLR_DIR}" -mindepth 2 -maxdepth 2 -name .git -print)

# ── Shell environment ────────────────────────────────────────────────────────
echo "==> Writing ${ENV_FILE}"
cat > "${ENV_FILE}" <<EOF
if [ -n "\${ZSH_VERSION:-}" ]; then
  source "/opt/ros/${ROS_DISTRO}/setup.zsh"
else
  source "/opt/ros/${ROS_DISTRO}/setup.bash"
fi
export PATH="/opt/pixi/bin:${PROJECT_DIR}/build/bin:${INSTALL_DIR}/bin:\${PATH}"
export CMAKE_PREFIX_PATH="${INSTALL_DIR}:${EXTRA_DEPS_PREFIX}:\${CMAKE_PREFIX_PATH:-}"
export AMENT_PREFIX_PATH="${INSTALL_DIR}:\${AMENT_PREFIX_PATH:-}"
export LD_LIBRARY_PATH="${INSTALL_DIR}/lib:${EXTRA_DEPS_PREFIX}/lib:\${LD_LIBRARY_PATH:-}"
EOF

ENV_SOURCE_LINE='source "$HOME/.mc_svlr_env"'
for RC_FILE in "${HOME}/.zshrc" "${HOME}/.bashrc"; do
  if ! grep -qxF "${ENV_SOURCE_LINE}" "${RC_FILE}" 2>/dev/null; then
    printf '\n%s\n' "${ENV_SOURCE_LINE}" >> "${RC_FILE}"
  fi
done

set +u
source "${ENV_FILE}"
set -u

# ── Builds ───────────────────────────────────────────────────────────────────
#
# build <source dir> [install command prefix, e.g. sudo]
build() {
  local src="$1"
  shift
  echo "==> Building $(basename "${src}") with ${BUILD_JOBS} jobs"
  rm -rf "${src}/build"
  cmake -S "${src}" -B "${src}/build" \
    -DCMAKE_BUILD_TYPE=RelWithDebInfo \
    -DCMAKE_INSTALL_PREFIX="${INSTALL_DIR}"
  cmake --build "${src}/build"
  "$@" cmake --install "${src}/build"
}

build "${PROJECT_DIR}/svlr_msgs"

# MCControlRtde ignores LD_LIBRARY_PATH (it has file capabilities), so register
# the workspace libraries (svlr_msgs, needed by MCSVLRController) with ldconfig.
echo "${INSTALL_DIR}/lib" | sudo tee /etc/ld.so.conf.d/mc_svlr-workspace.conf > /dev/null
sudo ldconfig

# mc_rtc controllers install next to mc_rtc itself (MC_RTC_LIBDIR and
# MC_CONTROLLER_INSTALL_PREFIX, i.e. /usr/lib/... for the apt packages),
# ignoring CMAKE_INSTALL_PREFIX, so this install needs root.
build "${PROJECT_DIR}" sudo

# ── MCP server ───────────────────────────────────────────────────────────────
#
# The MCP SDK comes from PyPI; rclpy comes from ROS 2, hence the system packages.
# virtualenv, not "python3 -m venv": the image has no python3-venv (ensurepip).
echo "==> Creating the MCP server's virtual environment"
rm -rf "${MCP_VENV_DIR}"
virtualenv --system-site-packages "${MCP_VENV_DIR}"
"${MCP_VENV_DIR}/bin/pip" install mcp==2.3.0

echo "==> Done."
