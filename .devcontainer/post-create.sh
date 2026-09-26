#!/usr/bin/env bash
# Runs once after the devcontainer is created: imports the SVLR repositories,
# writes the shell environment and builds the SVLR dependencies.
set -euo pipefail

export PATH="/opt/pixi/bin:${PATH}"

PROJECT_DIR="${HOME}/mc_svlr"
SVLR_DIR="${PROJECT_DIR}/svlr_tools"
INSTALL_DIR="${HOME}/workspace/install"
EXTRA_DEPS_PREFIX="${HOME}/.local/mc_svlr-deps"
PIXI_ENVS_DIR="${HOME}/.pixi-envs"
ENV_FILE="${HOME}/.mc_svlr_env"
PIXI_BIN="/opt/pixi/bin/pixi"

BUILD_JOBS="${BUILD_JOBS:-$(nproc)}"
export CMAKE_BUILD_PARALLEL_LEVEL="${BUILD_JOBS}"

# ── Directories ──────────────────────────────────────────────────────────────
#
# Named volumes (and the mount points Docker creates for them) are root-owned
# when fresh; DevPod does not fix this, so take ownership here.
mkdir -p "${INSTALL_DIR}" "${SVLR_DIR}" "${PIXI_ENVS_DIR}" "${HOME}/.cache/rattler"
sudo chown -R "$(id -u):$(id -g)" \
  "${HOME}/workspace" "${PIXI_ENVS_DIR}" "${HOME}/.cache/rattler"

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

mkdir -p "${HOME}/.ollama"

sudo chown -R "$(id -u):$(id -g)" "${HOME}/.ollama"

mkdir -p \
  "${HOME}/.cache/rattler" \
  "${HOME}/.cache/huggingface"

sudo chown -R "$(id -u):$(id -g)" "${HOME}/.cache"

# ── Git ──────────────────────────────────────────────────────────────────────
#
# Accept GitHub's host key and never prompt, so cloning over SSH (with the
# forwarded agent) cannot hang.
mkdir -p -m 0700 "${HOME}/.ssh"
ssh-keyscan github.com >> "${HOME}/.ssh/known_hosts" 2>/dev/null
chmod 600 "${HOME}/.ssh/known_hosts"
export GIT_SSH_COMMAND="ssh -o BatchMode=yes"

# Some repositories need a git identity; fall back to a placeholder if none was
# forwarded from the host.
if [ -z "$(git config --global user.email || true)" ]; then
  git config --global user.name "mc_svlr devcontainer"
  git config --global user.email "devcontainer@mc_svlr.local"
fi

# One connection at a time: GitHub resets parallel SSH connections.
echo "==> Importing SVLR repositories"
vcs import --workers 1 "${SVLR_DIR}" < "${PROJECT_DIR}/svlr.repos"
vcs pull --workers 1 "${SVLR_DIR}"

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

# mc_rtc controllers install next to mc_rtc itself (MC_RTC_LIBDIR and
# MC_CONTROLLER_INSTALL_PREFIX, i.e. /usr/lib/... for the apt packages),
# ignoring CMAKE_INSTALL_PREFIX, so this install needs root.
build "${SVLR_DIR}/mc_hand_eye_calib_controller" sudo
build "${SVLR_DIR}/svlr_msgs"

# MCControlRtde ignores LD_LIBRARY_PATH (it has file capabilities), so register
# the workspace libraries (svlr_msgs, needed by MCSVLRController) with ldconfig.
echo "${INSTALL_DIR}/lib" | sudo tee /etc/ld.so.conf.d/mc_svlr-workspace.conf > /dev/null
sudo ldconfig

build "${PROJECT_DIR}" sudo

echo "==> Done."
