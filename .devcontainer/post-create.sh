#!/usr/bin/env bash
set -euo pipefail

# Automatically accept GitHub's host key to prevent interactive prompts
mkdir -p -m 0700 ~/.ssh
ssh-keyscan github.com >> ~/.ssh/known_hosts 2>/dev/null
chmod 600 ~/.ssh/known_hosts
# Force SSH to run non-interactively if needed
export GIT_SSH_COMMAND="ssh -o BatchMode=yes"

SUPERBUILD_DIR="${HOME}/superbuild"
WORKSPACE_DIR="${HOME}/workspace"

PROJECT_DIR="${HOME}/mc_svlr"
EXTRA_DEPS_PREFIX="${HOME}/.local/mc_svlr-deps"

SVLR_DIR="${HOME}/svlr_tools"

BUILD_JOBS="${BUILD_JOBS:-$(nproc)}"
export CMAKE_BUILD_PARALLEL_LEVEL="${BUILD_JOBS}"

# Fresh named volumes mount root-owned; VSCode's Dev Containers extension
# normally fixes this itself, but don't depend on that lifecycle step running
# (e.g. DevPod's docker provider, or a plain `docker run`, may not do it).
mkdir -p "${SUPERBUILD_DIR}" "${WORKSPACE_DIR}"
sudo chown -R "$(id -u):$(id -g)" "${SUPERBUILD_DIR}" "${WORKSPACE_DIR}"

# mc-rtc-superbuild creates a meta-repository with submodules, which needs a
# git identity. Fall back to a placeholder if none was forwarded from the host
# (see the .gitconfig mount in devcontainer.json).
if [ -z "$(git config --global user.email || true)" ]; then
  git config --global user.name "mc_svlr devcontainer"
  git config --global user.email "devcontainer@mc_svlr.local"
fi

if [ ! -d "${SUPERBUILD_DIR}/.git" ]; then
  echo "==> Cloning mc-rtc-superbuild"
  git clone https://github.com/mc-rtc/mc-rtc-superbuild "${SUPERBUILD_DIR}"
fi

echo "==> Importing SVLR repositories with vcstool"
if [ ! command -v vcs >/dev/null 2>&1 ]; then
  echo "ERROR: vcstool is not installed" >&2
  exit 1
fi
mkdir -p "${SVLR_DIR}"
vcs import "${SVLR_DIR}" < "${PROJECT_DIR}/svlr.repos"

echo "==> Updating SVLR repositories"
vcs pull "${SVLR_DIR}"

# Custom preset: same as relwithdebinfo-noble but with ROS support disabled,
# per this project's choice (its own robot_manager/robot_interface code does
# not use ROS; only some of mc_rtc's own bundled plugins/controllers do).
cat > "${SUPERBUILD_DIR}/CMakeUserPresets.json" <<'EOF'
{
  "version": 10,
  "configurePresets": [
    {
      "name": "mc_svlr",
      "displayName": "RelWithDebInfo",
      "inherits": ["relwithdebinfo-noble"],
      "cacheVariables": {
        "WITH_ROS_SUPPORT": "ON",
        "WITH_UR5e": "ON",
        "WITH_MC_RTDE": "ON",
        "BUILD_TESTING": "OFF"
      }
    }
  ],
  "buildPresets": [
    {
      "name": "mc_svlr",
      "displayName": "RelWithDebInfo",
      "configurePreset": "mc_svlr",
      "configuration": "RelWithDebInfo",
      "targets": ["install"]
    }
  ]
}
EOF

echo "==> Building mc_rtc + dependencies via mc-rtc-superbuild with ${BUILD_JOBS} jobs (this can take a while on first run)"
cd "${SUPERBUILD_DIR}"
# mc-rtc-superbuild pip-installs pre-commit for its own git hooks; Ubuntu
# 24.04's system Python rejects system-wide pip installs (PEP 668) otherwise.
PIP_BREAK_SYSTEM_PACKAGES=1 cmake --preset mc_svlr
cmake --build --preset mc_svlr --parallel "${BUILD_JOBS}"

echo "==> Loading installed mc_rtc environment"
if [ ! -f "${WORKSPACE_DIR}/install/setup_mc_rtc.sh" ]; then
  echo "ERROR: Missing ${WORKSPACE_DIR}/install/setup_mc_rtc.sh" >&2
  exit 1
fi
set +u
source "${WORKSPACE_DIR}/install/setup_mc_rtc.sh"
set -u

echo "==> Registering mc_rtc shared libraries"
MC_RTC_LIB_DIR="${WORKSPACE_DIR}/install/lib"
if [ ! -d "${MC_RTC_LIB_DIR}" ]; then
  echo "ERROR: mc_rtc library directory does not exist:" >&2
  echo "       ${MC_RTC_LIB_DIR}" >&2
  exit 1
fi
printf '%s\n' "${MC_RTC_LIB_DIR}" |
  sudo tee /etc/ld.so.conf.d/mc_rtc-interface.conf > /dev/null
sudo ldconfig

echo "==> Setting up environment"
ENV_FILE="${HOME}/.mc_rtc_interface_env"
cat > "${ENV_FILE}" <<EOF
if [ -f "${WORKSPACE_DIR}/install/setup_mc_rtc.sh" ]; then
  source "${WORKSPACE_DIR}/install/setup_mc_rtc.sh"
fi
export PATH="${PROJECT_DIR}/build/bin:${WORKSPACE_DIR}/install/bin:\${PATH}"
export CMAKE_PREFIX_PATH="${WORKSPACE_DIR}/install:${EXTRA_DEPS_PREFIX}:\${CMAKE_PREFIX_PATH:-}"
export LD_LIBRARY_PATH="${WORKSPACE_DIR}/install/lib:${EXTRA_DEPS_PREFIX}/lib:\${LD_LIBRARY_PATH:-}"
EOF

echo "==> Building mc_hand_eye_calib_controller with ${BUILD_JOBS} jobs"
rm -rf "${SVLR_DIR}/mc_hand_eye_calib_controller/build"
cmake -S "${SVLR_DIR}/mc_hand_eye_calib_controller" -B "${SVLR_DIR}/mc_hand_eye_calib_controller/build" \
  -DCMAKE_BUILD_TYPE=RelWithDebInfo \
  -DCMAKE_INSTALL_PREFIX="${HOME}/workspace/install"
cmake --build "${SVLR_DIR}/mc_hand_eye_calib_controller/build" --parallel "${BUILD_JOBS}"
cmake --install "${SVLR_DIR}/mc_hand_eye_calib_controller/build"

echo "==> Building svlr_msgs with ${BUILD_JOBS} jobs"
rm -rf "${SVLR_DIR}/svlr_msgs/build"
cmake -S "${SVLR_DIR}/svlr_msgs" -B "${SVLR_DIR}/svlr_msgs/build" \
  -DCMAKE_BUILD_TYPE=RelWithDebInfo \
  -DCMAKE_INSTALL_PREFIX="${HOME}/workspace/install"
cmake --build "${SVLR_DIR}/svlr_msgs/build" --parallel "${BUILD_JOBS}"
cmake --install "${SVLR_DIR}/svlr_msgs/build"

# echo "==> Building mc_svlr with ${BUILD_JOBS} jobs"
# rm -rf "${PROJECT_DIR}/build"
# cmake -S "${PROJECT_DIR}" -B "${PROJECT_DIR}/build" \
#   -DCMAKE_BUILD_TYPE=RelWithDebInfo \
#   -DCMAKE_PREFIX_PATH="${WORKSPACE_DIR}/install;${EXTRA_DEPS_PREFIX}"
# cmake --build "${PROJECT_DIR}/build" --parallel "${BUILD_JOBS}"
# cmake --install "${PROJECT_DIR}/build"

ENV_SOURCE_LINE='source "$HOME/.mc_svlr_env"'
for STARTUP_FILE in "${HOME}/.bashrc" "${HOME}/.profile"; do
  if ! grep -qxF "${ENV_SOURCE_LINE}" "${STARTUP_FILE}" 2>/dev/null; then
    printf '\n%s\n' "${ENV_SOURCE_LINE}" >> "${STARTUP_FILE}"
  fi
done

if [ -x "$(command -v zsh)" ]; then
  echo "==> Setting zsh as the default shell"
  sudo chsh -s "$(which zsh)" "$(whoami)"
fi

echo "==> Done."
