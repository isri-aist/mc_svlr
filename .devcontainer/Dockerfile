FROM ros:jazzy-ros-base

ARG VERSION=latest
ARG REVISION=unknown
LABEL org.opencontainers.image.source="https://github.com/isri-aist/mc_svlr" \
      org.opencontainers.image.url="https://github.com/isri-aist/mc_svlr" \
      org.opencontainers.image.title="mc_svlr devcontainer" \
      org.opencontainers.image.description="ROS 2 Jazzy devcontainer with mc_rtc (apt), UR5e robot module and mc_rtde for mc_svlr" \
      org.opencontainers.image.vendor="Intelligent Systems Research Institute, AIST" \
      org.opencontainers.image.licenses="BSD-2-Clause" \
      org.opencontainers.image.base.name="docker.io/library/ros:jazzy-ros-base" \
      org.opencontainers.image.version="${VERSION}" \
      org.opencontainers.image.revision="${REVISION}"

ARG USERNAME=vscode
ARG ROS_DISTRO=jazzy

ENV DEBIAN_FRONTEND=noninteractive
SHELL ["/bin/bash", "-o", "pipefail", "-c"]

# ── Development user ─────────────────────────────────────────────────────────
RUN apt-get update && apt-get install -y --no-install-recommends sudo zsh \
    && if id ubuntu >/dev/null 2>&1; then \
         usermod -l ${USERNAME} -d /home/${USERNAME} -m ubuntu \
         && groupmod -n ${USERNAME} ubuntu; \
       else \
         useradd -m ${USERNAME}; \
       fi \
    && usermod -s /usr/bin/zsh ${USERNAME} \
    && install -o ${USERNAME} -g ${USERNAME} -m 644 /dev/null /home/${USERNAME}/.zshrc \
    && echo "${USERNAME} ALL=(root) NOPASSWD:ALL" > /etc/sudoers.d/${USERNAME} \
    && chmod 0440 /etc/sudoers.d/${USERNAME} \
    && rm -rf /var/lib/apt/lists/*

ENV SHELL=/usr/bin/zsh

# ── mc_rtc (apt) ─────────────────────────────────────────────────────────────
RUN apt-get update && apt-get install -y --no-install-recommends \
      curl ca-certificates gnupg software-properties-common \
    && curl -1sLf 'https://dl.cloudsmith.io/public/mc-rtc/head/setup.deb.sh' | bash \
    && add-apt-repository -y ppa:sdurobotics/ur-rtde \
    && apt-get update && apt-get install -y --no-install-recommends \
      libmc-rtc-dev \
      mc-rtc-utils \
      ros-${ROS_DISTRO}-mc-rtc-plugin \
      ros-${ROS_DISTRO}-mc-rtc-tools \
      ros-${ROS_DISTRO}-mc-rtc-rviz-panel \
      ros-${ROS_DISTRO}-mc-rtc-ticker \
    && rm -rf /var/lib/apt/lists/*

# ── Build tooling and SVLR system dependencies ───────────────────────────────
RUN apt-get update && apt-get install -y --no-install-recommends \
      build-essential \
      ccache \
      clang-format \
      cmake \
      gdb \
      git \
      libboost-program-options-dev \
      libboost-thread-dev \
      libgtest-dev \
      libltdl-dev \
      libnanomsg-dev \
      libprotobuf-dev \
      openssh-client \
      pkg-config \
      pre-commit \
      protobuf-compiler \
      python3-vcstool \
      wget \
      # Ceres
      libatlas-base-dev \
      libceres-dev \
      libeigen3-dev \
      libgflags-dev \
      libgoogle-glog-dev \
      libsuitesparse-dev \
      # mc_hand_eye_calib_controller
      libopencv-dev \
      ros-${ROS_DISTRO}-cv-bridge \
      ros-${ROS_DISTRO}-realsense2-camera \
      # UR robot module / RTDE interface
      librtde-dev \
      ros-${ROS_DISTRO}-ur-description \
    && rm -rf /var/lib/apt/lists/*

# ── UR5e robot module and mc_rtde interface ───────────
RUN source /opt/ros/${ROS_DISTRO}/setup.bash \
    && build() { \
         git clone --depth 1 --recursive "$1" "/tmp/$2" \
         && cmake -S "/tmp/$2" -B "/tmp/$2/build" \
              -DCMAKE_BUILD_TYPE=RelWithDebInfo \
              -DBUILD_TESTING=OFF \
         && cmake --build "/tmp/$2/build" --parallel "$(nproc)" \
         && cmake --install "/tmp/$2/build" \
         && rm -rf "/tmp/$2"; \
       } \
    && build https://github.com/isri-aist/mc_ur5e_description.git mc_ur5e_description \
    && build https://github.com/isri-aist/mc_ur5e.git mc_ur5e \
    && build https://github.com/jrl-umi3218/ur_modern_driver.git ur_modern_driver \
    && build https://github.com/khangtpham25/mc_rtde.git mc_rtde \
    && printf '%s\n' \
         /opt/ros/${ROS_DISTRO}/lib \
         /opt/ros/${ROS_DISTRO}/lib/x86_64-linux-gnu \
         /usr/local/lib \
         > /etc/ld.so.conf.d/ros-${ROS_DISTRO}.conf \
    && ldconfig

# ── Pixi ──────────────────────────────────────────────
ARG PIXI_VERSION=latest

# ENV PIXI_HOME=/opt/pixi
# ENV PIXI_NO_PATH_UPDATE=1
ENV PATH="${PIXI_HOME}/bin:${PATH}"

RUN export PIXI_VERSION="${PIXI_VERSION}" \
    PIXI_HOME="/opt/pixi" \
    PIXI_NO_PATH_UPDATE=1 \
    && curl -fsSL https://pixi.sh/install.sh | bash \
    && /opt/pixi/bin/pixi --version

USER ${USERNAME}

# Shared install prefix for source-built dependencies (see post-create.sh).
ARG EXTRA_DEPS_PREFIX=/home/${USERNAME}/.local/mc_svlr-deps
ENV CMAKE_PREFIX_PATH="${EXTRA_DEPS_PREFIX}:/usr/local"
ENV LD_LIBRARY_PATH="${EXTRA_DEPS_PREFIX}/lib:/usr/local/lib"
ENV AMENT_PREFIX_PATH="/usr/local"

WORKDIR /home/${USERNAME}/mc_svlr
