# Extends the official mc-rtc-superbuild devcontainer image (Ubuntu 24.04 / noble)
# with URI's own extra dependencies that are outside the superbuild's
# scope: zenoh-c / zenoh-cpp (zenohcxx), FlatBuffers, Protobuf, and GTest.
#
# The base image already provides: build tooling, ccache pre-populated for
# mc-rtc-superbuild, boost/eigen/etc. needed by mc_rtc itself.
FROM ghcr.io/mc-rtc/mc-rtc-superbuild:noble-devcontainer-latest

USER root

# ── Extra system dependencies specific to SVLR ───────────────────────────────
#
# FlatBuffers is NOT installed via apt here - Ubuntu 24.04 ships an older
# version which lacks the flatbuffers_generate_headers() CMake helper this
# project's build relies on. It is built from source below instead.
RUN --mount=type=cache,target=/var/cache/apt \
    apt-get update && apt-get install -y --no-install-recommends \
      protobuf-compiler \
      libprotobuf-dev \
      libgtest-dev \
      libnanomsg-dev \
      libltdl-dev \
      libboost-program-options-dev \
      libboost-thread-dev \
      pkg-config \
      curl \
      python3-vcstool \
      # Ceres dependencies
      libgoogle-glog-dev libgflags-dev \
      libatlas-base-dev \
      libeigen3-dev \
      libsuitesparse-dev \
      libceres-dev \
      # mc_hand_eye_calib_controller
      libopencv-dev \
      ros-jazzy-cv-bridge \
      ros-jazzy-realsense2-camera \
    && rm -rf /var/lib/apt/lists/*

USER vscode

# ── Shared install prefix for source-built dependencies ─────────────────────
ARG EXTRA_DEPS_PREFIX=/home/vscode/.local/mc_svlr-deps

ENV CMAKE_PREFIX_PATH="${EXTRA_DEPS_PREFIX}:${CMAKE_PREFIX_PATH}"
ENV LD_LIBRARY_PATH="${EXTRA_DEPS_PREFIX}/lib:${LD_LIBRARY_PATH}"

# # ── Rust toolchain (needed to build zenoh-c) ──────────────────────────────────
# RUN curl --proto '=https' --tlsv1.2 -sSf https://sh.rustup.rs | \
#     sh -s -- -y --profile minimal
#
# ENV PATH="/home/vscode/.cargo/bin:${PATH}"
#
# ARG ZENOH_C_VERSION=1.9.0
# ARG ZENOH_CPP_VERSION=1.9.0
# ARG FLATBUFFERS_VERSION=25.12.19
#
# ARG ZENOH_INSTALL_PREFIX=${EXTRA_DEPS_PREFIX}
#
# # ── FlatBuffers ───────────────────────────────────────────────────────────────
# RUN git clone --branch v${FLATBUFFERS_VERSION} --depth 1 \
#         https://github.com/google/flatbuffers.git /tmp/flatbuffers \
#     && cmake -S /tmp/flatbuffers -B /tmp/flatbuffers/build \
#         -DCMAKE_BUILD_TYPE=RelWithDebInfo \
#         -DCMAKE_INSTALL_PREFIX=${EXTRA_DEPS_PREFIX} \
#         -DFLATBUFFERS_BUILD_TESTS=OFF \
#         -DFLATBUFFERS_BUILD_GRPCTEST=OFF \
#         -DFLATBUFFERS_BUILD_CPP17=ON \
#     && cmake --build /tmp/flatbuffers/build --parallel $(nproc) \
#     && cmake --install /tmp/flatbuffers/build \
#     && rm -rf /tmp/flatbuffers
#
# # ── zenoh-c ───────────────────────────────────────────────────────────────────
# RUN git clone --branch ${ZENOH_C_VERSION} --depth 1 \
#         https://github.com/eclipse-zenoh/zenoh-c.git /tmp/zenoh-c \
#     && cmake -S /tmp/zenoh-c -B /tmp/zenoh-c/build \
#         -DCMAKE_BUILD_TYPE=RelWithDebInfo \
#         -DCMAKE_INSTALL_PREFIX=${ZENOH_INSTALL_PREFIX} \
#         -DZENOHC_BUILD_WITH_SHARED_MEMORY=ON \
#     && cmake --build /tmp/zenoh-c/build --parallel $(nproc) \
#     && cmake --install /tmp/zenoh-c/build \
#     && rm -rf /tmp/zenoh-c
#
# # ── zenoh-cpp ─────────────────────────────────────────────────────────────────
# RUN git clone --branch ${ZENOH_CPP_VERSION} --depth 1 \
#         https://github.com/eclipse-zenoh/zenoh-cpp.git /tmp/zenoh-cpp \
#     && cmake -S /tmp/zenoh-cpp -B /tmp/zenoh-cpp/build \
#         -DCMAKE_BUILD_TYPE=RelWithDebInfo \
#         -DCMAKE_INSTALL_PREFIX=${ZENOH_INSTALL_PREFIX} \
#         -DCMAKE_PREFIX_PATH=${ZENOH_INSTALL_PREFIX} \
#         -DZENOHCXX_ZENOHC=ON \
#         -DZENOHCXX_ZENOHPICO=OFF \
#         -DZENOHCXX_EXAMPLES=OFF \
#     && cmake --build /tmp/zenoh-cpp/build --parallel $(nproc) \
#     && cmake --install /tmp/zenoh-cpp/build \
#     && rm -rf /tmp/zenoh-cpp

# ── Ceres Solver ──────────────────────────────────────────────────────────────
#
# Build Ceres from source so the version/features are controlled by the
# container rather than Ubuntu's package version.

# RUN git clone --depth 1 --recursive https://github.com/ceres-solver/ceres-solver.git /tmp/ceres-solver \
#     && cmake -S /tmp/ceres-solver -B /tmp/ceres-solver/build \
#         -DCMAKE_BUILD_TYPE=RelWithDebInfo \
#         -DCMAKE_INSTALL_PREFIX=${EXTRA_DEPS_PREFIX} \
#         -DCMAKE_PREFIX_PATH=${EXTRA_DEPS_PREFIX} \
#         -DBUILD_TESTING=OFF \
#         -DBUILD_EXAMPLES=OFF \
#         -DBUILD_BENCHMARKS=OFF \
#     && cmake --build /tmp/ceres-solver/build --parallel $(nproc) \
#     && cmake --install /tmp/ceres-solver/build \
#     && rm -rf /tmp/ceres-solver

# Keep both the source-built dependencies and system libraries discoverable.
ENV CMAKE_PREFIX_PATH="${EXTRA_DEPS_PREFIX}:${CMAKE_PREFIX_PATH}"
ENV LD_LIBRARY_PATH="${EXTRA_DEPS_PREFIX}/lib:/usr/local/lib:${LD_LIBRARY_PATH}"

WORKDIR /home/vscode/mc_svlr
