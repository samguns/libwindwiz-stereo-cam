# SPDX-License-Identifier: Apache-2.0

# syntax=docker/dockerfile:1

ARG BASE_IMAGE=ubuntu:24.04

# -----------------------------------------------------------------------------
# dev: full C++17 + CMake + OpenCV 4 (with contrib/ximgproc) dev environment
# -----------------------------------------------------------------------------
FROM ${BASE_IMAGE} AS dev

ARG APT_MIRROR=""
ENV DEBIAN_FRONTEND=noninteractive

RUN if [ -n "${APT_MIRROR}" ] && [ -f /etc/apt/sources.list.d/ubuntu.sources ]; then \
      sed -i "s|http://ports.ubuntu.com/ubuntu-ports|${APT_MIRROR}|g; s|http://archive.ubuntu.com/ubuntu|${APT_MIRROR}|g" /etc/apt/sources.list.d/ubuntu.sources; \
    fi \
    && apt-get update && apt-get install -y --no-install-recommends \
    build-essential \
    ca-certificates \
    cmake \
    gdb \
    git \
    libgl-dev \
    libglfw3-dev \
    libopencv-contrib-dev \
    libopencv-dev \
    ninja-build \
    pkg-config \
    v4l-utils \
    && rm -rf /var/lib/apt/lists/*

WORKDIR /workspace
CMD ["/bin/bash"]

# -----------------------------------------------------------------------------
# builder: compiles, tests, and stages install prefix for prod
# -----------------------------------------------------------------------------
FROM dev AS builder

ARG BUILD_DEPTH=ON

COPY . /workspace

RUN cmake -S /workspace -B /tmp/build -G Ninja \
      -DCMAKE_BUILD_TYPE=Release \
      -DCMAKE_INSTALL_PREFIX=/opt/windwiz-cam \
      -DWINDWIZ_CAM_BUILD_DEPTH=${BUILD_DEPTH} \
    && cmake --build /tmp/build \
    && ctest --test-dir /tmp/build --output-on-failure \
    && cmake --install /tmp/build

# -----------------------------------------------------------------------------
# prod: minimal runtime image with installed libraries and CLI examples
# -----------------------------------------------------------------------------
FROM ${BASE_IMAGE} AS prod

ARG APT_MIRROR=""
ENV DEBIAN_FRONTEND=noninteractive

RUN if [ -n "${APT_MIRROR}" ] && [ -f /etc/apt/sources.list.d/ubuntu.sources ]; then \
      sed -i "s|http://ports.ubuntu.com/ubuntu-ports|${APT_MIRROR}|g; s|http://archive.ubuntu.com/ubuntu|${APT_MIRROR}|g" /etc/apt/sources.list.d/ubuntu.sources; \
    fi \
    && apt-get update && apt-get install -y --no-install-recommends \
    libopencv-calib3d406t64 \
    libopencv-contrib406t64 \
    && rm -rf /var/lib/apt/lists/*

COPY --from=builder /opt/windwiz-cam/ /usr/local/
RUN ldconfig

WORKDIR /app
CMD ["capture_stereo", "--help"]
