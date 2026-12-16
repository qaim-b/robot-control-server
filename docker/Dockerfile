# Dev and CI image shared by arm-motion-control and robot-control-server.
# Build: docker build -t robotics-dev:mujoco-4.1.0 docker/
FROM ubuntu:24.04

ARG DEBIAN_FRONTEND=noninteractive
# Check-Date is off because the host clock can be wrong (seen 9 h behind); signatures are still verified.
RUN apt-get -o Acquire::Check-Date=false update && apt-get install -y --no-install-recommends \
        build-essential g++-13 clang-18 clang-tidy-18 clang-format-18 lld-18 libclang-rt-18-dev \
        cmake ninja-build git ca-certificates curl pkg-config \
        libeigen3-dev libgtest-dev libgmock-dev libbenchmark-dev \
        libzmq3-dev cppzmq-dev libmsgpack-cxx-dev libcpp-httplib-dev \
        python3 python3-pip python3-venv \
        libosmesa6 libgl1 libglfw3 \
        stress-ng procps \
    && rm -rf /var/lib/apt/lists/* \
    && ln -sf /usr/bin/clang-18 /usr/local/bin/clang \
    && ln -sf /usr/bin/clang++-18 /usr/local/bin/clang++ \
    && ln -sf /usr/bin/clang-format-18 /usr/local/bin/clang-format \
    && ln -sf /usr/bin/clang-tidy-18 /usr/local/bin/clang-tidy

ARG MUJOCO_VERSION=4.1.0
RUN curl -fsSL "https://github.com/google-deepmind/mujoco/releases/download/${MUJOCO_VERSION}/mujoco-${MUJOCO_VERSION}-linux-x86_64.tar.gz" \
        | tar -xz -C /opt \
    && ln -s "/opt/mujoco-${MUJOCO_VERSION}" /opt/mujoco
ENV MUJOCO_DIR=/opt/mujoco \
    LD_LIBRARY_PATH=/opt/mujoco/lib \
    MUJOCO_GL=osmesa \
    PYOPENGL_PLATFORM=osmesa

RUN python3 -m pip install --no-cache-dir --break-system-packages \
        "mujoco==${MUJOCO_VERSION}" numpy matplotlib imageio imageio-ffmpeg pyzmq msgpack

WORKDIR /ws
