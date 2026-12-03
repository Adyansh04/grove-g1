# Build-and-test image for CI, not the development environment: .devcontainer/Dockerfile is too
# big (19 GB) for a runner to pull. This carries only what the packages link against.
#
# No MuJoCo, CUDA, Xvfb or unitree_mujoco, so nothing under `ctest -L simulator` runs here. RViz
# arrives anyway as a dependency of the moveit and navigation2 metapackages.
#
# The version ARGs must match .devcontainer/Dockerfile; ci.yml fails the build if they drift.
FROM ros:jazzy-ros-base

# Must match .devcontainer/Dockerfile: every `ros-${ROS_DISTRO}-*` apt name below resolves
# through it.
ARG ROS_DISTRO=jazzy

SHELL ["/bin/bash", "-o", "pipefail", "-c"]
ENV DEBIAN_FRONTEND=noninteractive

# clang-format and clang-tidy change between major versions, so both are pinned to the dev
# container's or the clang_*_check tests disagree with a local run. liburdfdom-tools provides
# check_urdf for g1_description's xacro test.
ARG LLVM_VERSION=18
RUN apt-get update && apt-get install -y --no-install-recommends \
        build-essential \
        ccache \
        clang-format-${LLVM_VERSION} \
        clang-tidy-${LLVM_VERSION} \
        cmake \
        curl \
        gcovr \
        git \
        liburdfdom-tools \
        python3-colcon-common-extensions \
        python3-pip \
    && ln -sf /usr/bin/clang-format-${LLVM_VERSION} /usr/bin/clang-format \
    && ln -sf /usr/bin/clang-tidy-${LLVM_VERSION} /usr/bin/clang-tidy \
    && ln -sf /usr/bin/run-clang-tidy-${LLVM_VERSION} /usr/bin/run-clang-tidy \
    && rm -rf /var/lib/apt/lists/*

# Pinned: ruff's rule set changes between minor versions. --break-system-packages because
# Ubuntu 24.04 marks the system Python externally managed (PEP 668) and refuses the install.
ARG RUFF_VERSION=0.16.1
RUN python3 -m pip install --no-cache-dir --break-system-packages ruff==${RUFF_VERSION}

# libboost/libeigen are unitree_sdk2's, PCL is FAST-LIO's.
RUN apt-get update && apt-get install -y --no-install-recommends \
        libboost-all-dev \
        libeigen3-dev \
        libfmt-dev \
        libpcl-dev \
        libspdlog-dev \
        libyaml-cpp-dev \
        nlohmann-json3-dev \
    && rm -rf /var/lib/apt/lists/*

# ROS packages the workspace builds against; ros-base carries none of them.
RUN apt-get update && apt-get install -y --no-install-recommends \
        ros-${ROS_DISTRO}-ament-cmake-gmock \
        ros-${ROS_DISTRO}-ament-cmake-pytest \
        ros-${ROS_DISTRO}-ament-lint-auto \
        ros-${ROS_DISTRO}-ament-lint-common \
        ros-${ROS_DISTRO}-behaviortree-cpp \
        ros-${ROS_DISTRO}-launch-testing \
        ros-${ROS_DISTRO}-launch-testing-ament-cmake \
        ros-${ROS_DISTRO}-moveit \
        ros-${ROS_DISTRO}-moveit-configs-utils \
        ros-${ROS_DISTRO}-moveit-ros-perception \
        ros-${ROS_DISTRO}-moveit-servo \
        ros-${ROS_DISTRO}-navigation2 \
        ros-${ROS_DISTRO}-nav2-bringup \
        ros-${ROS_DISTRO}-pcl-conversions \
        ros-${ROS_DISTRO}-pcl-ros \
        ros-${ROS_DISTRO}-pick-ik \
        ros-${ROS_DISTRO}-pointcloud-to-laserscan \
        ros-${ROS_DISTRO}-realsense2-description \
        ros-${ROS_DISTRO}-realtime-tools \
        ros-${ROS_DISTRO}-rmw-zenoh-cpp \
        ros-${ROS_DISTRO}-ros2-control \
        ros-${ROS_DISTRO}-ros2-controllers \
        ros-${ROS_DISTRO}-slam-toolbox \
        ros-${ROS_DISTRO}-vision-msgs \
        ros-${ROS_DISTRO}-xacro \
    && rm -rf /var/lib/apt/lists/*

# The policy adapter's runtime deps, mirrored from .devcontainer/Dockerfile.
RUN apt-get update && apt-get install -y --no-install-recommends \
        python3-zmq \
        python3-msgpack \
    && rm -rf /var/lib/apt/lists/* && \
    python3 -m pip install --no-cache-dir --no-deps --break-system-packages msgpack-numpy==0.4.8

# behaviortree_cpp 4.9.1 installs under lib/<triplet>/ while its own CMake export looks in
# lib/, so dependants fail to configure. Guarded so a fixed release keeps its real file.
RUN test -e /opt/ros/${ROS_DISTRO}/lib/libbehaviortree_cpp.so || \
    ln -s "$(dpkg-architecture -qDEB_HOST_MULTIARCH)/libbehaviortree_cpp.so" \
          /opt/ros/${ROS_DISTRO}/lib/libbehaviortree_cpp.so

# Parallelism for the three source builds below, sized for the GitHub runner: cc1plus takes
# 0.5-1 GB here, so allow one job per ~2 GB of RAM. Raise with --build-arg BUILD_JOBS=N.
ARG BUILD_JOBS=3

# --- unitree_sdk2 -------------------------------------------------------------------------
ARG UNITREE_SDK2_SHA=21d0a3b2c46ee48c8fdf2783becb6be3beb0a59b
RUN git init -q /tmp/unitree_sdk2 && \
    cd /tmp/unitree_sdk2 && \
    git remote add origin https://github.com/unitreerobotics/unitree_sdk2.git && \
    git fetch --depth 1 origin ${UNITREE_SDK2_SHA} && \
    git checkout -q FETCH_HEAD && \
    mkdir build && cd build && \
    cmake .. -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX=/opt/unitree_robotics && \
    make -j"${BUILD_JOBS}" install && \
    ldconfig && \
    rm -rf /tmp/unitree_sdk2

# --- Livox-SDK2 ---------------------------------------------------------------------------
# livox_ros_driver2 does find_library(... REQUIRED) for it, and that driver defines the
# CustomMsg both FAST-LIO and g1_sensor_relay speak.
ARG LIVOX_SDK2_SHA=08f523c930b2f0ba1e98a6afaa8d7476bf479908
RUN git init -q /tmp/Livox-SDK2 && \
    cd /tmp/Livox-SDK2 && \
    git remote add origin https://github.com/Livox-SDK/Livox-SDK2.git && \
    git fetch --depth 1 origin ${LIVOX_SDK2_SHA} && \
    git checkout -q FETCH_HEAD && \
    mkdir build && cd build && \
    cmake .. -DCMAKE_BUILD_TYPE=Release && \
    make -j"${BUILD_JOBS}" install && \
    ldconfig && \
    rm -rf /tmp/Livox-SDK2

# --- ONNX Runtime -------------------------------------------------------------------------
# g1_controllers links it to run the balance policy. CPU build only, from Microsoft's NuGet
# package: the GitHub releases are gone, and its library is the same build.
ARG ONNXRUNTIME_VERSION=1.20.1
RUN mkdir -p /opt/onnxruntime/lib && \
    curl -fsSL -o /tmp/onnxruntime.nupkg "https://api.nuget.org/v3-flatcontainer/microsoft.ml.onnxruntime/${ONNXRUNTIME_VERSION}/microsoft.ml.onnxruntime.${ONNXRUNTIME_VERSION}.nupkg" && \
    python3 -m zipfile -e /tmp/onnxruntime.nupkg /tmp/onnxruntime && \
    cp -r /tmp/onnxruntime/build/native/include /opt/onnxruntime/include && \
    cp /tmp/onnxruntime/runtimes/linux-x64/native/*.so /opt/onnxruntime/lib/ && \
    rm -rf /tmp/onnxruntime /tmp/onnxruntime.nupkg && \
    echo /opt/onnxruntime/lib > /etc/ld.so.conf.d/onnxruntime.conf && \
    ldconfig

# Pillow, for canopy's model-server tests that ci.yml runs outside colcon.
RUN apt-get update && apt-get install -y --no-install-recommends python3-pil \
    && rm -rf /var/lib/apt/lists/*

# Loopback DDS: a runner binding its real NIC would put a test's rt/lowcmd on GitHub's network.
RUN mkdir -p /etc/cyclonedds && \
    printf '%s\n' \
      '<?xml version="1.0" encoding="UTF-8" ?>' \
      '<CycloneDDS xmlns="https://cdds.io/config">' \
      '  <Domain id="any"><General><Interfaces>' \
      '    <NetworkInterface name="lo" priority="default" multicast="default" />' \
      '  </Interfaces></General></Domain>' \
      '</CycloneDDS>' > /etc/cyclonedds/cyclonedds.xml

# RMW_IMPLEMENTATION must match .devcontainer/Dockerfile; ci.yml checks that it does. The tests
# reach each other through a Zenoh router that ci.yml starts.
ENV RMW_IMPLEMENTATION=rmw_zenoh_cpp
ENV CYCLONEDDS_URI=file:///etc/cyclonedds/cyclonedds.xml
ENV ROS_DOMAIN_ID=1
ENV CMAKE_C_COMPILER_LAUNCHER=ccache
ENV CMAKE_CXX_COMPILER_LAUNCHER=ccache

WORKDIR /workspace
