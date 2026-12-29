# syntax=docker/dockerfile:1.7
# grove-g1's dev image: CUDA 13.5 with cuDNN on Ubuntu 26.04, ROS 2 Lyrical, and everything the
# stack builds against. Stages run from the slowest-changing (CUDA, ROS) to the fastest (the
# simulator, built from its submodule), and apt, pip and compiler caches live in BuildKit cache
# mounts, so a change rebuilds only the layers after it and downloads nothing twice.

# Pinned by digest: the tag moves, and the published image's tag (scripts/dev-image-tag.sh) hashes
# this file, so the same tag must always mean the same base. The digest is the multi-arch index.
ARG CUDA_IMAGE=nvidia/cuda:13.5.1-cudnn-devel-ubuntu26.04@sha256:40c2d488b559764e8f01ad80a797a9ad5a51609be5727afa9fd9e1df4097f289

FROM ${CUDA_IMAGE} AS ros

ARG ROS_DISTRO=lyrical
ENV DEBIAN_FRONTEND=noninteractive \
    LANG=en_US.UTF-8 \
    LC_ALL=en_US.UTF-8 \
    ROS_DISTRO=${ROS_DISTRO} \
    PIP_BREAK_SYSTEM_PACKAGES=1 \
    NVIDIA_DRIVER_CAPABILITIES=compute,utility,graphics,video,display \
    QT_X11_NO_MITSHM=1
SHELL ["/bin/bash", "-o", "pipefail", "-c"]

# apt keeps what it downloads, in the cache mounts below, instead of deleting it per layer.
RUN rm -f /etc/apt/apt.conf.d/docker-clean && \
    echo 'Binary::apt::APT::Keep-Downloaded-Packages "true";' > /etc/apt/apt.conf.d/keep-cache

ARG ROS_APT_SOURCE_VERSION=1.3.0
RUN --mount=type=cache,target=/var/cache/apt,sharing=locked \
    --mount=type=cache,target=/var/lib/apt,sharing=locked \
    apt-get update && \
    apt-get install -y --no-install-recommends ca-certificates curl locales && \
    locale-gen en_US.UTF-8 && \
    codename="$(. /etc/os-release && echo "${UBUNTU_CODENAME}")" && \
    curl -fsSL -o /tmp/ros2-apt-source.deb \
      "https://github.com/ros-infrastructure/ros-apt-source/releases/download/${ROS_APT_SOURCE_VERSION}/ros2-apt-source_${ROS_APT_SOURCE_VERSION}.${codename}_all.deb" && \
    apt-get install -y /tmp/ros2-apt-source.deb && \
    rm /tmp/ros2-apt-source.deb

RUN --mount=type=cache,target=/var/cache/apt,sharing=locked \
    --mount=type=cache,target=/var/lib/apt,sharing=locked \
    apt-get update && \
    apt-get install -y --no-install-recommends \
      ros-${ROS_DISTRO}-desktop-full \
      ros-${ROS_DISTRO}-ros-gz \
      ros-dev-tools

FROM ros AS deps

# The ROS packages the stack uses, and the libraries its packages and the SDKs build against.
# Mesa GL is for headless Xvfb.
RUN --mount=type=cache,target=/var/cache/apt,sharing=locked \
    --mount=type=cache,target=/var/lib/apt,sharing=locked \
    apt-get update && \
    apt-get install -y --no-install-recommends \
      ros-${ROS_DISTRO}-audio-common-msgs \
      ros-${ROS_DISTRO}-backward-ros \
      ros-${ROS_DISTRO}-behaviortree-cpp \
      ros-${ROS_DISTRO}-control-toolbox \
      ros-${ROS_DISTRO}-hri-msgs \
      ros-${ROS_DISTRO}-launch-testing \
      ros-${ROS_DISTRO}-launch-testing-ament-cmake \
      ros-${ROS_DISTRO}-moveit \
      ros-${ROS_DISTRO}-moveit-configs-utils \
      ros-${ROS_DISTRO}-moveit-ros-perception \
      ros-${ROS_DISTRO}-moveit-servo \
      ros-${ROS_DISTRO}-moveit-setup-assistant \
      ros-${ROS_DISTRO}-nav2-bringup \
      ros-${ROS_DISTRO}-navigation2 \
      ros-${ROS_DISTRO}-pick-ik \
      ros-${ROS_DISTRO}-pointcloud-to-laserscan \
      ros-${ROS_DISTRO}-realsense2-description \
      ros-${ROS_DISTRO}-realtime-tools \
      ros-${ROS_DISTRO}-rmw-zenoh-cpp \
      ros-${ROS_DISTRO}-ros2-control \
      ros-${ROS_DISTRO}-ros2-control-cmake \
      ros-${ROS_DISTRO}-ros2-controllers \
      ros-${ROS_DISTRO}-ros2launch \
      ros-${ROS_DISTRO}-ros2trace \
      ros-${ROS_DISTRO}-slam-toolbox \
      ros-${ROS_DISTRO}-teleop-twist-keyboard \
      ros-${ROS_DISTRO}-tinyxml2-vendor \
      ros-${ROS_DISTRO}-transmission-interface \
      ros-${ROS_DISTRO}-vision-msgs \
      ros-${ROS_DISTRO}-xacro \
      ccache \
      libboost-all-dev \
      libeigen3-dev \
      libfmt-dev \
      libgl1-mesa-dri \
      libglfw3-dev \
      libglx-mesa0 \
      libspdlog-dev \
      libyaml-cpp-dev \
      nlohmann-json3-dev \
      python3-msgpack \
      python3-pip \
      python3-zmq \
      xvfb

# behaviortree_cpp's CMake export looks for its library in lib/, but the package installs it under
# the multiarch directory.
RUN test -e "/opt/ros/${ROS_DISTRO}/lib/libbehaviortree_cpp.so" || \
    ln -s "$(dpkg-architecture -qDEB_HOST_MULTIARCH)/libbehaviortree_cpp.so" \
          "/opt/ros/${ROS_DISTRO}/lib/libbehaviortree_cpp.so"

# ruff and the LLVM tools are PINNED, and .github/ci.Dockerfile pins the same versions; ci.yml
# fails if they drift. Neither tool's rule set is stable across versions. NervROS links with clang
# and mold, and r2r's bindgen needs libclang, so the agent builds in here too. A Fortran dependency
# brings a partial GCC 16, which clang picks over the default GCC 15: its libstdc++ lets clang link
# C++. clang-tidy and clangd are pointed at GCC 15's headers (g1_common.cmake, .clangd).
ARG LLVM_VERSION=18
ARG RUFF_VERSION=0.16.1
RUN --mount=type=cache,target=/var/cache/apt,sharing=locked \
    --mount=type=cache,target=/var/lib/apt,sharing=locked \
    --mount=type=cache,target=/root/.cache/pip \
    apt-get update && \
    apt-get install -y --no-install-recommends \
      clang-${LLVM_VERSION} clangd-${LLVM_VERSION} clang-format-${LLVM_VERSION} \
      clang-tidy-${LLVM_VERSION} libclang-${LLVM_VERSION}-dev libstdc++-16-dev mold && \
    for tool in clang clangd clang-format clang-tidy run-clang-tidy; do \
      update-alternatives --install "/usr/bin/${tool}" "${tool}" "/usr/bin/${tool}-${LLVM_VERSION}" 100; \
    done && \
    python3 -m pip install ruff==${RUFF_VERSION} && \
    python3 -m pip install --no-deps msgpack-numpy==0.4.8

# TensorRT for CUDA 13.5 from NVIDIA's repository, which the base image lists: sam3_inference and
# graspgenx_inference run their models as TensorRT engines from C++. Every package is pinned, the
# dependencies too: they require one exact version, and apt takes the newest for any left out. The
# host driver must support CUDA 13.5.
ARG TENSORRT_VERSION=11.5.0.63-1+cuda13.5
RUN --mount=type=cache,target=/var/cache/apt,sharing=locked \
    --mount=type=cache,target=/var/lib/apt,sharing=locked \
    apt-get update && \
    pin() { echo "$1${TENSORRT_VERSION:+=${TENSORRT_VERSION}}"; } && \
    apt-get install -y --no-install-recommends \
      "$(pin libnvinfer11)" "$(pin libnvinfer-headers-dev)" "$(pin libnvinfer-dev)" \
      "$(pin libnvonnxparsers11)" "$(pin libnvonnxparsers-dev)" "$(pin libnvinfer-bin)" \
      "$(pin libnvinfer-lean11)" "$(pin libnvinfer-plugin11)" "$(pin libnvinfer-vc-plugin11)" \
      "$(pin libnvinfer-dispatch11)" "$(pin libnvinfer-safe-headers-dev)"

# The walking policy's runtime. Microsoft's NuGet package: the GitHub releases are gone, and its
# library is the same build.
ARG ONNXRUNTIME_VERSION=1.20.1
RUN curl -fsSL -o /tmp/onnxruntime.nupkg \
      "https://api.nuget.org/v3-flatcontainer/microsoft.ml.onnxruntime/${ONNXRUNTIME_VERSION}/microsoft.ml.onnxruntime.${ONNXRUNTIME_VERSION}.nupkg" && \
    python3 -m zipfile -e /tmp/onnxruntime.nupkg /tmp/onnxruntime && \
    mkdir -p /opt/onnxruntime/lib && \
    cp -r /tmp/onnxruntime/build/native/include /opt/onnxruntime/include && \
    cp /tmp/onnxruntime/runtimes/linux-x64/native/*.so /opt/onnxruntime/lib/ && \
    rm -rf /tmp/onnxruntime /tmp/onnxruntime.nupkg && \
    echo /opt/onnxruntime/lib > /etc/ld.so.conf.d/onnxruntime.conf && \
    ldconfig

# Third-party SDKs built from pinned commits, in a stage of their own so the dev image keeps only
# what they install.
FROM deps AS sdk

# cc1plus takes 0.5-1 GB, so one job per core OOM-kills a 32-core, 30 GB machine mid-build.
ARG BUILD_JOBS=8
ENV CCACHE_DIR=/root/.ccache CMAKE_C_COMPILER_LAUNCHER=ccache CMAKE_CXX_COMPILER_LAUNCHER=ccache

ARG UNITREE_SDK2_SHA=21d0a3b2c46ee48c8fdf2783becb6be3beb0a59b
RUN --mount=type=cache,target=/root/.ccache \
    git init -q /tmp/unitree_sdk2 && cd /tmp/unitree_sdk2 && \
    git remote add origin https://github.com/unitreerobotics/unitree_sdk2.git && \
    git fetch -q --depth 1 origin ${UNITREE_SDK2_SHA} && git checkout -q FETCH_HEAD && \
    cmake -S . -B build -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX=/opt/unitree_robotics \
          -DBUILD_EXAMPLES=OFF && \
    cmake --build build --parallel "${BUILD_JOBS}" && cmake --install build && \
    rm -rf /tmp/unitree_sdk2

# Livox-SDK2 asks for CMake 3.0, which CMake 4 refuses without a policy floor.
ARG LIVOX_SDK2_SHA=08f523c930b2f0ba1e98a6afaa8d7476bf479908
RUN --mount=type=cache,target=/root/.ccache \
    git init -q /tmp/Livox-SDK2 && cd /tmp/Livox-SDK2 && \
    git remote add origin https://github.com/Livox-SDK/Livox-SDK2.git && \
    git fetch -q --depth 1 origin ${LIVOX_SDK2_SHA} && git checkout -q FETCH_HEAD && \
    cmake -S . -B build -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX=/opt/livox \
          -DCMAKE_POLICY_VERSION_MINIMUM=3.5 && \
    cmake --build build --parallel "${BUILD_JOBS}" && cmake --install build && \
    rm -rf /tmp/Livox-SDK2

ARG MUJOCO_VERSION=3.3.6
RUN mkdir -p /opt/mujoco && \
    curl -fsSL "https://github.com/google-deepmind/mujoco/releases/download/${MUJOCO_VERSION}/mujoco-${MUJOCO_VERSION}-linux-x86_64.tar.gz" \
      | tar -xz --strip-components=1 -C /opt/mujoco && \
    rm -rf /opt/mujoco/sample /opt/mujoco/bin /opt/mujoco/doc /opt/mujoco/model

# GraspGenX's C++ runtime, which graspgenx_inference links: NVlabs' cpp_runtime at the commit whose
# export tools that package's README names. Upstream compiles its kernels for the GPU it finds; an
# image build has none, so they are compiled for Ampere, Ada and Blackwell. A stage of its own, since
# it needs only CUDA and TensorRT.
FROM deps AS graspgenx
ARG BUILD_JOBS=8
ARG GRASPGENX_SHA=16349a5c5d5cea1da6c3b0541d60c8312f0b0db6
RUN git init -q /tmp/GraspGenX && cd /tmp/GraspGenX && \
    git remote add origin https://github.com/NVlabs/GraspGenX.git && \
    git fetch -q --depth 1 origin ${GRASPGENX_SHA} && git checkout -q FETCH_HEAD -- cpp_runtime && \
    sed -i '/CUDA_ARCHITECTURES native/d' cpp_runtime/CMakeLists.txt && \
    cmake -S cpp_runtime -B build -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX=/opt/graspgenx \
          -DCMAKE_CUDA_COMPILER=/usr/local/cuda/bin/nvcc -DCMAKE_CUDA_ARCHITECTURES="86;89;120" && \
    cmake --build build --target graspgenx_runtime --parallel "${BUILD_JOBS}" && \
    cmake --install build && \
    rm -rf /tmp/GraspGenX

# unitree_mujoco's `simulate` from the submodule workspace/vendor/unitree_mujoco (upstream plus
# grove-g1's changes on the grove branch of Adyansh04/unitree_mujoco). Last, since it changes most.
FROM sdk AS sim
COPY workspace/vendor/unitree_mujoco/ /opt/unitree_robotics/unitree_mujoco/
RUN --mount=type=cache,target=/root/.ccache \
    cd /opt/unitree_robotics/unitree_mujoco && \
    { [ -f simulate/CMakeLists.txt ] || \
      { echo "workspace/vendor/unitree_mujoco is empty: git submodule update --init"; exit 1; }; } && \
    rm -rf .git simulate/build simulate/mujoco && \
    cp -r /opt/mujoco simulate/mujoco && \
    cmake -S simulate -B simulate/build -DCMAKE_BUILD_TYPE=Release \
          -DCMAKE_PREFIX_PATH=/opt/unitree_robotics/lib/cmake && \
    cmake --build simulate/build --target unitree_mujoco --parallel "${BUILD_JOBS}" && \
    rm -rf simulate/build/CMakeFiles

FROM deps AS dev

# NervROS's GUI tests render offscreen through wgpu, which needs the Vulkan loader and a driver:
# the host's NVIDIA one through the container toolkit, or Mesa's lavapipe where there is no GPU.
RUN --mount=type=cache,target=/var/cache/apt,sharing=locked \
    --mount=type=cache,target=/var/lib/apt,sharing=locked \
    apt-get update && \
    apt-get install -y --no-install-recommends libvulkan1 mesa-vulkan-drivers

# Rust for NervROS, at the version its rust-toolchain.toml pins (ci.yml fails if they drift), so
# cargo never downloads another toolchain inside the container.
ARG RUST_VERSION=1.97.1
ENV RUSTUP_HOME=/usr/local/rustup \
    CARGO_HOME=/usr/local/cargo \
    PATH=/usr/local/cargo/bin:${PATH}
RUN curl --proto '=https' --tlsv1.2 -fsSL https://sh.rustup.rs | \
      sh -s -- -y --no-modify-path --profile minimal --default-toolchain "${RUST_VERSION}" \
        --component rustfmt --component clippy && \
    rustc --version

COPY --from=sdk /opt/livox/ /usr/local/
COPY --from=graspgenx /opt/graspgenx/ /usr/local/
COPY --from=sdk /opt/unitree_robotics/ /opt/unitree_robotics/
COPY --from=sim /opt/unitree_robotics/unitree_mujoco/ /opt/unitree_robotics/unitree_mujoco/
RUN ldconfig

# ROS runs on Zenoh and never loads a CycloneDDS RMW: unitree_sdk2 links its own CycloneDDS inside
# the hardware component, and two libddsc.so.0 of different ABIs corrupt the heap. Nodes find each
# other through the container's Zenoh router (docker-compose.yml). CycloneDDS stays on loopback for
# the SDK.
COPY .devcontainer/cyclonedds.xml /etc/cyclonedds/cyclonedds.xml
ENV RMW_IMPLEMENTATION=rmw_zenoh_cpp \
    CYCLONEDDS_URI=file:///etc/cyclonedds/cyclonedds.xml \
    ROS_DOMAIN_ID=1 \
    PATH=/usr/local/cuda/bin:${PATH}
RUN echo 'export ROS_DOMAIN_ID="${GROVE_G1_ROS_DOMAIN_ID:-1}"' > /etc/profile.d/99-grove-g1-env.sh && \
    echo "source /opt/ros/${ROS_DISTRO}/setup.bash" >> /root/.bashrc

# Editor configs come from the mounted repository.
RUN ln -sf /root/.host-repo/.clangd       /root/.clangd && \
    ln -sf /root/.host-repo/.clang-format /root/.clang-format && \
    ln -sf /root/.host-repo/.clang-tidy   /root/.clang-tidy && \
    ln -sf /root/.host-repo/ruff.toml     /root/ruff.toml && \
    mkdir -p /root/workspace/src /root/data

WORKDIR /root/workspace
