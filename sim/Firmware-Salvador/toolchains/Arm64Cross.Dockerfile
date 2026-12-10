# Lightweight Ubuntu 22.04 ARM64 (aarch64 / Jetson Orin) cross-compile image
# for Firmware-Salvador.
#
# Replaces the 30.4 GB nvcr.io/nvidia/jetpack-linux-aarch64-crosscompile-x86
# base image with native Ubuntu 22.04 multiarch (:arm64) + NVIDIA's
# cross-linux-aarch64 CUDA 12.6 / TensorRT 10.3 packages + pre-cached sources
# from tools/sim-src.
#
# Build from repository root:
#   docker build -m 8g \
#     -f sim/Firmware-Salvador/toolchains/Arm64Cross.Dockerfile \
#     -t hywk-arm64-build:latest \
#     tools/sim-src

FROM ubuntu:22.04

ARG DEBIAN_FRONTEND=noninteractive
ARG JOBS=4
ENV TARGET_FS=/l4t/targetfs
ENV SYSROOT=/l4t/targetfs/usr

# -----------------------------------------------------------------------------
# 1. Multiarch apt setup + cross toolchain + ARM64 target dev packages
# -----------------------------------------------------------------------------
RUN set -eux; \
    dpkg --add-architecture arm64; \
    printf '%s\n' \
        'deb [arch=amd64] http://archive.ubuntu.com/ubuntu/ jammy main restricted universe multiverse' \
        'deb [arch=amd64] http://archive.ubuntu.com/ubuntu/ jammy-updates main restricted universe multiverse' \
        'deb [arch=amd64] http://archive.ubuntu.com/ubuntu/ jammy-security main restricted universe multiverse' \
        'deb [arch=arm64] http://ports.ubuntu.com/ubuntu-ports/ jammy main restricted universe multiverse' \
        'deb [arch=arm64] http://ports.ubuntu.com/ubuntu-ports/ jammy-updates main restricted universe multiverse' \
        'deb [arch=arm64] http://ports.ubuntu.com/ubuntu-ports/ jammy-security main restricted universe multiverse' \
        > /etc/apt/sources.list; \
    apt-get update; \
    apt-get install -y --no-install-recommends \
        build-essential \
        gcc-11-aarch64-linux-gnu \
        g++-11-aarch64-linux-gnu \
        gcc-aarch64-linux-gnu \
        g++-aarch64-linux-gnu \
        pkg-config \
        cmake \
        ninja-build \
        git \
        curl \
        wget \
        unzip \
        zstd \
        file \
        ca-certificates \
        gnupg \
        python3 \
        patchelf \
        rsync \
        libopencv-dev:arm64 \
        libeigen3-dev \
        libusb-1.0-0-dev:arm64 \
        libudev-dev:arm64 \
        zlib1g-dev:arm64 \
        libssl-dev:arm64 \
        libtbb-dev:arm64; \
    printf '%s\n' \
        '#!/bin/sh' \
        'export PKG_CONFIG_LIBDIR=/usr/lib/aarch64-linux-gnu/pkgconfig:/usr/share/pkgconfig:/l4t/targetfs/usr/lib/pkgconfig' \
        'exec /usr/bin/pkg-config "$@"' \
        > /usr/bin/aarch64-linux-gnu-pkg-config; \
    chmod +x /usr/bin/aarch64-linux-gnu-pkg-config; \
    rm -rf /var/lib/apt/lists/*

# -----------------------------------------------------------------------------
# 2. NVIDIA CUDA 12.6 & TensorRT 10.3 cross-aarch64 packages + sysroot layout
# -----------------------------------------------------------------------------
RUN set -eux; \
    curl -fsSL -o /tmp/cuda-keyring.deb \
        https://developer.download.nvidia.com/compute/cuda/repos/ubuntu2204/x86_64/cuda-keyring_1.1-1_all.deb; \
    dpkg -i /tmp/cuda-keyring.deb; \
    rm -f /tmp/cuda-keyring.deb; \
    echo "deb [signed-by=/usr/share/keyrings/cuda-archive-keyring.gpg] https://developer.download.nvidia.com/compute/cuda/repos/ubuntu2204/cross-linux-aarch64/ /" \
        > /etc/apt/sources.list.d/cuda-ubuntu2204-cross-aarch64.list; \
    apt-get update; \
    apt-get install -y --no-install-recommends \
        cuda-nvcc-12-6 \
        cuda-nvcc-cross-aarch64-12-6 \
        cuda-cudart-cross-aarch64-12-6 \
        cuda-cccl-cross-aarch64-12-6 \
        cuda-driver-cross-aarch64-12-6 \
        libnvinfer10-cross-aarch64=10.3.0.26-1+cuda12.5 \
        libnvinfer-headers-dev-cross-aarch64=10.3.0.26-1+cuda12.5 \
        libnvinfer-dev-cross-aarch64=10.3.0.26-1+cuda12.5 \
        libnvinfer-plugin10-cross-aarch64=10.3.0.26-1+cuda12.5 \
        libnvinfer-headers-plugin-dev-cross-aarch64=10.3.0.26-1+cuda12.5 \
        libnvinfer-plugin-dev-cross-aarch64=10.3.0.26-1+cuda12.5; \
    rm -rf /var/lib/apt/lists/*; \
    mkdir -p \
        ${SYSROOT}/include \
        ${SYSROOT}/lib/aarch64-linux-gnu/nvidia \
        ${SYSROOT}/local \
        ${SYSROOT}/lib/gcc/aarch64-linux-gnu; \
    ln -sfn /usr/local/cuda-12.6/targets/aarch64-linux ${SYSROOT}/local/cuda; \
    ln -sfn /usr/include/opencv4 ${SYSROOT}/include/opencv4; \
    ln -sfn /usr/lib/gcc-cross/aarch64-linux-gnu/11 ${SYSROOT}/lib/gcc/aarch64-linux-gnu/11

# Minimal CMake toolchain used internally when cross-compiling 3rd-party deps.
RUN printf '%s\n' \
    'set(CMAKE_SYSTEM_NAME Linux)' \
    'set(CMAKE_SYSTEM_PROCESSOR aarch64)' \
    'set(CMAKE_C_COMPILER /usr/bin/aarch64-linux-gnu-gcc-11)' \
    'set(CMAKE_CXX_COMPILER /usr/bin/aarch64-linux-gnu-g++-11)' \
    'set(CMAKE_AR /usr/bin/aarch64-linux-gnu-ar CACHE FILEPATH "" FORCE)' \
    'set(CMAKE_RANLIB /usr/bin/aarch64-linux-gnu-ranlib CACHE FILEPATH "" FORCE)' \
    'set(CMAKE_LIBRARY_ARCHITECTURE "aarch64-linux-gnu" CACHE STRING "" FORCE)' \
    'set(CMAKE_FIND_ROOT_PATH /l4t/targetfs /usr/aarch64-linux-gnu /usr/lib/aarch64-linux-gnu)' \
    'set(CMAKE_FIND_ROOT_PATH_MODE_PROGRAM NEVER)' \
    'set(CMAKE_FIND_ROOT_PATH_MODE_LIBRARY BOTH)' \
    'set(CMAKE_FIND_ROOT_PATH_MODE_INCLUDE BOTH)' \
    'set(CMAKE_FIND_ROOT_PATH_MODE_PACKAGE BOTH)' \
    'set(CMAKE_TRY_COMPILE_TARGET_TYPE STATIC_LIBRARY)' \
    > /opt/cross-aarch64.cmake

# -----------------------------------------------------------------------------
# 3. SIMDe & loguru (from tools/sim-src cache)
# -----------------------------------------------------------------------------
COPY simde.tar.gz loguru.tar.gz /tmp/src/
RUN set -eux; \
    cd /tmp/src; \
    tar xf simde.tar.gz; \
    cp -a simde-0.8.2/simde ${SYSROOT}/include/; \
    tar xf loguru.tar.gz; \
    aarch64-linux-gnu-g++-11 -std=c++17 -O2 -fPIC -DLOGURU_WITH_STREAMS=1 \
        -c loguru-2.1.0/loguru.cpp -o /tmp/loguru.o; \
    aarch64-linux-gnu-ar rcs ${SYSROOT}/lib/libloguru.a /tmp/loguru.o; \
    mkdir -p ${SYSROOT}/include/loguru; \
    cp loguru-2.1.0/loguru.hpp ${SYSROOT}/include/loguru/; \
    rm -rf /tmp/src /tmp/loguru.o

# -----------------------------------------------------------------------------
# 4. Boost 1.89.0 (from tools/sim-src cache)
# -----------------------------------------------------------------------------
COPY boost_1_89_0.tar.gz /tmp/src/
RUN set -eux; \
    cd /tmp/src; \
    tar xf boost_1_89_0.tar.gz; \
    cd boost_1_89_0; \
    ./bootstrap.sh --prefix=${SYSROOT} \
        --with-libraries=program_options,filesystem,serialization,system,thread; \
    echo "using gcc : arm64 : aarch64-linux-gnu-g++-11 ;" > user-config.jam; \
    ./b2 -j${JOBS} \
        --user-config=user-config.jam \
        toolset=gcc-arm64 \
        architecture=arm \
        address-model=64 \
        link=static,shared \
        variant=release \
        threading=multi \
        install; \
    rm -rf /tmp/src

# -----------------------------------------------------------------------------
# 5. Apache Arrow 18.0.0 + Rerun C++ SDK 0.23.3 (prebuilt librerun_c__linux_arm64.a)
# -----------------------------------------------------------------------------
COPY arrow-18.0.0.tar.gz rerun_cpp_sdk.zip /tmp/src/
RUN set -eux; \
    cd /tmp/src; \
    tar xf arrow-18.0.0.tar.gz; \
    cmake -S apache-arrow-18.0.0/cpp -B build-arrow -G Ninja \
        -DCMAKE_TOOLCHAIN_FILE=/opt/cross-aarch64.cmake \
        -DCMAKE_BUILD_TYPE=Release \
        -DCMAKE_INSTALL_PREFIX=${SYSROOT} \
        -DCMAKE_INSTALL_LIBDIR=lib \
        --preset ninja-release-minimal \
        -DARROW_BUILD_SHARED=OFF \
        -DARROW_BUILD_STATIC=ON \
        -DARROW_COMPUTE=OFF \
        -DARROW_IPC=ON \
        -DARROW_JEMALLOC=OFF \
        -DARROW_MIMALLOC=ON \
        -DARROW_SIMD_LEVEL=NEON \
        -Dxsimd_SOURCE=BUNDLED \
        -DBOOST_SOURCE=SYSTEM \
        -DBoost_ROOT=${SYSROOT} \
        -DARROW_BOOST_USE_SHARED=OFF; \
    cmake --build build-arrow -j${JOBS}; \
    cmake --install build-arrow; \
    unzip -q rerun_cpp_sdk.zip; \
    cmake -S rerun_cpp_sdk -B build-rerun -G Ninja \
        -DCMAKE_TOOLCHAIN_FILE=/opt/cross-aarch64.cmake \
        -DCMAKE_BUILD_TYPE=Release \
        -DCMAKE_INSTALL_PREFIX=${SYSROOT} \
        -DCMAKE_INSTALL_LIBDIR=lib \
        -DCMAKE_PREFIX_PATH=${SYSROOT} \
        -DRERUN_DOWNLOAD_AND_BUILD_ARROW=OFF \
        -DRERUN_ARROW_LINK_SHARED=OFF \
        -DBUILD_SHARED_LIBS=OFF; \
    cmake --build build-rerun -j${JOBS}; \
    cmake --install build-rerun; \
    cp -f rerun_cpp_sdk/lib/librerun_c__linux_arm64.a ${SYSROOT}/lib/librerun_c.a; \
    rm -rf /tmp/src

# -----------------------------------------------------------------------------
# 6. TensorFlow Lite v2.10.0 (cross-compiled static libs + host flatc v2.0.6)
# -----------------------------------------------------------------------------
RUN set -eux; \
    mkdir -p /tmp/src && cd /tmp/src; \
    curl -fsSL -o flatbuffers.tar.gz \
        https://github.com/google/flatbuffers/archive/refs/tags/v2.0.6.tar.gz; \
    tar xf flatbuffers.tar.gz; \
    cmake -S flatbuffers-2.0.6 -B build-flatc -G Ninja \
        -DCMAKE_BUILD_TYPE=Release \
        -DFLATBUFFERS_BUILD_TESTS=OFF; \
    cmake --build build-flatc --target flatc -j${JOBS}; \
    curl -fsSL -o tf.tar.gz \
        https://github.com/tensorflow/tensorflow/archive/refs/tags/v2.10.0.tar.gz; \
    tar xf tf.tar.gz; \
    cmake -S tensorflow-2.10.0/tensorflow/lite -B build-tflite -G Ninja \
        -DCMAKE_TOOLCHAIN_FILE=/opt/cross-aarch64.cmake \
        -DCMAKE_BUILD_TYPE=Release \
        -DTFLITE_ENABLE_XNNPACK=ON \
        -DTFLITE_ENABLE_GPU=OFF \
        -DTFLITE_ENABLE_RUY=ON \
        -DFLATBUFFERS_FLATC_EXECUTABLE=/tmp/src/build-flatc/flatc \
        -DXNNPACK_ENABLE_ARM_I8MM=OFF; \
    cmake --build build-tflite -j${JOBS}; \
    find build-tflite -name "*.a" -exec cp -u {} ${SYSROOT}/lib/ \;; \
    mkdir -p ${SYSROOT}/include/tensorflow/lite; \
    rsync -a --include="*/" --include="*.h" --include="*.inc" --exclude="*" \
        tensorflow-2.10.0/tensorflow/lite/ ${SYSROOT}/include/tensorflow/lite/; \
    if [ -d build-tflite/flatbuffers/include/flatbuffers ]; then \
        cp -a build-tflite/flatbuffers/include/flatbuffers ${SYSROOT}/include/; \
    fi; \
    if [ -d build-tflite/abseil-cpp/absl ]; then \
        rsync -a --include="*/" --include="*.h" --include="*.inc" --exclude="*" \
            build-tflite/abseil-cpp/absl/ ${SYSROOT}/include/absl/; \
    fi; \
    rm -rf /tmp/src

# -----------------------------------------------------------------------------
# 7. Booster Robotics SDK (prebuilt aarch64)
# -----------------------------------------------------------------------------
RUN set -eux; \
    mkdir -p /tmp/src && cd /tmp/src; \
    curl -fsSL -o booster_sdk.tar.gz \
        https://github.com/BoosterRobotics/booster_robotics_sdk/archive/75e38b19f98becfcbf298b1c1a04171c2e7d8b8f.tar.gz; \
    tar xf booster_sdk.tar.gz; \
    SDK_DIR=$(find . -maxdepth 1 -type d -name "booster_robotics_sdk-*" | head -n 1); \
    cp -a "${SDK_DIR}/include/"* ${SYSROOT}/include/; \
    if [ -d "${SDK_DIR}/third_party/include" ]; then \
        cp -a "${SDK_DIR}/third_party/include/"* ${SYSROOT}/include/; \
    fi; \
    cp -a "${SDK_DIR}/lib/aarch64/"* ${SYSROOT}/lib/; \
    if [ -d "${SDK_DIR}/third_party/lib/aarch64" ]; then \
        cp -a "${SDK_DIR}/third_party/lib/aarch64/"* ${SYSROOT}/lib/; \
    fi; \
    rm -rf /tmp/src

# -----------------------------------------------------------------------------
# 8. librealsense2 v2.55.1 (ARM64 shared library)
# -----------------------------------------------------------------------------
RUN set -eux; \
    mkdir -p /tmp/src && cd /tmp/src; \
    curl -fsSL -o librealsense.tar.gz \
        https://github.com/IntelRealSense/librealsense/archive/refs/tags/v2.55.1.tar.gz; \
    tar xf librealsense.tar.gz; \
    cmake -S librealsense-2.55.1 -B build-rs -G Ninja \
        -DCMAKE_TOOLCHAIN_FILE=/opt/cross-aarch64.cmake \
        -DCMAKE_BUILD_TYPE=Release \
        -DCMAKE_INSTALL_PREFIX=${SYSROOT} \
        -DCMAKE_INSTALL_LIBDIR=lib \
        -DBUILD_SHARED_LIBS=ON \
        -DBUILD_EXAMPLES=OFF \
        -DBUILD_GRAPHICAL_EXAMPLES=OFF \
        -DBUILD_PYTHON_BINDINGS=OFF \
        -DBUILD_TOOLS=OFF \
        -DBUILD_UNIT_TESTS=OFF \
        -DBUILD_WITH_CUDA=OFF \
        -DFORCE_RSUSB_BACKEND=ON; \
    cmake --build build-rs -j${JOBS}; \
    cmake --install build-rs; \
    rm -rf /tmp/src

# -----------------------------------------------------------------------------
# 9. ZED SDK v5.0.7 (L4T 36.4 Tegra headers & ARM64 shared libraries)
# -----------------------------------------------------------------------------
RUN set -eux; \
    mkdir -p /tmp/zed_dl && cd /tmp/zed_dl; \
    curl -fsSL -o zed.run https://download.stereolabs.com/zedsdk/5.0/l4t36.4/jetsons; \
    chmod +x zed.run; \
    ./zed.run --noexec --target /tmp/zed_unpack; \
    ls -la /tmp/zed_unpack; \
    mkdir -p ${SYSROOT}/include ${SYSROOT}/lib; \
    for d in /tmp/zed_unpack /tmp/zed_unpack/usr /tmp/zed_unpack/usr/local/zed; do \
        if [ -d "${d}/include" ]; then cp -a "${d}/include/"* ${SYSROOT}/include/; fi; \
        if [ -d "${d}/lib" ]; then cp -a "${d}/lib/"* ${SYSROOT}/lib/; fi; \
    done; \
    ls -la ${SYSROOT}/lib/libsl_*; \
    rm -rf /tmp/zed_dl /tmp/zed_unpack

WORKDIR /workspace
