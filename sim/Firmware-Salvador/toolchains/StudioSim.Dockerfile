# Build image for the x86 Booster Studio port of Firmware-Salvador.
#
# Base is the same image Studio uses for the virtual K1, so the prebuilt
# libbooster_robotics_sdk.a, FastDDS 2.6 and the glibc/g++ ABI match the
# runtime container exactly.
#
# Build context: tools/sim-src (pre-downloaded tarballs + tflite x64 libs)
#   docker build -f sim/Firmware-Salvador/toolchains/StudioSim.Dockerfile \
#                -t hywk-sim-build tools/sim-src
#
# Result: /opt/hywk-sysroot with include/ and lib/ for all firmware deps.

FROM booster-robotics-registry.cn-beijing.cr.aliyuncs.com/virtual-robot/virtual-robot:0.9.8-alpha-humble

ARG DEBIAN_FRONTEND=noninteractive
# Compiling Boost/Arrow is memory hungry: 32 parallel g++ on a 15 GB machine
# without swap froze the whole desktop (2026-11-17).  Keep this conservative;
# the build is also run with `docker build -m 8g` so the kernel kills the build
# instead of thrashing the host.
ARG JOBS=8
ENV SYSROOT=/opt/hywk-sysroot

# OpenCV / Eigen come from Ubuntu 22.04 (OpenCV 4.5.4).  The ARM toolchain
# image had them baked in; here apt is enough.
RUN apt-get update && apt-get install -y --no-install-recommends \
        libopencv-dev libeigen3-dev build-essential unzip zstd ca-certificates \
        file ninja-build \
    && rm -rf /var/lib/apt/lists/*

RUN mkdir -p ${SYSROOT}/include ${SYSROOT}/lib ${SYSROOT}/bin

# ---------------------------------------------------------------- Boost 1.89
# boost_sysroot.cmake requires 1.89.  Only three libraries are needed.
COPY boost_1_89_0.tar.gz /tmp/src/
RUN cd /tmp/src && tar xf boost_1_89_0.tar.gz && cd boost_1_89_0 \
    && ./bootstrap.sh --prefix=${SYSROOT} \
         --with-libraries=program_options,filesystem,serialization \
    && ./b2 -j"${JOBS}" --layout=system variant=release link=shared threading=multi install \
    && cd / && rm -rf /tmp/src/boost_1_89_0 /tmp/src/boost_1_89_0.tar.gz

# ------------------------------------------------------------------- loguru
COPY loguru.tar.gz /tmp/src/
RUN cd /tmp/src && tar xf loguru.tar.gz \
    && mkdir -p ${SYSROOT}/include/loguru \
    && cp loguru-2.1.0/loguru.hpp ${SYSROOT}/include/loguru/ \
    && g++ -O2 -fPIC -pthread -DLOGURU_WITH_STREAMS=1 -I loguru-2.1.0 \
           -c loguru-2.1.0/loguru.cpp -o /tmp/loguru.o \
    && ar rcs ${SYSROOT}/lib/libloguru.a /tmp/loguru.o \
    && rm -rf /tmp/src/loguru.tar.gz loguru-2.1.0 /tmp/loguru.o

# --------------------------------------------------------------------- rerun
# The released C++ SDK is not a single prebuilt archive: it has to be compiled
# against Arrow C++.  Arrow 18.0.0 is the version the SDK pins
# (download_and_build_arrow.cmake), so build a minimal static Arrow first and
# then the SDK with RERUN_DOWNLOAD_AND_BUILD_ARROW=OFF.
COPY arrow-18.0.0.tar.gz /tmp/src/
COPY rerun_cpp_sdk.zip /tmp/src/
RUN cd /tmp/src && tar xf arrow-18.0.0.tar.gz \
    && cmake -S apache-arrow-18.0.0/cpp -B /tmp/arrow-build -GNinja \
         -DCMAKE_BUILD_TYPE=Release \
         -DCMAKE_INSTALL_PREFIX=${SYSROOT} \
         -DCMAKE_INSTALL_LIBDIR=lib \
         -DCMAKE_PREFIX_PATH=${SYSROOT} \
         -DARROW_BUILD_SHARED=OFF -DARROW_BUILD_STATIC=ON \
         -DARROW_COMPUTE=OFF -DARROW_IPC=ON \
         -DARROW_JEMALLOC=OFF -DARROW_MIMALLOC=OFF \
         -DARROW_BOOST_USE_SHARED=OFF -DBOOST_SOURCE=SYSTEM \
    && cmake --build /tmp/arrow-build -j"${JOBS}" \
    && cmake --install /tmp/arrow-build \
    && rm -rf /tmp/arrow-build /tmp/src/apache-arrow-18.0.0 /tmp/src/arrow-18.0.0.tar.gz

RUN cd /tmp/src && unzip -q rerun_cpp_sdk.zip \
    && cmake -S rerun_cpp_sdk -B /tmp/rerun-build -GNinja \
         -DCMAKE_BUILD_TYPE=Release \
         -DCMAKE_INSTALL_PREFIX=${SYSROOT} \
         -DCMAKE_PREFIX_PATH=${SYSROOT} \
         -DRERUN_DOWNLOAD_AND_BUILD_ARROW=OFF \
         -DRERUN_ARROW_LINK_SHARED=OFF \
         -DArrow_DIR=${SYSROOT}/lib/cmake/arrow \
    && cmake --build /tmp/rerun-build -j"${JOBS}" \
    && cmake --install /tmp/rerun-build \
    && ln -sf ${SYSROOT}/lib/librerun_c__linux_x64.a ${SYSROOT}/lib/librerun_c.a \
    && rm -rf /tmp/rerun-build /tmp/src/rerun_cpp_sdk /tmp/src/rerun_cpp_sdk.zip

# --------------------------------------------------------------- onnxruntime
COPY onnxruntime-linux-x64-1.20.1.tgz /tmp/src/
RUN cd /tmp/src && tar xf onnxruntime-linux-x64-1.20.1.tgz \
    && cp -a onnxruntime-linux-x64-1.20.1/include/* ${SYSROOT}/include/ \
    && cp -a onnxruntime-linux-x64-1.20.1/lib/* ${SYSROOT}/lib/ \
    && cd / && rm -rf /tmp/src/onnxruntime-linux-x64-1.20.1 /tmp/src/onnxruntime-linux-x64-1.20.1.tgz

# --------------------------------------------------------------------- SIMDe
COPY simde.tar.gz /tmp/src/
RUN cd /tmp/src && tar xf simde.tar.gz \
    && cp -a simde-0.8.2/simde ${SYSROOT}/include/ \
    && cd / && rm -rf /tmp/src/simde.tar.gz simde-0.8.2

# ----------------------------------------------------------- TensorFlow Lite
# The repository already ships x86_64 static libs under vision/tflite/x64.
# The tfliteexecuter sources expect the upstream tensorflow/lite/... header
# layout, so build that tree from the in-tree (renamed) C API headers.
COPY tflite/ /tmp/src/tflite/
RUN mkdir -p ${SYSROOT}/include/tensorflow/lite/c \
             ${SYSROOT}/include/tensorflow/lite/delegates/xnnpack \
             ${SYSROOT}/include/tflite \
    && cp /tmp/src/tflite/*.h ${SYSROOT}/include/tflite/ \
    && cp /tmp/src/tflite/tflite_c_api.h        ${SYSROOT}/include/tensorflow/lite/c/c_api.h \
    && cp /tmp/src/tflite/tflite_c_api_common.h ${SYSROOT}/include/tensorflow/lite/c/common.h \
    && cp /tmp/src/tflite/tflite_c_api_types.h  ${SYSROOT}/include/tensorflow/lite/c/c_api_types.h \
    && cp /tmp/src/tflite/tflite_c_api_xnnpack_delegate.h \
          ${SYSROOT}/include/tensorflow/lite/delegates/xnnpack/xnnpack_delegate.h \
    && cp /tmp/src/tflite/x64/*.a ${SYSROOT}/lib/ \
    && rm -rf /tmp/src/tflite

# --------------------------------------------------------------- Booster SDK
# SDK static lib and generated IDL headers, its bundled FastDDS/fastcdr/
# foonathan headers, plus the runtime .so files from the ROS 2 installation.
RUN cp -a /opt/booster/python3/site-packages/include/booster* ${SYSROOT}/include/ \
    && cp /opt/booster/python3/site-packages/lib/libbooster_robotics_sdk.a ${SYSROOT}/lib/ \
    && cp -a /opt/booster/python3/site-packages/include/booster_fastdds/. ${SYSROOT}/include/ \
    && cp -a /opt/ros/humble/lib/libfastrtps.so* /opt/ros/humble/lib/libfastcdr.so* \
             /opt/ros/humble/lib/libfoonathan_memory-*.a ${SYSROOT}/lib/

# Sanity: the pieces the CMake files look for must exist.
RUN set -e; for f in lib/libboost_program_options.so lib/libloguru.a \
                       lib/librerun_sdk.a lib/libarrow.a \
                       lib/libonnxruntime.so \
                       lib/libtensorflow-lite.a lib/libXNNPACK.a \
                       lib/libbooster_robotics_sdk.a lib/libfastrtps.so \
                       include/rerun.hpp include/onnxruntime_cxx_api.h \
                       include/simde/arm/neon.h; do \
      test -e "${SYSROOT}/$f" || { echo "MISSING ${SYSROOT}/$f"; exit 1; }; done; \
    echo "hywk-sim-build sysroot OK"

WORKDIR /workspace
