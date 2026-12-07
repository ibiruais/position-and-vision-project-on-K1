# Native x86_64 build profile for the Booster Studio simulation.
#
# The original file described the aarch64 cross toolchain that shipped in the
# team's private build image (/l4t/targetfs, aarch64 gcc).  The simulation
# build runs natively on x86_64 inside the `hywk-sim-build` image, so the
# cross-compilation settings are replaced by a plain native profile that points
# CMake at /opt/hywk-sysroot (Boost, loguru, rerun, ONNX Runtime, TFLite,
# Booster SDK and SIMDe).

set(CMAKE_SYSTEM_NAME Linux)
set(CMAKE_SYSTEM_PROCESSOR x86_64)

set(HYWK_SYSROOT "/opt/hywk-sysroot" CACHE PATH "Firmware dependency sysroot")

set(CMAKE_C_COMPILER /usr/bin/gcc)
set(CMAKE_CXX_COMPILER /usr/bin/g++)
set(CMAKE_ASM_COMPILER /usr/bin/gcc)

set(CMAKE_MAKE_PROGRAM "/usr/bin/make" CACHE FILEPATH "Path to the make program" FORCE)
set(GIT_EXECUTABLE "/usr/bin/git" CACHE FILEPATH "Path to the git program" FORCE)
set(PKG_CONFIG_EXECUTABLE "/usr/bin/pkg-config" CACHE FILEPATH "Path to the pkg-config program" FORCE)

# Because CMAKE_SYSTEM_NAME is set in a toolchain file, CMake does not detect
# the Debian multiarch triplet; without it system package configs such as
# /usr/lib/x86_64-linux-gnu/cmake/opencv4 are not searched.
set(CMAKE_LIBRARY_ARCHITECTURE "x86_64-linux-gnu" CACHE STRING "" FORCE)

# Everything the firmware needs lives in the sysroot (include/ and lib/).
set(CMAKE_PREFIX_PATH ${HYWK_SYSROOT} CACHE STRING "" FORCE)
set(CMAKE_INCLUDE_PATH ${HYWK_SYSROOT}/include)
set(CMAKE_LIBRARY_PATH ${HYWK_SYSROOT}/lib /usr/lib/x86_64-linux-gnu)

include_directories(
    ${HYWK_SYSROOT}/include
    ${HYWK_SYSROOT}/include/tflite
    ${HYWK_SYSROOT}/include/tensorflow
    ${HYWK_SYSROOT}/include/tensorflow/lite
)
link_directories(${HYWK_SYSROOT}/lib)

# RPATH handling: the binary finds the shared libraries it was linked against
# (libonnxruntime.so, fastrtps, ...) through the install RPATH plus the runtime
# LD_LIBRARY_PATH used by run_studio_sim.sh.
set(CMAKE_SKIP_BUILD_RPATH TRUE CACHE BOOL "Skip RPATH for build tree" FORCE)
set(CMAKE_BUILD_WITH_INSTALL_RPATH TRUE CACHE BOOL "Build with install RPATH" FORCE)
set(CMAKE_INSTALL_RPATH "\$ORIGIN/../lib:${HYWK_SYSROOT}/lib" CACHE STRING "Installation RPATH" FORCE)

# Native build: no cross-compilation try_compile quirks.
set(CMAKE_TRY_COMPILE_TARGET_TYPE STATIC_LIBRARY)
