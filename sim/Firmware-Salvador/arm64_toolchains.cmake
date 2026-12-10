# ARM64 (aarch64 / Jetson Orin) cross-compilation toolchain for Booster K1.
#
# Designed to run inside the `hywk-arm64-build` Docker image, where:
#   - Cross compilers live in /usr/bin/aarch64-linux-gnu-{gcc,g++}-11
#   - Ubuntu Jammy :arm64 sysroot libraries (OpenCV, Eigen, libusb, libudev)
#     live in /usr/lib/aarch64-linux-gnu and /usr/include/opencv4
#   - CUDA 12.6 cross target + TensorRT 10.3 cross headers/libs live in
#     /usr/local/cuda-12.6/targets/aarch64-linux and /usr/{include,lib}/aarch64-linux-gnu
#   - Prebuilt firmware dependencies (Boost 1.89, loguru, TFLite 2.10, Arrow 18,
#     Rerun 0.23.3, Booster SDK, librealsense2, ZED SDK) live in /l4t/targetfs/usr

set(CMAKE_SYSTEM_NAME Linux)
set(CMAKE_SYSTEM_PROCESSOR aarch64)

set(TARGET_FS "/l4t/targetfs" CACHE PATH "ARM64 firmware dependency sysroot")

set(CMAKE_C_COMPILER /usr/bin/aarch64-linux-gnu-gcc-11)
set(CMAKE_CXX_COMPILER /usr/bin/aarch64-linux-gnu-g++-11)
set(CMAKE_ASM_COMPILER /usr/bin/aarch64-linux-gnu-gcc-11)
set(CMAKE_AR /usr/bin/aarch64-linux-gnu-ar CACHE FILEPATH "" FORCE)
set(CMAKE_RANLIB /usr/bin/aarch64-linux-gnu-ranlib CACHE FILEPATH "" FORCE)
set(CMAKE_STRIP /usr/bin/aarch64-linux-gnu-strip CACHE FILEPATH "" FORCE)

set(CMAKE_CUDA_COMPILER /usr/local/cuda-12.6/bin/nvcc)
set(CMAKE_CUDA_HOST_COMPILER /usr/bin/aarch64-linux-gnu-g++-11)
set(CMAKE_CUDA_ARCHITECTURES 87 CACHE STRING "Jetson Orin SM architecture" FORCE)

set(CMAKE_MAKE_PROGRAM "/usr/bin/make" CACHE FILEPATH "Path to the make program" FORCE)
set(GIT_EXECUTABLE "/usr/bin/git" CACHE FILEPATH "Path to the git program" FORCE)
set(PKG_CONFIG_EXECUTABLE "/usr/bin/aarch64-linux-gnu-pkg-config" CACHE FILEPATH "Path to pkg-config" FORCE)

# Required when CMAKE_SYSTEM_NAME is set in a toolchain file so CMake finds
# Debian/Ubuntu multiarch configs (e.g. /usr/lib/aarch64-linux-gnu/cmake/opencv4).
set(CMAKE_LIBRARY_ARCHITECTURE "aarch64-linux-gnu" CACHE STRING "" FORCE)

set(CUDAToolkit_ROOT "/usr/local/cuda-12.6/targets/aarch64-linux" CACHE PATH "" FORCE)
set(CMAKE_CUDA_TOOLKIT_INCLUDE_DIRECTORIES "/usr/local/cuda-12.6/targets/aarch64-linux/include")

set(CMAKE_PREFIX_PATH ${TARGET_FS}/usr CACHE STRING "" FORCE)
set(CMAKE_INCLUDE_PATH
    ${TARGET_FS}/usr/include
    ${TARGET_FS}/usr/include/aarch64-linux-gnu
    /usr/include/aarch64-linux-gnu
    /usr/local/cuda-12.6/targets/aarch64-linux/include
)
set(CMAKE_LIBRARY_PATH
    ${TARGET_FS}/usr/lib
    ${TARGET_FS}/usr/lib/aarch64-linux-gnu
    /usr/lib/aarch64-linux-gnu
    /usr/local/cuda-12.6/targets/aarch64-linux/lib
    /usr/local/cuda-12.6/targets/aarch64-linux/lib/stubs
)

set(CMAKE_FIND_ROOT_PATH
    ${TARGET_FS}
    /usr/aarch64-linux-gnu
    /usr/lib/aarch64-linux-gnu
    /usr/local/cuda-12.6/targets/aarch64-linux
)
set(CMAKE_FIND_ROOT_PATH_MODE_PROGRAM NEVER)
set(CMAKE_FIND_ROOT_PATH_MODE_LIBRARY BOTH)
set(CMAKE_FIND_ROOT_PATH_MODE_INCLUDE BOTH)
set(CMAKE_FIND_ROOT_PATH_MODE_PACKAGE BOTH)

include_directories(
    ${TARGET_FS}/usr/include
    ${TARGET_FS}/usr/include/aarch64-linux-gnu
    ${TARGET_FS}/usr/include/tensorflow
    ${TARGET_FS}/usr/include/tensorflow/lite
)
link_directories(
    ${TARGET_FS}/usr/lib
    ${TARGET_FS}/usr/lib/aarch64-linux-gnu
    /usr/lib/aarch64-linux-gnu
)

# Help GNU ld resolve transitive DT_NEEDED shared libraries during cross-linking,
# and allow Tegra runtime-only libs referenced by prebuilt L4T/ZED SDK .so files.
set(_rpath_link_dirs
    "${TARGET_FS}/usr/lib:${TARGET_FS}/usr/lib/aarch64-linux-gnu:${TARGET_FS}/usr/lib/aarch64-linux-gnu/nvidia:/usr/lib/aarch64-linux-gnu:/usr/local/cuda-12.6/targets/aarch64-linux/lib:/usr/local/cuda-12.6/targets/aarch64-linux/lib/stubs"
)
set(CMAKE_EXE_LINKER_FLAGS_INIT "-Wl,--no-as-needed -Wl,-rpath-link,${_rpath_link_dirs} -Wl,--allow-shlib-undefined")
set(CMAKE_SHARED_LINKER_FLAGS_INIT "-Wl,--no-as-needed -Wl,-rpath-link,${_rpath_link_dirs} -Wl,--allow-shlib-undefined")

# RPATH handling on the K1 robot: look next to binary in ../lib and system dirs.
set(CMAKE_SKIP_BUILD_RPATH TRUE CACHE BOOL "Skip RPATH for build tree" FORCE)
set(CMAKE_BUILD_WITH_INSTALL_RPATH TRUE CACHE BOOL "Build with install RPATH" FORCE)
set(CMAKE_INSTALL_RPATH "\$ORIGIN/../lib:${TARGET_FS}/usr/lib" CACHE STRING "Installation RPATH" FORCE)

# Cross-compile try_compile as static libraries so no target execution is needed.
set(CMAKE_TRY_COMPILE_TARGET_TYPE STATIC_LIBRARY)
