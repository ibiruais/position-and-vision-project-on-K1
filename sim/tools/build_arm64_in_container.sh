#!/usr/bin/env bash
# Cross-compile real-robot ARM64 (aarch64 / Jetson Orin) firmware for Booster K1
# inside hywk-arm64-build.
#
# Usage:
#   sim/tools/build_arm64_in_container.sh [camera-model] [build-dir] [build-type]
#
# Defaults:
#   camera-model : zed2 (supported: zed2, realsense, booster_camera)
#   build-dir    : build-k1-arm64-<camera-model>
#   build-type   : RelWithDebInfo
#
# Output stays under sim/Firmware-Salvador/<build-dir>/.
set -euo pipefail

REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
CAMERA_MODEL="${1:-zed2}"
BUILD_DIR="${2:-build-k1-arm64-${CAMERA_MODEL}}"
BUILD_TYPE="${3:-RelWithDebInfo}"
IMAGE="${HYWK_ARM64_BUILD_IMAGE:-hywk-arm64-build:latest}"
JOBS="${JOBS:-6}"

case "${CAMERA_MODEL}" in
  zed2|realsense|booster_camera) ;;
  *)
    echo "Unsupported CAMERA_MODEL='${CAMERA_MODEL}'. Use 'zed2', 'realsense', or 'booster_camera'." >&2
    exit 1
    ;;
esac

if ! docker image inspect "${IMAGE}" >/dev/null 2>&1; then
  echo "image ${IMAGE} not found; build it first:" >&2
  echo "  docker build -m 8g -f sim/Firmware-Salvador/toolchains/Arm64Cross.Dockerfile -t ${IMAGE} tools/sim-src" >&2
  exit 1
fi

docker run --rm \
  -v "${REPO_ROOT}:/workspace" \
  -w /workspace/sim/Firmware-Salvador \
  "${IMAGE}" \
  bash -lc "
    set -euo pipefail
    cmake -S . -B '${BUILD_DIR}' \
      -DCMAKE_TOOLCHAIN_FILE=/workspace/sim/Firmware-Salvador/arm64_toolchains.cmake \
      -DSIMULATION_MODE=OFF \
      -DROBOT_MODEL=k1 \
      -DCAMERA_MODEL='${CAMERA_MODEL}' \
      -DDETECTOR_BACKEND=trt \
      -DCMAKE_BUILD_TYPE='${BUILD_TYPE}' \
      -DCMAKE_INSTALL_PREFIX='/workspace/sim/Firmware-Salvador/${BUILD_DIR}/install'
    cmake --build '${BUILD_DIR}' -j'${JOBS}'
    cmake --install '${BUILD_DIR}'
    if [ -f '${BUILD_DIR}/install/bin/fw_salvador' ]; then
      file '${BUILD_DIR}/install/bin/fw_salvador'
    elif [ -f '${BUILD_DIR}/fw_salvador' ]; then
      file '${BUILD_DIR}/fw_salvador'
    fi
  "
