#!/usr/bin/env bash
# Configure and build the x86 simulation firmware inside hywk-sim-build.
#
#   sim/tools/build_in_container.sh [build-dir]
#
# The repository is mounted at /workspace; build artefacts stay in the working
# tree (sim/Firmware-Salvador/<build-dir>).
set -euo pipefail

REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
BUILD_DIR="${1:-build-studio-sim}"
IMAGE="${HYWK_BUILD_IMAGE:-hywk-sim-build:latest}"

if ! docker image inspect "${IMAGE}" >/dev/null 2>&1; then
  echo "image ${IMAGE} not found; build it first:"
  echo "  docker build -f sim/Firmware-Salvador/toolchains/StudioSim.Dockerfile -t ${IMAGE} tools/sim-src"
  exit 1
fi

docker run --rm \
  -v "${REPO_ROOT}:/workspace" \
  -w /workspace/sim/Firmware-Salvador \
  "${IMAGE}" \
  bash -lc "
    set -e
    cmake -S . -B '${BUILD_DIR}' \
      -DSIMULATION_MODE=ON \
      -DROBOT_MODEL=k1 \
      -DCAMERA_MODEL=studio_sim \
      -DDETECTOR_BACKEND=ort \
      -DCMAKE_BUILD_TYPE=RelWithDebInfo
    cmake --build '${BUILD_DIR}' -j8
  "
