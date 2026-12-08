#!/usr/bin/env bash
# Start the full Booster Studio simulation chain for fw_salvador.
#
# Order (docs/07 section 6):
#   0. stop hywk-train if it is running, check free memory
#   1. heartbeat file for the Studio container lease
#   2. docker start 67qsi-k1, wait for booster-physics
#   3. host booster-camera-renderer at 5 fps (1280x720)
#   4. camera shm bridge inside the container
#   5. fw_salvador inside the container
#
# Usage:
#   sim/run_studio_sim.sh            # full chain
#   sim/run_studio_sim.sh --check    # only check prerequisites
#   sim/run_studio_sim.sh --firmware-only
#
# Logs land in ~/.VirtualRobots/67qsi/workspace/hywk/logs/.
set -euo pipefail

REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
VR_ID="${HYWK_VIRTUAL_ROBOT:-}"
if [ -n "$VR_ID" ]; then
  CONTAINER="${HYWK_STUDIO_CONTAINER:-${VR_ID}-k1}"
else
  CONTAINER="${HYWK_STUDIO_CONTAINER:-67qsi-k1}"
  VR_ID="${CONTAINER%-k1}"
fi
WS_HOST="$HOME/.VirtualRobots/${VR_ID}/workspace/hywk"
WS_CT="/root/workspace/hywk"
LEASE="$HOME/.VirtualRobots/${VR_ID}/.simulator-owner/heartbeat"
FPS="${HYWK_RENDER_FPS:-5}"
RENDERER="/usr/share/booster-studio/resources/app/booster-native/statics/native-tools/x86_64-unknown-linux-gnu/booster-camera-renderer"
MUJOCO="/usr/share/booster-studio/resources/app/booster-native/statics/native-tools/x86_64-unknown-linux-gnu/libmujoco.so.3.10.0"
BUILD_DIR="${HYWK_BUILD_DIR:-$REPO_ROOT/sim/Firmware-Salvador/build-studio-sim}"
FIRMWARE="$BUILD_DIR/install/bin/fw_salvador"
MODEL="${HYWK_MODEL_SRC:-$REPO_ROOT/vision-train/exports/s1_720v3_best.onnx}"
MODEL_BASENAME="$(basename "$MODEL")"
TFLITE_DIR="$REPO_ROOT/sim/Firmware-Salvador/deploy/tflite"
TACTICS_DIR="$REPO_ROOT/sim/Firmware-Salvador/deploy/tactics"
FIELD_CONFIG_SRC="${HYWK_FIELD_CONFIG_SRC:-$REPO_ROOT/sim/Firmware-Salvador/deploy/field_config.json}"
BRIDGE="$REPO_ROOT/sim/sim_bridge/hywk_cam_shm_bridge.py"
BUILD_IMAGE="${HYWK_BUILD_IMAGE:-hywk-sim-build:latest}"

MODE="full"
case "${1:-}" in
  --check) MODE="check" ;;
  --firmware-only) MODE="firmware" ;;
  --stop)
    docker stop "$CONTAINER" >/dev/null 2>&1 || true
    pkill -f "$LEASE" >/dev/null 2>&1 || true
    pkill -f booster-camera-renderer >/dev/null 2>&1 || true
    echo "stopped"
    exit 0
    ;;
  "") ;;
  *) echo "unknown argument: $1" >&2; exit 2 ;;
esac

log() { printf '\033[1;34m[hywk]\033[0m %s\n' "$*"; }
die() { printf '\033[1;31m[hywk] %s\033[0m\n' "$*" >&2; exit 1; }

check_memory() {
  local avail_mb
  avail_mb=$(awk '/MemAvailable/ {print int($2/1024)}' /proc/meminfo)
  log "available memory: ${avail_mb} MB"
  [ "$avail_mb" -ge 3000 ] || die "less than 3 GB available; stop the camera renderer or training first"
}

check_prereqs() {
  [ -x "$FIRMWARE" ] || die "missing $FIRMWARE (run sim/tools/build_in_container.sh)"
  [ -f "$MODEL" ] || die "missing $MODEL"
  [ -f "$RENDERER" ] || die "missing $RENDERER"
  [ -f "$BRIDGE" ] || die "missing $BRIDGE"
  docker image inspect "$BUILD_IMAGE" >/dev/null 2>&1 || die "missing image $BUILD_IMAGE"
  docker inspect "$CONTAINER" >/dev/null 2>&1 || die "container $CONTAINER does not exist; open it once in Booster Studio"
  log "prerequisites OK"
}

start_lease() {
  if pgrep -f "$LEASE" >/dev/null 2>&1; then
    log "lease heartbeat already running"
  else
    mkdir -p "$(dirname "$LEASE")"
    setsid nohup bash -c "while true; do date -Is > \"$LEASE\"; sleep 4; done" \
      >/tmp/hywk-studio-lease.log 2>&1 </dev/null &
    log "lease heartbeat started (pid $!)"
  fi
}

start_container() {
  log "starting container $CONTAINER"
  docker start "$CONTAINER" >/dev/null
  for _ in $(seq 1 60); do
    if docker exec "$CONTAINER" pgrep -f booster-physics >/dev/null 2>&1; then
      log "booster-physics is up"
      sleep 2
      return 0
    fi
    sleep 1
  done
  die "booster-physics did not start within 60 s (docker logs $CONTAINER)"
}

check_camera_resolution() {
  # The builtin asset can be restored by Studio on restart; PreProcess exits(1)
  # on anything but 1280 wide. Prefer HYWK_ROBOT_ASSET, or resolve from the
  # container's /root/.env SCENE_KEY (works whether the container is up or down).
  local asset_path="${HYWK_ROBOT_ASSET:-}"
  if [ -z "$asset_path" ]; then
    local scene_key=""
    local tmp_env
    tmp_env=$(mktemp)
    if docker cp "$CONTAINER:/root/.env" "$tmp_env" >/dev/null 2>&1; then
      scene_key=$(sed -n 's/^SCENE_KEY=//p' "$tmp_env" | tail -1 | tr -d '\r')
    fi
    rm -f "$tmp_env"
    if [ "$scene_key" = "football_pitch_K1_720" ]; then
      asset_path="$HOME/.config/Booster Studio/simulator-library/assets/robot_k1_720.basset"
    else
      asset_path="$HOME/.config/Booster Studio/simulator-library/assets/robot_k1.basset"
    fi
  fi

  local res
  res=$(python3 - "$asset_path" <<'PY'
import io, re, sys, zipfile
path = sys.argv[1]
try:
    with zipfile.ZipFile(path) as outer:
        names = [n for n in outer.namelist() if n.endswith('.mjspec.zip') or n.endswith('.zip')]
        for name in names:
            with zipfile.ZipFile(io.BytesIO(outer.read(name))) as inner:
                if 'K1.xml' in inner.namelist():
                    text = inner.read('K1.xml').decode('utf-8', 'ignore')
                    m = re.search(r'resolution="(\d+ \d+)"', text)
                    if m:
                        print(m.group(1))
                        sys.exit(0)
except Exception as exc:  # noqa: BLE001
    print(f'error: {exc}')
    sys.exit(1)
print('unknown')
PY
)
  log "$(basename "$asset_path") camera resolution: $res"
  if [ "$res" != "1280 720" ]; then
    die "camera is '$res', expected '1280 720'; run vision-train/scripts/patch_robot_camera.py or switch SCENE_KEY=football_pitch_K1_720"
  fi
}

port_of() {
  docker port "$CONTAINER" "$1" 2>/dev/null | head -1 | sed 's/.*://'
}

start_renderer() {
  local phys cam
  phys=$(port_of 8788)
  cam=$(port_of 9876)
  [ -n "$phys" ] || die "container has no port mapping for 8788"
  [ -n "$cam" ] || die "container has no port mapping for 9876"
  if pgrep -f booster-camera-renderer >/dev/null 2>&1; then
    log "camera renderer already running"
    return 0
  fi
  log "starting camera renderer: physics=$phys camera=$cam fps=$FPS"
  setsid nohup env DISPLAY="${DISPLAY:-:0}" "$RENDERER" \
    --physics-url "ws://127.0.0.1:${phys}" \
    --camera-publish-url "ws://127.0.0.1:${cam}/publish" \
    --mujoco-library "$MUJOCO" \
    --model-cache-dir "$HOME/.VirtualRobots/${VR_ID}/workspace/.booster/native-render-models" \
    --fps "$FPS" --allow-software-gl \
    >"$WS_HOST/logs/renderer.log" 2>&1 </dev/null &
  log "renderer pid $!"
  sleep 3
}

prepare_workspace() {
  mkdir -p "$WS_HOST"/{bin,lib,models,tflite,tactics,deploy,logs}
  cp -f "$FIRMWARE" "$WS_HOST/bin/fw_salvador"
  cp -f "$BUILD_DIR"/install/lib/*.so "$WS_HOST/lib/" 2>/dev/null || true
  cp -f "$MODEL" "$WS_HOST/models/$MODEL_BASENAME"
  cp -f "$TFLITE_DIR"/*.tflite "$WS_HOST/tflite/" 2>/dev/null || true
  cp -f "$TACTICS_DIR"/*.conf "$WS_HOST/tactics/" 2>/dev/null || true
  if [ -f "$FIELD_CONFIG_SRC" ]; then
    cp -f "$FIELD_CONFIG_SRC" "$WS_HOST/deploy/field_config.json"
  fi
  cp -f "$BRIDGE" "$WS_HOST/hywk_cam_shm_bridge.py"
  cp -f "$REPO_ROOT/sim/tools/record_truth.py" "$WS_HOST/record_truth.py"
  cp -f "$REPO_ROOT/sim/studio_pose_bridge.py" "$(dirname "$WS_HOST")/hywk_studio_pose_bridge.py"
  echo 1 > "$WS_HOST/jerseynumber.txt"

  # Runtime shared libraries that the Studio container does not ship:
  # ONNX Runtime and Boost 1.89 (OpenCV 4.5 / FastDDS come from the container).
  docker run --rm -v "$WS_HOST/lib:/out" "$BUILD_IMAGE" bash -lc '
    cp -a /opt/hywk-sysroot/lib/libonnxruntime.so* /out/
    cp -a /opt/hywk-sysroot/lib/libboost_program_options.so* /out/
    cp -a /opt/hywk-sysroot/lib/libboost_filesystem.so* /out/
    cp -a /opt/hywk-sysroot/lib/libboost_serialization.so* /out/ 2>/dev/null || true
  '
  log "workspace prepared: $WS_HOST"
}

start_bridge() {
  docker exec "$CONTAINER" bash -lc "pkill -f hywk_cam_shm_bridge.py || true" >/dev/null 2>&1 || true
  docker exec -d "$CONTAINER" bash -lc "
    cd $WS_CT
    source /opt/ros/humble/setup.bash
    export PYTHONPATH=/opt/booster/python3/site-packages:\${PYTHONPATH}
    exec python3 -u hywk_cam_shm_bridge.py --log-every 5 > logs/bridge.log 2>&1
  "
  if ! docker exec "$CONTAINER" pgrep -f '[h]ywk_studio_pose_bridge.py' >/dev/null 2>&1; then
    docker exec -d "$CONTAINER" bash -lc "exec /usr/local/booster_robot/booster_robocup_sim/.venv/bin/python -u /root/workspace/hywk_studio_pose_bridge.py /root/workspace/hywk-studio-pose.txt ws://127.0.0.1:8788 > $WS_CT/logs/pose_bridge.log 2>&1"
  fi
  log "camera shm bridge started"
}

start_firmware() {
  docker exec "$CONTAINER" bash -lc "pkill -f fw_salvador || true" >/dev/null 2>&1 || true
  docker exec -d "$CONTAINER" bash -lc "
    cd $WS_CT
    export LD_LIBRARY_PATH=$WS_CT/lib:/opt/ros/humble/lib:/opt/booster/python3/site-packages/lib:\${LD_LIBRARY_PATH}
    export NAO_TFLITE_PATH=$WS_CT/tflite
    export HYWK_DET_MODEL=$WS_CT/models/$MODEL_BASENAME
    export HYWK_JERSEY=1
    export HYWK_LOG_DIR=$WS_CT/logs
    export HYWK_RERUN_ONLINE=${HYWK_RERUN_ONLINE:-0}
    export HYWK_TRACE=${HYWK_TRACE:-$WS_CT/logs/trace.jsonl}
    ${HYWK_DEBUG_LOC:+export HYWK_DEBUG_LOC=$HYWK_DEBUG_LOC}
    ${HYWK_DEBUG_PLANE:+export HYWK_DEBUG_PLANE=$HYWK_DEBUG_PLANE}
    ${HYWK_FORCE_KINEMATIC_PLANE:+export HYWK_FORCE_KINEMATIC_PLANE=$HYWK_FORCE_KINEMATIC_PLANE}
    ${HYWK_OWN_HALF:+export HYWK_OWN_HALF=$HYWK_OWN_HALF}
    ${HYWK_FIELD_CONFIG:+export HYWK_FIELD_CONFIG=$HYWK_FIELD_CONFIG}
    ${HYWK_USE_SDK_ODOM:+export HYWK_USE_SDK_ODOM=$HYWK_USE_SDK_ODOM}
    ${HYWK_NO_MOTION:+export HYWK_NO_MOTION=$HYWK_NO_MOTION}
    ./bin/fw_salvador --team 44 --player 1 --strategy robocup > logs/fw.log 2>&1
  "
  log "fw_salvador started (logs/fw.log)"
}

case "$MODE" in
  check)
    check_memory
    check_prereqs
    check_camera_resolution
    ;;
  firmware)
    prepare_workspace
    start_bridge
    sleep 2
    start_firmware
    ;;
  full)
    check_memory
    check_prereqs
    if pgrep -x "yolo" >/dev/null 2>&1 || docker ps --format '{{.Names}}' | grep -q '^hywk-train$'; then
      log "WARNING: hywk-train is running; docs/07 says training and simulation do not overlap"
    fi
    start_lease
    start_container
    check_camera_resolution
    start_renderer
    prepare_workspace
    start_bridge
    sleep 2
    start_firmware
    log "chain started; follow with:"
    log "  tail -f $WS_HOST/logs/fw.log"
    log "  tail -f $WS_HOST/logs/bridge.log"
    ;;
esac
