#!/usr/bin/env bash
# 一键起：租约 + 仿真容器 + 相机渲染 + 模型叠加 + 网页。
# 用法: bash /home/ibiruai/HYWK-K1-冠军代码/vision-train/scripts/start_live.sh
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
REPO_ROOT="$(cd "$ROOT/.." && pwd)"
VR_ID="${HYWK_VIRTUAL_ROBOT:-67qsi}"
WS="/home/ibiruai/.VirtualRobots/${VR_ID}/workspace"
CONTAINER="${HYWK_STUDIO_CONTAINER:-${VR_ID}-k1}"
LEASE="/home/ibiruai/.VirtualRobots/${VR_ID}/.simulator-owner/heartbeat"
URL=http://127.0.0.1:8781
RENDERER=/usr/share/booster-studio/resources/app/booster-native/statics/native-tools/x86_64-unknown-linux-gnu/booster-camera-renderer
MUJOCO=/usr/share/booster-studio/resources/app/booster-native/statics/native-tools/x86_64-unknown-linux-gnu/libmujoco.so.3.10.0

WITH_LOC=1
if [ "${1:-}" = "--no-loc" ]; then
  WITH_LOC=0
fi

mkdir -p "$WS"

# 1. 租约心跳（没有或过期才起，避免重复）
if [ ! -f "$LEASE" ] || [ $(( $(date +%s) - $(stat -c %Y "$LEASE") )) -gt 8 ]; then
  setsid bash -c 'while true; do date -Is > "$1"; sleep 4; done' _ "$LEASE" \
    >/dev/null 2>&1 < /dev/null &
  echo "[1/6] 租约心跳已启动"
else
  echo "[1/6] 租约心跳已在跑"
fi

# 2. 启动容器并取端口
if ! docker ps --format '{{.Names}}' | grep -qx "$CONTAINER"; then
  echo "[2/6] 启动容器 $CONTAINER"
  docker start "$CONTAINER" >/dev/null
else
  echo "[2/6] 容器已在跑"
fi

for _ in $(seq 1 30); do
  if docker port "$CONTAINER" 8788 >/dev/null 2>&1 \
     && docker port "$CONTAINER" 9876 >/dev/null 2>&1; then
    break
  fi
  sleep 1
done
PHYS=$(docker port "$CONTAINER" 8788 | awk -F: '{print $2}' | head -1)
CAM=$(docker port "$CONTAINER" 9876 | awk -F: '{print $2}' | head -1)
if [ -z "$PHYS" ] || [ -z "$CAM" ]; then
  echo "拿不到端口，容器没起来？" >&2
  exit 1
fi
echo "      physics=$PHYS camera=$CAM"
for _ in $(seq 1 30); do
  if docker exec "$CONTAINER" bash -lc "grep -q ':2254 ' /proc/net/tcp /proc/net/tcp6 2>/dev/null || python3 -c \"import socket; s=socket.create_connection(('127.0.0.1', 8788), 1); s.close()\"" >/dev/null 2>&1; then
    break
  fi
  sleep 1
done

# 3. 相机渲染（先杀旧的，避免端口占用）
pkill -f booster-camera-renderer 2>/dev/null || true
sleep 1
DISPLAY="${DISPLAY:-:0}" setsid "$RENDERER" \
  --physics-url "ws://127.0.0.1:$PHYS" \
  --camera-publish-url "ws://127.0.0.1:$CAM/publish" \
  --mujoco-library "$MUJOCO" \
  --model-cache-dir "$WS/.booster/native-render-models" \
  --fps 5 --allow-software-gl \
  >/tmp/hywk-renderer.log 2>&1 < /dev/null &
echo "[3/6] 渲染器已启动，等相机帧..."
sleep 6

# 4. 模型和脚本
cp "$ROOT/exports/s1_720v3_best.onnx" "$WS/" 2>/dev/null || true
cp "$ROOT/exports/s1_720v2_best.onnx" "$WS/" 2>/dev/null || true
cp "$ROOT/sim_bridge/live_overlay.py" "$WS/"
cp "$ROOT/sim_bridge/live_view.py" "$WS/"
cp "$ROOT/sim_bridge/teleop_file.py" "$WS/"
cp "$ROOT/sim_bridge/teleop_host.py" "$WS/"
cp -f "$REPO_ROOT/sim/studio_pose_bridge.py" "$WS/hywk_studio_pose_bridge.py"

# 5. onnxruntime 检查
if ! docker exec "$CONTAINER" bash -lc \
  'PYTHONPATH=/root/workspace/pylibs /usr/local/booster_robot/booster_robocup_sim/.venv/bin/python -c "import onnxruntime"' \
  >/dev/null 2>&1; then
  echo "容器里没有 onnxruntime，先跑 06 文档第 2 节安装：" >&2
  echo "  docker exec $CONTAINER bash -lc 'PIP_INDEX_URL=https://mirrors.aliyun.com/pypi/simple/ /usr/local/booster_robot/booster_robocup_sim/.venv/bin/python -m pip install --target /root/workspace/pylibs onnxruntime'" >&2
  exit 1
fi

# 6. 叠加进程
docker exec "$CONTAINER" bash -lc 'pkill -f live_overlay.py' 2>/dev/null || true
docker exec -d "$CONTAINER" bash -lc '
  source /opt/ros/humble/setup.bash
  source /opt/booster/BoosterRos2/install/setup.bash
  export PYTHONPATH=/opt/booster/python3/site-packages:/root/workspace/pylibs:$PYTHONPATH
  /usr/local/booster_robot/booster_robocup_sim/.venv/bin/python -u \
    /root/workspace/live_overlay.py > /root/workspace/live_overlay.log 2>&1'
echo "[4/6] 模型叠加已启动"

# 4.1 遥控服务和位姿桥接（让 teleop_host.py 的按键能生效）
docker exec "$CONTAINER" bash -lc 'pkill -f teleop_file.py' 2>/dev/null || true
docker exec -d "$CONTAINER" bash -lc '
  source /opt/ros/humble/setup.bash
  source /opt/booster/BoosterRos2/install/setup.bash
  export PYTHONPATH=/opt/booster/python3/site-packages:$PYTHONPATH
  python3 -u /root/workspace/teleop_file.py > /root/workspace/teleop.log 2>&1'
docker exec "$CONTAINER" bash -lc 'pkill -f hywk_studio_pose_bridge.py' 2>/dev/null || true
docker exec -d "$CONTAINER" /usr/local/booster_robot/booster_robocup_sim/.venv/bin/python -u /root/workspace/hywk_studio_pose_bridge.py /root/workspace/hywk-studio-pose.txt ws://127.0.0.1:8788
echo "      遥控与真值位姿服务已启动"

# 4.2 伴随定位（只跑视觉定位与球跟踪，不抢遥控运动控制；传 --no-loc 可关闭）
if [ "$WITH_LOC" -eq 1 ] && [ -x "$REPO_ROOT/sim/Firmware-Salvador/build-studio-sim/install/bin/fw_salvador" ]; then
  mkdir -p "$WS/hywk/logs"
  rm -f "$WS/hywk/logs/live_trace.jsonl"
  HYWK_VIRTUAL_ROBOT="$VR_ID" HYWK_STUDIO_CONTAINER="$CONTAINER" \
  HYWK_NO_MOTION=1 HYWK_TRACE=/root/workspace/hywk/logs/live_trace.jsonl \
    bash "$REPO_ROOT/sim/run_studio_sim.sh" --firmware-only >/tmp/hywk-live-loc.log 2>&1
  echo "      实时定位固件已启动 (HYWK_NO_MOTION=1 -> live_trace.jsonl)"
else
  echo "      未启动实时定位固件（传入了 --no-loc 或未找到 fw_salvador）"
fi

# 7. 网页
pkill -f live_view.py 2>/dev/null || true
HYWK_VIRTUAL_ROBOT="$VR_ID" setsid python3 "$ROOT/sim_bridge/live_view.py" >/tmp/hywk-live-view.log 2>&1 < /dev/null &
echo "[5/6] 网页已启动"

for _ in $(seq 1 20); do
  if curl --noproxy '*' -fsS "$URL/" >/dev/null 2>&1; then
    break
  fi
  sleep 1
done

if curl --noproxy '*' -fsS "$URL/" >/dev/null 2>&1; then
  echo "[6/6] 打开: $URL"
  command -v xdg-open >/dev/null 2>&1 && xdg-open "$URL" >/dev/null 2>&1 || true
else
  echo "网页没起来，看 /tmp/hywk-live-view.log" >&2
  exit 1
fi

echo
echo "遥控（另开终端，在 Studio 终端里也行）："
echo "  python3 $ROOT/sim_bridge/teleop_host.py"
