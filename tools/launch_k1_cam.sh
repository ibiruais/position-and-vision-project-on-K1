#!/usr/bin/env bash
# Deploy & launch K1 live camera monitor over SSH, forwarding :8790 to localhost.
set -euo pipefail

K1_IP="${1:-192.168.20.243}"
TAG="${2:-$(date +%Y%m%d)_k1_batch1}"
TOPIC="${3:-/boostercamera/head/rgb}"
PORT="${K1_CAM_PORT:-8790}"

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

echo "[1/3] Uploading k1_cam_live_capture.py to booster@${K1_IP}..."
scp -o BatchMode=yes "${SCRIPT_DIR}/k1_cam_live_capture.py" "booster@${K1_IP}:~/k1_cam_live_capture.py"

echo "[2/3] Starting camera monitor on K1 (topic=${TOPIC}, tag=${TAG})..."
echo "      Open in browser: http://127.0.0.1:${PORT}"
echo "      Or run on PC   : python3 ${SCRIPT_DIR}/pc_k1_cam_viewer.py --url http://127.0.0.1:${PORT}"
echo "      Press Ctrl+C here to stop tunnel and remote capture."

ssh -tt -o BatchMode=yes -L "${PORT}:127.0.0.1:${PORT}" "booster@${K1_IP}" "
  source /opt/ros/humble/setup.bash
  source /opt/booster/BoosterRos2Interface/install/setup.bash 2>/dev/null || true
  source /opt/booster/BoosterFaceDetection/install/setup.bash 2>/dev/null || true
  source /home/booster/Workspace/robocup_demo/install/setup.bash 2>/dev/null || true
  python3 ~/k1_cam_live_capture.py --topic '${TOPIC}' --tag '${TAG}' --port '${PORT}'
"
