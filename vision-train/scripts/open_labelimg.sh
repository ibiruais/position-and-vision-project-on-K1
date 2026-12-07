#!/usr/bin/env bash
# 在桌面终端里运行，打开一个仿真批次的 labelImg，直接改 YOLO 标签。
# 用法: ./open_labelimg.sh [批次名]
set -euo pipefail
ROOT=/home/ibiruai/HYWK-K1-冠军代码/vision-train
BATCH=${1:-20261111_ball6000a}
IMAGES="$ROOT/data/sim/$BATCH/images"
LABELS="$ROOT/data/sim/$BATCH/labels"
CLASSES="$LABELS/classes.txt"
if [ ! -d "$IMAGES" ]; then
  echo "没有批次 $BATCH，可选："
  ls "$ROOT/data/sim"
  exit 1
fi
exec /home/ibiruai/venvs/labelimg2/bin/labelImg "$IMAGES" "$CLASSES" "$LABELS"
