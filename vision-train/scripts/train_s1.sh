#!/usr/bin/env bash
# S1：只用仿真数据训练，yolov8s + COCO 预训练，640。
# 在 hywk-train 容器里跑（挂载 /home/ibiruai，带 /dev/nvidia* 和 host libcuda）。
set -euo pipefail

ROOT=/home/ibiruai/HYWK-K1-冠军代码/vision-train
cd "$ROOT"

DATA=${DATA:-data/sim_v1/data.yaml}
MODEL=${MODEL:-work/yolov8s.pt}
EPOCHS=${EPOCHS:-50}
BATCH=${BATCH:-8}
WORKERS=${WORKERS:-4}
NAME=${NAME:-s1_sim_v1}
DEVICE=${DEVICE:-0}

exec /home/ibiruai/venvs/hywk-yolo-gpu/bin/yolo detect train \
  data="$DATA" model="$MODEL" imgsz=640 epochs="$EPOCHS" batch="$BATCH" \
  device="$DEVICE" workers="$WORKERS" project=runs name="$NAME" \
  exist_ok=True plots=False
