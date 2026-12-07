# 07 · 除了采图、训练、改相机，还做了哪些必需的工作

这些不是“顺手”，缺了任何一项都会让数据/模型不可信或不可复现。

## 1. 租约心跳和端口发现

仿真容器靠 `.simulator-owner/heartbeat` 续租，12 秒不写就退出。每次启动前要起心跳：

```bash
LEASE=/home/ibiruai/.VirtualRobots/67qsi/.simulator-owner/heartbeat
mkdir -p "$(dirname "$LEASE")"
while true; do date -Is > "$LEASE"; sleep 4; done
```

容器每次重启端口会变，不能写死：

```bash
docker port 67qsi-k1 8788
docker port 67qsi-k1 9876
```

`booster-camera-renderer`、`live_overlay.py`、策略桥接都用这两个端口。

## 2. 标签质量统计

每次采完先跑直方图和合法性检查：

```bash
cd /home/ibiruai/HYWK-K1-冠军代码/vision-train
python3 scripts/dataset_stats.py data/sim/20261118_720p_pos_gated \
  --json work/pos_gated_stats.json
```

检查项：images / labels 数、空标签、缺图、越界框、`<3×3 px` 框、每类框数。

## 3. 标注浏览器

不装 GUI 也能逐张看 GT 框：

```bash
python3 scripts/label_viewer.py --port 8770
```

浏览器打开 `http://127.0.0.1:8770`，可按批次、类别过滤，支持上一张/下一张。

## 4. 按尺寸分桶评估

用来回答“远处小目标是不是噪声”：

```bash
docker exec hywk-train bash -lc '
  ulimit -n 65536
  export PYTORCH_CUDA_ALLOC_CONF=expandable_segments:True
  cd /home/ibiruai/HYWK-K1-冠军代码/vision-train
  /home/ibiruai/venvs/hywk-yolo-gpu/bin/python scripts/size_bucket_eval.py \
    --model runs/s1_sim_v1/weights/best.pt \
    --data data/sim_v1/data.yaml --split val'
```

输出按 `<4 / 4–8 / 8–16 / 16–32 / >32 px` 的召回和精度。结论：4–8 px 召回 0.24–0.34、精度 0.46；但过滤小框重训后，在干净子集上没有真实提升。

## 5. 贴顶黑边验证集

固件输入是 640×400 贴顶、下面补黑，和 Ultralytics 默认居中 letterbox 不同。单独生成一份验证集：

```bash
python3 scripts/make_padded_val.py \
  --src data/sim_720p_v2/val.txt \
  --out data/sim_720p_v2_padded
```

标签只把 y/h 乘 `400/640`，x/w 不变。用来评估“部署几何”下的掉点。

## 6. 固件前后处理等价实现

`scripts/firmware_equiv.py` 逐行移植 `trt_6.2/impl.cpp`：

- PreProcess：1280×800 的 2×2 平均（`>>2`）、640×400 贴顶、BGR；
- Booster 相机 544×448 裁 48 行、左右补 48；
- PostProcess：`(4+9)×8400`、0.2 过滤、球/非球分开 NMS(0.25/0.4)、3×3 最小框、`int()` 截断。

自检：

```bash
cd /home/ibiruai/HYWK-K1-冠军代码/vision-train/scripts
/home/ibiruai/venvs/hywk-yolo/bin/python test_firmware_equiv.py
# firmware_equiv self-test: OK
```

对 ONNX 跑一张图：

```bash
cd /home/ibiruai/HYWK-K1-冠军代码/vision-train
/home/ibiruai/venvs/hywk-yolo/bin/python scripts/firmware_equiv.py \
  --onnx exports/s1_720v2_best.onnx \
  --image data/sim/20261118_720p_pos_gated/images/frame_000003.jpg \
  --mode sim
```

## 7. 导出形状合同检查

不训练，只验证 `nc=9` 的 YOLOv8 原始头：

```bash
/home/ibiruai/venvs/hywk-yolo/bin/yolo export \
  model=work/yolov8n_nc9.yaml format=onnx \
  imgsz=640 opset=17 simplify=False
```

确认 `input [1,3,640,640] -> output [1,13,8400]`。文件 `exports/contract_check_yolov8n_nc9_untrained.onnx` 只是形状对照，不是可用模型。

## 8. 官方 demo 基线对比

把 `k1-robocupdemo/src/vision/model/sim_data_det_0126.onnx` 在同一份验证集上跑：

```bash
cd /home/ibiruai/HYWK-K1-冠军代码/vision-train
/home/ibiruai/venvs/hywk-yolo/bin/yolo detect val \
  model=/home/ibiruai/k1-robocupdemo/src/vision/model/sim_data_det_0126.onnx \
  data=data/sim_v1/data.yaml imgsz=320 batch=16 device=cpu \
  project=runs name=official320_center exist_ok=True
```

结果：官方 320 all mAP50 0.496、Ball 0.765；S1 640 是 0.672 / 0.887。官方模型只有 320 输入、2100 候选，不能直接进固件，留作对照。

## 9. 训练前停仿真、训练后停容器

4060 8 GB、内存 15 GB，仿真和训练同时全速会卡：

```bash
docker stop 67qsi-k1      # 训练前
docker stop hywk-train    # 训练后
```

## 10. 备份和留档

每个会被修改的外部文件都留了备份：

```text
vision-train/work/backup/robot_k1.basset.orig
vision-train/work/backup/football_pitch_K1.bscene.orig
vision-train/work/backup/detection_impl.cpp.orig
vision-train/work/backup/k1demo_vision_local.yaml.orig
vision-train/work/backup/k1demo_install_vision_local.yaml.orig
```

命令和结果都追加到 `docs/00-命令留档.md`，计划/结论在 `docs/06-视觉模型训练与仿真计划.md`。

## 11. 踩过的坑（都已修）

1. **导出器只保存有检测框的帧**：没有负样本，背景误报高。加了 `--negatives` 和空 label。
2. **3 fps 下运动采图标签错位**：L/T 框中心只有 14% 落在白线上。改成静止窗口 + `--ready-file`，升到 77%。
3. **杀死巡游进程后机器人继续走**：最后一条 `set_velocity` 还生效。停采集前先发零速度。
4. **内置场景/资产被 Studio 还原**：相机掉回 320×240。备份 + 重打补丁，长期要自定义资产/场景。
5. **demo 预处理是左上贴图**：和居中训练不一致。改 `detection_impl.cpp` 的 PreProcess/PostProcess。
6. **engine 不能跨架构**：4060 编的不能给 Orin；必须在 Orin 上用 TRT 10.3 编。
7. **AdamW 在小数据集上不收敛**：显式 `optimizer=SGD lr0=0.01`。
