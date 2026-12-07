# 05 · 训练 YOLOv8 模型

目标：用 `data/sim_720p_v2` 从 COCO 预训练权重重新训一个 640 输入的 9 类模型，产出 `s1_720v2`。

## 0. 前提

- GPU 容器 `hywk-train` 已按 `02-yolov8-env.md` 建好，`torch.cuda.is_available()` 为 True。
- 数据已按 `04-sim-capture.md` 采好，并生成 `data/sim_720p_v2`。
- 训练时先停仿真，避免抢 CPU/内存：

```bash
docker stop 67qsi-k1
```

## 1. 确认数据集

```bash
cd /home/ibiruai/HYWK-K1-冠军代码/vision-train
wc -l data/sim_720p_v2/train.txt data/sim_720p_v2/val.txt
cat data/sim_720p_v2/data.yaml
```

期望：

```text
train 1600 / val 400
nc: 9
names: Ball ... BR_marker
```

如果还没有，先跑：

```bash
python3 scripts/build_dataset.py --name sim_720p_v2 \
  --sim data/sim/20261118_720p_pos_gated \
  --sim data/sim/20261118_720p_neg_gated
```

## 2. 准备预训练权重

```bash
cd /home/ibiruai/HYWK-K1-冠军代码/vision-train
curl -L -o work/yolov8s.pt \
  https://github.com/ultralytics/assets/releases/download/v8.3.0/yolov8s.pt
```

## 3. 启动训练

```bash
docker exec -d hywk-train bash -lc '
  cd /home/ibiruai/HYWK-K1-冠军代码/vision-train
  /home/ibiruai/venvs/hywk-yolo-gpu/bin/yolo detect train \
    data=data/sim_720p_v2/data.yaml \
    model=work/yolov8s.pt \
    imgsz=640 epochs=60 batch=12 device=0 workers=4 \
    optimizer=SGD lr0=0.01 \
    project=runs name=s1_720v2 exist_ok=True plots=False \
    > work/s1_720v2.log 2>&1'
```

说明：

- 从 `yolov8s.pt` COCO 权重开始，不接 `s1_sim_v1` 的权重。
- `imgsz=640`：模型输入 640×640；源图 1280×720 会在训练时 letterbox 到 640。
- `batch=12`：4060 8 GB 下约 4 GB 显存。
- `optimizer=SGD lr0=0.01`：小数据集上 Ultralytics 自动选 AdamW 时收敛很慢（实测 38 轮 mAP50 只有 0.10），显式改 SGD 后第 2 轮就到 0.65。
- 1600 张、134 iterations/epoch，约 23 秒/轮，60 轮约 23 分钟。

监控：

```bash
tail -f /home/ibiruai/HYWK-K1-冠军代码/vision-train/runs/s1_720v2/results.csv
docker exec hywk-train nvidia-smi
```

## 4. 评估

训练结束会自动在验证集上跑一次。再单独生成 PR 曲线、混淆矩阵：

```bash
docker exec hywk-train bash -lc '
  cd /home/ibiruai/HYWK-K1-冠军代码/vision-train
  /home/ibiruai/venvs/hywk-yolo-gpu/bin/yolo detect val \
    model=runs/s1_720v2/weights/best.pt \
    data=data/sim_720p_v2/data.yaml \
    imgsz=640 batch=16 device=0 \
    project=runs name=s1_720v2_eval plots=True exist_ok=True'
```

结果（60 轮）：

| 类别 | P | R | mAP50 | mAP50-95 |
| --- | --- | --- | --- | --- |
| all | 0.934 | 0.887 | **0.941** | 0.686 |
| Ball | 0.957 | 0.848 | 0.958 | 0.790 |
| Goalpost | 0.935 | 0.759 | 0.873 | 0.517 |
| L_cross | 0.854 | 0.844 | 0.887 | 0.605 |
| T_cross | 0.906 | 0.930 | 0.957 | 0.690 |
| X_cross | 0.970 | 0.997 | 0.993 | 0.817 |
| Penalty_point | 0.993 | 0.951 | 0.987 | 0.711 |

图在 `runs/s1_720v2_eval/`：`PR_curve.png`、`confusion_matrix.png`、`val_batch*_pred.jpg`。

## 5. 导出 ONNX

`runs/` 目录是容器 root 写的，宿主机用户不能直接往里写，所以先把 `.pt` 拷到可写的 `exports/tmp/`：

```bash
cd /home/ibiruai/HYWK-K1-冠军代码/vision-train
mkdir -p exports/tmp
cp runs/s1_720v2/weights/best.pt exports/tmp/s1_720v2_best.pt
cp runs/s1_720v2/weights/last.pt exports/tmp/s1_720v2_last.pt

for n in s1_720v2_best s1_720v2_last; do
  /home/ibiruai/venvs/hywk-yolo/bin/yolo export \
    model="exports/tmp/$n.pt" format=onnx \
    imgsz=640 opset=17 simplify=False
done

mv exports/tmp/s1_720v2_best.onnx exports/
mv exports/tmp/s1_720v2_last.onnx exports/
rm -f exports/tmp/*.pt
```

没有装 `onnxslim`，所以 `simplify=False`。校验：

```bash
/home/ibiruai/venvs/hywk-yolo/bin/python - <<'PY'
import onnx
for p in ["exports/s1_720v2_best.onnx", "exports/s1_720v2_last.onnx"]:
    m = onnx.load(p)
    print(p)
    print(" input ", [(i.name, [d.dim_value for d in i.type.tensor_type.shape.dim]) for i in m.graph.input])
    print(" output", [(o.name, [d.dim_value for d in o.type.tensor_type.shape.dim]) for o in m.graph.output])
PY
```

期望：

```text
input  images  [1, 3, 640, 640]
output output0 [1, 13, 8400]
```

数值一致性：

```bash
/home/ibiruai/venvs/hywk-yolo/bin/python - <<'PY'
import numpy as np, torch, onnxruntime as ort
from ultralytics import YOLO

m = YOLO("runs/s1_720v2/weights/best.pt")
x = torch.rand(1, 3, 640, 640)
with torch.no_grad():
    y = m.model.eval()(x)
    if isinstance(y, (list, tuple)):
        y = y[0]
y = y.numpy()

s = ort.InferenceSession("exports/s1_720v2_best.onnx", providers=["CPUExecutionProvider"])
z = s.run(None, {s.get_inputs()[0].name: x.numpy()})[0]
print("max abs diff", float(np.abs(y - z).max()))
PY
```

应在 `1e-4` 量级。

## 6. 停训练容器

```bash
docker stop hywk-train
```

权重和 ONNX 都在宿主机 `runs/`、`exports/`，容器停了不影响。

## 7. 常见问题

- **mAP 一直 0.1 左右**：先看 `optimizer` 是不是 AdamW。小数据集上显式 `optimizer=SGD lr0=0.01`。
- **训练集有标签但 mAP 很低**：检查标签和图像是否对齐（`04` 的静止窗口），别在机器人/头部运动时采。
- **CUDA out of memory**：`batch` 降到 8 或 4；`imgsz` 保持 640。
- **导出权限错误**：不要直接导出到 `runs/.../weights/`，先拷到 `exports/tmp/`。
