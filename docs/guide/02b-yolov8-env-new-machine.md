# 02b · 新电脑配置 YOLOv8 训练环境（默认 Docker 隔离）

## 0. 适用

- Ubuntu 22.04 / 24.04
- NVIDIA 显卡，建议 ≥8 GB 显存
- 能访问 Docker Hub / NVIDIA 镜像源
- 磁盘 ≥30 GB 空闲（PyTorch 镜像约 3 GB，数据另算）

## 1. 宿主机检查

```bash
uname -a
lspci | grep -i nvidia
nvidia-smi
docker --version
```

`nvidia-smi` 右上角的 `CUDA Version` 是驱动最高支持的 CUDA，不是已安装的 CUDA。选镜像 tag 时不要超过它。

没有驱动先装：

```bash
sudo ubuntu-drivers devices
sudo ubuntu-drivers install
sudo reboot
```

## 2. 安装 Docker 和 NVIDIA Container Toolkit

```bash
sudo apt update
sudo apt install -y docker.io
sudo systemctl enable --now docker
sudo usermod -aG docker "$USER"
```

`usermod` 后要重新登录（或 `newgrp docker`）才不用 sudo。

装 NVIDIA Container Toolkit（让 Docker 能透传 GPU）：

```bash
curl -fsSL https://nvidia.github.io/libnvidia-container/gpgkey \
  | sudo gpg --dearmor -o /usr/share/keyrings/nvidia-container-toolkit-keyring.gpg

curl -s -L https://nvidia.github.io/libnvidia-container/stable/deb/nvidia-container-toolkit.list \
  | sed 's#deb https://#deb [signed-by=/usr/share/keyrings/nvidia-container-toolkit-keyring.gpg] https://#g' \
  | sudo tee /etc/apt/sources.list.d/nvidia-container-toolkit.list

sudo apt update
sudo apt install -y nvidia-container-toolkit
sudo nvidia-ctk runtime configure --runtime=docker
sudo systemctl restart docker
```

验证 GPU 透传：

```bash
docker run --rm --gpus all nvidia/cuda:12.4.0-base-ubuntu22.04 nvidia-smi
```

能看到显卡列表就说明 Docker + GPU 通了。

## 3. 构建训练镜像

不要每次 `docker run` 后再 pip 装；做一个固定镜像，版本可复现。

```bash
mkdir -p "$HOME/vision/docker"
cat > "$HOME/vision/docker/Dockerfile" <<'EOF'
FROM pytorch/pytorch:2.6.0-cuda12.4-cudnn9-runtime

RUN pip install --no-cache-dir \
    "ultralytics==8.3.62" \
    onnx \
    onnxruntime

ENV PYTHONUNBUFFERED=1
EOF

docker build -t hywk-yolo:cu124 "$HOME/vision/docker"
```

镜像 tag 要和驱动匹配：

| 驱动支持 | 基础镜像 |
| --- | --- |
| CUDA 12.4 | `pytorch/pytorch:2.6.0-cuda12.4-cudnn9-runtime` |
| CUDA 11.8 | `pytorch/pytorch:2.6.0-cuda11.8-cudnn9-runtime` |
| 只有 CPU | `python:3.11-slim`，再装 CPU 版 torch |

如果驱动太老，先升级驱动，不要硬拉新 CUDA 镜像。

## 4. 准备目录

```bash
mkdir -p "$HOME/vision"/{data,runs,exports,.ultralytics,.cache}
```

只挂载 `$HOME/vision`，容器看不到宿主机其他目录；数据要放这里，或在 `docker run` 时额外 `-v`。

## 5. 启动训练容器

```bash
docker run --gpus all --ipc=host --shm-size=8g --rm -it \
  --user "$(id -u):$(id -g)" \
  -v /etc/passwd:/etc/passwd:ro \
  -v /etc/group:/etc/group:ro \
  -e HOME="$HOME" \
  -e YOLO_CONFIG_DIR="$HOME/vision/.ultralytics" \
  -e MPLCONFIGDIR="$HOME/vision/.cache/matplotlib" \
  -v "$HOME/vision:$HOME/vision" \
  -w "$HOME/vision" \
  hywk-yolo:cu124 bash
```

参数解释：

- `--gpus all`：透传所有 GPU。
- `--ipc=host` + `--shm-size=8g`：DataLoader 需要共享内存，默认 64 MB 会报错。
- `--user $(id -u):$(id -g)`：容器里写出的文件归你，不会出现 `runs/` 是 root 的情况。
- 挂 `/etc/passwd`、`/etc/group`：让容器里的 UID 有对应用户名，避免 HOME 相关警告。
- `YOLO_CONFIG_DIR`、`MPLCONFIGDIR`：避免往容器内 `$HOME` 写配置。
- `--rm`：退出即删容器；数据和输出都在挂载目录里。

## 6. 容器内验证

```bash
python - <<'PY'
import torch
print("torch", torch.__version__)
print("cuda", torch.version.cuda)
print("available", torch.cuda.is_available())
if torch.cuda.is_available():
    print("gpu", torch.cuda.get_device_name(0))
    print("vram GB", round(torch.cuda.get_device_properties(0).total_memory/1e9, 1))
PY

yolo checks
```

`available` 必须是 `True`，`yolo checks` 的 GPU 一栏应显示显卡。

## 7. 最小训练验证

```bash
cd "$HOME/vision"
yolo detect train \
  data=coco8.yaml \
  model=yolov8n.pt \
  imgsz=640 epochs=3 batch=8 \
  device=0 workers=4 \
  project=runs name=smoke
```

`coco8.yaml` 会自动下载。3 轮几分钟结束，输出在 `runs/smoke/`。

## 8. ONNX 导出验证

```bash
yolo export \
  model=runs/smoke/weights/best.pt \
  format=onnx imgsz=640 opset=17 simplify=False
```

```bash
python - <<'PY'
import onnx
m = onnx.load("runs/smoke/weights/best.onnx")
print([(i.name, [d.dim_value for d in i.type.tensor_type.shape.dim]) for i in m.graph.input])
print([(o.name, [d.dim_value for d in o.type.tensor_type.shape.dim]) for o in m.graph.output])
PY
```

YOLOv8 检测头在 640 输入下是 `[1, 4+nc, 8400]`。给 TensorRT/ONNX Runtime 用 `simplify=False` 最稳；要 `simplify=True` 就先在镜像里加 `onnxslim`。

## 9. 训练自己的数据

`data.yaml` 用容器内可见的绝对路径（`$HOME/vision/data/...` 在容器里是同一路径）：

```yaml
path: /home/yourname/vision/data/my_dataset
train: images/train
val: images/val
nc: 9
names: ["Ball", "Goalpost", "Person", "L_cross", "T_cross", "X_cross", "Penalty_point", "Opponent", "BR_marker"]
```

```bash
yolo detect train \
  data="$HOME/vision/data/my_dataset/data.yaml" \
  model=yolov8s.pt \
  imgsz=640 epochs=60 batch=12 \
  device=0 workers=4 \
  optimizer=SGD lr0=0.01 \
  project=runs name=my_run
```

小数据集上 Ultralytics 可能自动选 AdamW，收敛慢；显式 `optimizer=SGD lr0=0.01` 更稳。

## 10. 不用 Docker 的 fallback

如果机器不能装 Docker，或者只需要 CPU 做 ONNX 导出：

```bash
sudo apt install -y python3-venv libgl1 libglib2.0-0
python3 -m venv "$HOME/venvs/yolov8"
source "$HOME/venvs/yolov8/bin/activate"
pip install --upgrade pip
pip install torch==2.6.0 torchvision==0.21.0 \
  --index-url https://download.pytorch.org/whl/cu124
pip install "ultralytics==8.3.62"
```

这条路线直接装宿主机，容易和系统包冲突；能用 Docker 就优先 Docker。

## 11. 版本和可复现

镜像本身固定了版本。再记录：

```bash
docker image inspect hywk-yolo:cu124 --format '{{.Id}}'
nvidia-smi --query-gpu=name,driver_version,memory.total --format=csv
pip freeze > requirements-lock.txt
```

训练时加 `seed=0 deterministic=True`。AMP 默认开启，遇到 NaN 再关。

## 12. 常见问题

| 现象 | 处理 |
| --- | --- |
| `could not select device driver "" with capabilities: [[gpu]]` | `nvidia-container-toolkit` 没装或没 `nvidia-ctk runtime configure` |
| `permission denied` 写 `runs/` | 加 `--user $(id -u):$(id -g)`，或 `sudo chown -R $USER runs` |
| DataLoader `Bus error` / shared memory | `--ipc=host --shm-size=8g` |
| `torch.cuda.is_available() == False` | 驱动、镜像 CUDA tag、`--gpus all` 三者之一 |
| 拉镜像很慢/失败 | 配 Docker 镜像加速或换源；镜像约 3 GB |
| `libGL.so.1` 找不到 | 镜像里装 `libgl1 libglib2.0-0`，或 `opencv-python-headless` |
| 文件变成 root 所有 | 忘了 `--user`；`sudo chown -R $USER:$USER "$HOME/vision"` |

## 13. 一页命令

```bash
# 宿主机
sudo apt update
sudo apt install -y docker.io
sudo systemctl enable --now docker
sudo usermod -aG docker "$USER"
# 重新登录

curl -fsSL https://nvidia.github.io/libnvidia-container/gpgkey | sudo gpg --dearmor -o /usr/share/keyrings/nvidia-container-toolkit-keyring.gpg
curl -s -L https://nvidia.github.io/libnvidia-container/stable/deb/nvidia-container-toolkit.list | sed 's#deb https://#deb [signed-by=/usr/share/keyrings/nvidia-container-toolkit-keyring.gpg] https://#g' | sudo tee /etc/apt/sources.list.d/nvidia-container-toolkit.list
sudo apt update && sudo apt install -y nvidia-container-toolkit
sudo nvidia-ctk runtime configure --runtime=docker && sudo systemctl restart docker

docker run --rm --gpus all nvidia/cuda:12.4.0-base-ubuntu22.04 nvidia-smi

# 镜像
mkdir -p "$HOME/vision/docker"
printf '%s\n' 'FROM pytorch/pytorch:2.6.0-cuda12.4-cudnn9-runtime' 'RUN pip install --no-cache-dir "ultralytics==8.3.62" onnx onnxruntime' > "$HOME/vision/docker/Dockerfile"
docker build -t hywk-yolo:cu124 "$HOME/vision/docker"

# 容器
mkdir -p "$HOME/vision"/{data,runs,exports,.ultralytics,.cache}
docker run --gpus all --ipc=host --shm-size=8g --rm -it \
  --user "$(id -u):$(id -g)" \
  -v /etc/passwd:/etc/passwd:ro -v /etc/group:/etc/group:ro \
  -e HOME="$HOME" -e YOLO_CONFIG_DIR="$HOME/vision/.ultralytics" \
  -e MPLCONFIGDIR="$HOME/vision/.cache/matplotlib" \
  -v "$HOME/vision:$HOME/vision" -w "$HOME/vision" \
  hywk-yolo:cu124 bash

# 容器内
yolo checks
yolo detect train data=coco8.yaml model=yolov8n.pt imgsz=640 epochs=3 batch=8 device=0
```
