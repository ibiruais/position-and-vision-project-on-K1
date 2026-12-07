# 复现指南

这 8 篇按操作顺序拆开，每篇的命令都可以单独跑。所有路径以 `/home/ibiruai` 为基准。

| 文件 | 内容 |
| --- | --- |
| [01-labelimg.md](01-labelimg.md) | 新电脑安装/打开 labelImg，独立 venv，不污染系统 Python |
| [02b-yolov8-env-new-machine.md](02b-yolov8-env-new-machine.md) | 新电脑从零配置，**默认 Docker 隔离**：驱动、NVIDIA Toolkit、镜像、容器内训练 |
| [03b-camera-resolution-permanent.md](03b-camera-resolution-permanent.md) | **已验证**的永久 1280×720：自定义资产/场景，Studio 还原 builtin 也不掉 |
| [04-sim-capture.md](04-sim-capture.md) | 仿真采图 + 自动标注 + 负样本 + 静止窗口 |
| [05-train-yolov8.md](05-train-yolov8.md) | 训练 s1_720v2、评估、导出 ONNX |
| [06-live-viewer.md](06-live-viewer.md) | 实时看模型框：网页 8781 或 Studio 图像话题 |
| [07-other-work.md](07-other-work.md) | 数据校验、尺寸分桶、贴顶验证、固件等价、基线等 |
| [08-booster-studio-deep.md](08-booster-studio-deep.md) | Studio 深度教程：架构、布局、话题、资产、模型接入、调试 |

## 最短路径

如果只想从零跑一遍“采 2000 帧 → 训出模型 → 看效果”：

1. `02b`：Docker 训练环境。
2. `03b`：自定义资产/场景，永久 1280×720。
3. `04`：采 1600 正样本 + 400 负样本，生成 `sim_720p_v2`。
4. `05`：训练 60 轮，导出 `s1_720v2_best.onnx`。
5. `06`：起 `live_overlay.py` 和 `live_view.py`，打开 `http://127.0.0.1:8781`。

标注修改用 `01`；数据可信度检查用 `07`。
