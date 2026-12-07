# vision-train

按 `docs/06-视觉模型训练与仿真计划.md` 建的视觉训练工作区。`deploy/` 和 `sim/` 不动。

## 现状（2026-11-10）

| 里程碑 | 状态 |
| --- | --- |
| M0 环境 | `ultralytics 8.3.62` + `torch 2.6.0+cpu` 装在 `~/venvs/hywk-yolo`，`yolo checks` 全过 |
| M1 仿真导出 | 完成，`data/sim/` 共 20,250 帧，6 类有标注 |
| M2 数据集 | `data/sim_v1` 16,200/4,050；贴顶验证集 `data/sim_v1_padded`；TORSO 图像下载中 |
| M3 训练 | S1 320p：Ball 0.887；s1_720v2：all 0.941；**s1_720v3（方案 A 贴顶 + 脚下球/角点/负样本去重重采）**：独立 val all **0.972**、Ball **0.993**、脚下球专项 **0.995** |
| 导出形状预验 | `exports/contract_check_yolov8n_nc9_untrained.onnx`：`[1,3,640,640] -> [1,13,8400]`，随机权重，只验形状 |

## S1 结果（2026-11-17）

- 数据 `data/sim_v1`，yolov8s + COCO 预训练，640，batch 12，50 轮，RTX 4060。
- 权重 `runs/s1_sim_v1/weights/best.pt`；曲线/混淆矩阵在 `runs/s1_eval/`。
- all mAP50 0.672；Ball 0.887；X_cross 0.846；L 0.569、T 0.545、Penalty 0.556。
- 贴顶黑边验证集 Ball 0.847（降 0.040）。
- 已导出 6 个 ONNX（`exports/`），形状 `[1,3,640,640] -> [1,13,8400]`；未开始 S2。
- `s1_720v2_best.onnx` 已接入 `k1-robocupdemo`（居中预处理补丁 + 重新编译），实时叠加话题 `/vision/annotated/compressed`。engine 需在 Orin 上用 TRT 10.3 编。
- 小目标核查：4–8 px 的框召回只有 0.24–0.34；但过滤 <8 px 重训 20 轮后，在“所有 GT 都 ≥8 px”的干净子集上和 S1 基本持平（Ball 0.939 vs 0.944，L 0.669 vs 0.675，T 0.654 vs 0.650）。小框是低质量、拉低指标，不是教坏模型的干扰。详见 `docs/00` 第 18 节。

## 目录

```text
vision-train/
├── data/
│   ├── sim/            仿真批次，一批一个目录（images/ labels/ summary.json）
│   ├── torso21/        TORSO-21 转换后
│   └── k1_real/        自采
├── scripts/
│   ├── patch_scene_yolo_export.py   改 .bscene 里的 detection_extension 参数
│   ├── dataset_stats.py             类别直方图和标签校验
│   ├── build_dataset.py             多批次 + TORSO 拼 train/val 清单
│   ├── torso21_to_yolo.py           TORSO annotations.yaml -> YOLO
│   ├── make_padded_val.py           640x640 贴顶黑边的验证集
│   ├── make_top_aligned_dataset.py  1280x720 -> 640x640 贴顶黑边数据集（对齐固件方案 A）
│   ├── firmware_equiv.py            固件 Pre/PostProcess 的 Python 等价实现
│   └── test_firmware_equiv.py       firmware_equiv 的合成数据自检
├── runs/               训练输出
├── exports/            ONNX：s1_sim_v1 / s1_f8_20 / s1_720v2 / s1_720v3 + contract_check
├── sim_bridge/
│   ├── sim_yolo_exporter.py   ROS2 取图 + 几何真值，支持 --neg-only 纯负样本
│   ├── collect_tour.py        离散姿态采集（含 feet_ball/corners/neg_mixed）
│   └── live_overlay.py        实时叠加（支持 top_aligned / letterbox 与 GT 同步校验）
└── work/               备份、日志、临时统计
```

## 仿真导出的两个前提

1. 固件镜像自带的 `detection_extension` 不写图片（`CameraFrameData` 没有 RGB），所以实际采数据用 `sim_bridge/sim_yolo_exporter.py`；它只订阅 ROS2 的检测和相机话题，**不依赖场景里的 `yolo_export_enabled`**。
2. `football_pitch_K1` 是内置场景，Studio 下次启动会还原对 `.bscene` 的修改。`scripts/patch_scene_yolo_export.py` 只在想用扩展自带 `seg_labels/` 时才有必要重跑。

采集巡游已经改成球优先：走到球周围 2–4 m、正对球、俯仰对球、慢扫。Ball 覆盖从 37% 提到 59%。

## 一次采集的流程

```bash
# 0. 容器在跑，记住端口
docker port 67qsi-k1 8788     # 物理
docker port 67qsi-k1 9876     # 相机

# 1. 渲染相机（宿主机，软件 GL 也能跑）
DISPLAY=:0 /usr/share/booster-studio/resources/app/booster-native/statics/native-tools/x86_64-unknown-linux-gnu/booster-camera-renderer \
  --physics-url "ws://127.0.0.1:<物理端口>" \
  --camera-publish-url "ws://127.0.0.1:<相机端口>/publish" \
  --mujoco-library /usr/share/booster-studio/resources/app/booster-native/statics/native-tools/x86_64-unknown-linux-gnu/libmujoco.so.3.10.0 \
  --model-cache-dir /home/ibiruai/.VirtualRobots/67qsi/workspace/.booster/native-render-models \
  --fps 5 --allow-software-gl

# 2. 把两个脚本拷进容器
cp sim_bridge/*.py /home/ibiruai/.VirtualRobots/67qsi/workspace/

# 3. 导出器和机器人巡游（容器内，两个独立进程）
docker exec -d 67qsi-k1 bash -lc 'source /opt/ros/humble/setup.bash && source /opt/booster/BoosterRos2/install/setup.bash && export PYTHONPATH=/opt/booster/python3/site-packages:${PYTHONPATH} && python3 -u /root/workspace/sim_yolo_exporter.py --out /root/workspace/yolo_dataset --max 250 --tag 20261110_pilot1 > /root/workspace/exporter.log 2>&1'
docker exec -d 67qsi-k1 bash -lc 'source /opt/ros/humble/setup.bash && source /opt/booster/BoosterRos2/install/setup.bash && export PYTHONPATH=/opt/booster/python3/site-packages:${PYTHONPATH} && python3 -u /root/workspace/collect_tour.py --duration 420 > /root/workspace/tour.log 2>&1'

# 4. 采完停渲染器，数据从 workspace 拷回来
pkill -f booster-camera-renderer
cp -a /home/ibiruai/.VirtualRobots/67qsi/workspace/yolo_dataset/<tag> data/sim/

# 5. 统计
python3 scripts/dataset_stats.py data/sim/<tag>
```

导出器只保存有检测框的帧；`summary.json` 里有每类框数和图像数。类别顺序固定为
Ball, Goalpost, Person, L_cross, T_cross, X_cross, Penalty_point, Opponent, BR_marker。
