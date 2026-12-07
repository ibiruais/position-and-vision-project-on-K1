# HYWK / HTWK K1 冠军代码（本机副本）

这份目录是给验收用的。代码和权重各放了两份，内容相同：

| 目录 | 用途 | 是否已运行 |
| --- | --- | --- |
| `deploy/` | 以后给真机部署。现在只存放源码和权重，没有编译，没有往任何机器人上传 | 否 |
| `sim/` | 和 `deploy/` 同一份源码。冠军固件没有在这里被编译或执行 | 源码未跑 |
| `docs/` | 命令留档、阅读说明、仿真记录、改进方案 | 已写完 |

2026-11-10 20:13 的状态：

- Booster Studio 已再次打开这个文件夹。虚拟机器人 `67qsi-k1` 在跑，场景 `football_pitch_K1`，模型 K1、22 个关节，世界帧在增加。这是 Studio 自带的 MuJoCo 和 `booster-motion`。
- 冠军策略仿真在 `/home/ibiruai/hywk-strategy-build/`。虚拟 K1 已停在场内守门点附近 `(-6.38, 0.03)`，高度 `0.55` m，速度命令为 `0`。
- `fw_salvador` 仍然没有编译，也没有执行。

2026-11-10 21:56 追加：

- 按 `docs/06` 做完了 M0 和 M1。YOLO 环境在 `~/venvs/hywk-yolo`（CPU 版 torch，租卡训练按原计划）。
- 仿真数据 20,250 帧在 `vision-train/data/sim/`，6 类有标注；`data/sim_v1` 已切好 train/val，统计见 `docs/00` 第 15、16 节。
- 发现固件镜像自带的 `detection_extension` 不写图片，采集改用 `vision-train/sim_bridge/sim_yolo_exporter.py`。
- 本会话的沙盒看不到 `/dev/nvidia*`，本机 GPU 训练要在沙盒外跑；本机装的是 CPU 版 torch，租卡训练不受影响。
- 2026-11-17：S1（320p）Ball 0.887。之后把仿真相机改成真机 1280×720，重采 2000 帧（1600 正 + 400 负），从 COCO 重新训 `s1_720v2`：all mAP50 0.941、Ball 0.958。ONNX 在 `vision-train/exports/`；未开始 S2。
- 2026-11-19：`s1_720v2` 已导入 `k1-robocupdemo`，demo 预处理改为居中 letterbox；仿真里可在 Studio 看 `/vision/annotated/compressed`。engine 只能在 Orin 上用 TRT 10.3 编。
- 2026-11-19：按 `docs/07` 把冠军固件编成了 x86 仿真版。镜像 `hywk-sim-build:latest`（Boost 1.89、rerun 0.23.3+Arrow 18、ONNX Runtime 1.20.1、仓库自带 TFLite x64）已建好；`fw_salvador` 在 `67qsi-k1` 里跑通「1280×720 相机 → s1_720v2 ONNX → 策略 → 走路」，机器人确实移动了。检测后端离线验收 200 张、1140 框、IoU 1.0000。定位还没初始化、球还没检出，P6 门槛未测；详见 `docs/07` 第 11 节和 `docs/00` 第 23 节。
- 2026-11-30：针对 `vision-train/data/error/` 错漏检与低头看脚下球问题，按**方案 A** 完成 `s1_720v3` 纯仿真重采重训：训练集统一转为与固件一致的 640×360 贴顶 + 下方 280 行纯黑补零，补采 `feet_ball`（0.26–1.10 m、低头 0.32–0.83 rad）、`corners` 与多样化 `neg_mixed` 并清洗假负样本。独立贴顶验证集（223 张）all mAP50 从 `0.833` 升至 **`0.972`**（mAP50-95 `0.539 → 0.809`），脚下球专项集（63 张）Ball mAP50 从 `0.576` 升至 **`0.995`**（mAP50-95 `0.257 → 0.995`）；`s1_720v3_best.onnx` 已通过 C++ `ort_det_check`（223 张 / 980 框 / IoU 1.0000）并更新至 `sim/run_studio_sim.sh`。详见 `docs/06` 第 19 节与 `docs/00` 第 24 节。
- `fw_salvador`、`install.bash`、`SetupK1.bash` 仍然没有在真机上执行。

「HYWK」按公开资料对应德国莱比锡 **HTWK Robots（Boosted HTWK）**。没有找到名叫 HYWK 的另一支队伍。若你指的是 2026 中型组冠军 B-Human，说一声，再单独拉那一份。

先看：

1. [docs/00-命令留档.md](docs/00-命令留档.md)
2. [docs/01-来源与两份副本.md](docs/01-来源与两份副本.md)
3. [docs/02-代码阅读说明.md](docs/02-代码阅读说明.md)
4. [docs/03-仿真说明.md](docs/03-仿真说明.md)
5. [docs/04-改进方案.md](docs/04-改进方案.md)
6. [docs/05-自训走路与射门方案.md](docs/05-自训走路与射门方案.md)
7. [docs/06-视觉模型训练与仿真计划.md](docs/06-视觉模型训练与仿真计划.md)：视觉训练
8. [docs/07-固件迁移到Studio仿真方案.md](docs/07-固件迁移到Studio仿真方案.md)：当前目标，把 `fw_salvador` 迁到 Booster Studio，用 `s1_720v2_best.onnx`
9. [vision-train/README.md](vision-train/README.md)：已采的仿真数据、导出器和场景补丁

冠军固件、`install.bash`、`SetupK1.bash`、训练脚本都没有执行。原因写在第 3 篇。
