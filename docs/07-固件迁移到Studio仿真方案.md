# 冠军固件迁移到 Booster Studio 仿真方案

目标：把 `sim/Firmware-Salvador` 编成 x86 仿真版 `fw_salvador`，在本机 Booster Studio 的虚拟 K1（容器 `67qsi-k1`、场景 `football_pitch_K1`）上跑通「相机 → 自训 YOLO → 地面位置 → 策略 → 走路」。检测模型固定为 `vision-train/exports/s1_720v2_best.onnx`。

本文最初是计划。**2026-11-19 已按 P1–P5 实施**（镜像、编译、探测器验收、相机桥、联调都做了），实际状态、验收数字和遗留问题见第 11 节；`deploy/` 仍未改动。

相关文档：

- [03-仿真说明.md](03-仿真说明.md)：为什么 `install.bash --simulation` 现在跑不起来
- [06-视觉模型训练与仿真计划.md](06-视觉模型训练与仿真计划.md)：模型接口、采集、S1 / s1_720v2 结果
- [00-命令留档.md](00-命令留档.md)：Studio 容器、相机渲染、策略桥的实测命令

## 1. 为什么这条路走得通

这几条都是源码和本机环境里核实过的：

| 事实 | 依据 | 意义 |
| --- | --- | --- |
| 比赛用的 agent 只发高层 `Walk` 命令 | `agents/agent_runner.cpp` 里 `ShootAgent` 已注释掉，其余 agent 都返回 `MotionCommand::Walk` | 没公开的 `thomas_walk_2.tflite`、`shoot_v1.tflite` 不影响仿真 |
| K1 走路走 `B1LocoClient::Move/RotateHead` | `motion_connector_k1.cpp` | 可以直接驱动容器里的 `booster-motion -mode sim`，不需要改 22/23 维关节 |
| 仿真镜像自带 x86 构建条件 | 容器里有 SDK 1.8.1.2（`libbooster_robotics_sdk.a`、`b1_loco_client.hpp`）、FastDDS 2.6、g++ 11.4、CMake 3.22 | 从同一镜像派生构建镜像，ABI 天然一致 |
| Studio 场地和固件里现成的一份场地定义一致 | `.bscene` 里是 14×9 m、点球点 2.1、门宽 2.6、中圈半径 1.5，与 `getSoccerFieldAdultSize()` 相同 | `main.cpp` 只需把 `getSoccerFieldAbuDhabi()` 换成它 |
| 模型输入输出格式对得上 | `s1_720v2_best.onnx`：`images [1,3,640,640]` → `output0 [1,13,8400]`，opset 17，类别是 9 类、顺序正确 | `PostProcess` 可以原样复用 |
| 仿真相机已改成 1280×720 | `docs/00` 第 21 节 | 满足 `PreProcess` 要求输入宽 1280 的硬限制 |

定位、跟踪、团队策略和 agent 的代码都不用动。要做的是四块：仿真相机连接器、ONNX Runtime 检测后端、构建依赖、几处固件 bug。

## 2. 必须处理的问题

| # | 问题 | 位置 | 处理 |
| --- | --- | --- | --- |
| 1 | 仿真入口 `SimMock::start()` 是空函数；仿真分支不创建相机、传感器和裁判机；退出时对空的 `camera` 调用 `stop()` | `main.cpp`、`sim_mock/` | 仿真分支改为创建仿真相机、`Sensor` 和 `AlwaysPlayGC`；修掉空指针 |
| 2 | 检测器写死 TensorRT + CUDA（`CUDA_ARCHITECTURES 87`），并要求模型文件是 `.engine` | `vision/booster_vision/trt_6.2/` | 新增 ONNX Runtime 后端 |
| 3 | 预处理把 B 通道写进第一个平面，网络实际收到 BGR；我们的模型是按 RGB 训练的 | `impl.cpp` 中 `PreProcess` | ONNX 后端改送 RGB，用编译开关保留原行为 |
| 4 | 越界读：判断条件写成 `src_y >= CAMERA_WIDTH`，应为 `src_h`。720 高的图会读到第 720–799 行，那里是 `data_yuv` 的内容，于是 640×400 输入的底部 40 行被填成垃圾，而不是补零 | 同上 | 新后端里对超出部分补零。`firmware_equiv.py` 本来就按补零写，两边会一致 |
| 5 | 4 个文件用了 ARM NEON 指令，x86 上编不过 | `camera/pub_sub/image.h`、`vision/base_detector.h`、`vision/integral_image.cpp`、`vision/field_border_detector.cpp`（最后这个已有 x86 分支） | 引入 header-only 的 SIMDe，开启 native aliases |
| 6 | 构建依赖不全：镜像里没有 Boost 头文件（CMake 还要求 1.89）、OpenCV 开发包、loguru、rerun 0.23.3 加 Arrow、TFLite、onnxruntime | `boost_sysroot.cmake`、`rerun.cmake`、`tflite_sysroot.cmake` | 做专用构建镜像，组装 `/opt/hywk-sysroot` |
| 7 | 相机视场角不同：ZED2 宏写的是 110°×70°；仿真 `fovy=58`，fx=fy=649.46、cx=640、cy=360，水平视场约 89.2° | `CMakeLists.txt`、`utils/cam_constants.h` | 新增 `CAMERA_MODEL=studio_sim`：1280×720，视场 1.557 × 1.012 rad |
| 8 | 视觉线程用深度图做地平面 RANSAC | `htwk_vision.cpp` 中 `estimate_plane_ransac` | 当前先把深度填 0（平面无效，加 NaN 保护）；**实测 `/rgbd_camera/depth/image_raw` 是有的**（5 Hz、mono16 1280×720、有真实值），下一步接进 shm 桥 |
| 9 | 在 `AlwaysPlayGC` 下 `is_fake_gc=true`，走路分支不会调用 `ChangeMode(kWalking)` | `motion_connector_k1.cpp` | 在仿真入口 `SimMock::start()` 里先切到 walking 模式 |
| 10 | 路径写死：`/home/booster/jerseynumber.txt`、`/home/booster/logs`、`/home/booster/etc/tflite`、`/home/booster/etc/booster_vision/*.engine` | 多处 | 用环境变量 `NAO_TFLITE_PATH`、`HYWK_DET_MODEL` 和软链接解决 |
| 11 | 1280×720 相机补丁可能被 Studio 还原：内置资产在 Studio 重启后会恢复原样，相机回到 320×240，这时 `PreProcess` 会直接 `exit(1)` | `robot_k1.basset` | `sim/run_studio_sim.sh --check` 里检查；必要时重跑 `vision-train/scripts/patch_robot_camera.py` |

## 3. 运行时架构

所有进程都放在 Studio 创建的容器 `67qsi-k1` 里，和 `booster-motion`、ROS2 共享网络和 IPC：

```text
宿主机 booster-camera-renderer (1280x720, 3~10 fps)
        │ ws /publish
        ▼
容器 67qsi-k1
  ROS2 /rgbd_camera/rgb/image_compressed + camera_info
       /rgbd_camera/depth/image_raw + camera_info (5 Hz mono16，尚未接)
        │
  hywk_cam_shm_bridge.py  解 JPEG → BGRA → POSIX shm /HYWK_Sim_rgb_shm + 信号量
        │
  fw_salvador (x86, SIMULATION_MODE)
    ├ StudioSimCamera  读 shm → Image（内参 649.46/640/360，深度为 0）
    ├ Sensor           订阅 SDK rt/low_state、rt/odometer_state、rt/fall_down
    ├ HTWKVision       ├ YoloV8DetectorORT ← s1_720v2_best.onnx (CPU)
    │                  └ 场地边线 TFLite / 线检测 / 障碍
    ├ 定位 / 球跟踪 / RobocupStrategy / AgentRunner（不改）
    └ MotionConnector  B1LocoClient.Move/RotateHead → booster-motion sim
  真值对照：studio_pose_bridge（physics_state）→ gt_compare.py
宿主机：rerun viewer（--rerun_ip）
```

构建在另一个从同一镜像派生的容器 `hywk-sim-build` 里完成。产物写到 `~/.VirtualRobots/67qsi/workspace/hywk/`，在容器里对应 `/root/workspace/hywk/`。Studio 管理的容器配置不改。这个容器没有挂 GPU，所以推理先用 CPU。

和 `docs/06` 第 6 节「Python 视觉桥」的差别：这里跑的是完整 `fw_salvador`（定位、跟踪、策略、agent 都在同一进程），不是只把检测结果写进 `hywk-studio-pose.txt`。已有的 `studio_pose_bridge.py` / `studio_walk_bridge.py` 只作对照，不再当主链路。

## 4. 模型约定

| 项目 | 值 |
| --- | --- |
| 文件 | `vision-train/exports/s1_720v2_best.onnx`（42.7 MB） |
| 输入 | `images` `[1, 3, 640, 640]` float32，取值 0–1 |
| 输出 | `output0` `[1, 13, 8400]`，YOLOv8 原始头，无 NMS |
| 类别顺序 | 0 Ball、1 Goalpost、2 Person、3 L_cross、4 T_cross、5 X_cross、6 Penalty_point、7 Opponent、8 BR_marker |
| 预处理 | 1280×720 BGRA → 2×2 平均 → 640×360 贴顶，下方补 0；通道送 RGB |
| 后处理 | 置信度 0.2；球单独取分、单独 NMS；其余类在 1–8 里取最大分；NMS 0.25 / 0.4；宽或高小于 3 像素丢弃 |
| 运行时 | 容器内 onnxruntime CPU；路径 `HYWK_DET_MODEL` |

s1_720v2 验证集（同一批采集）：all mAP50 0.941、Ball 0.958。这个数字不能当真实场景指标；仿真闭环以第 6.3 节门槛为准。

## 5. 分阶段计划

按惯例只改 `sim/Firmware-Salvador`，`deploy/` 保持和上游一致；每一阶段的改动单独留一个补丁。命令追加到 `docs/00-命令留档.md`。

### P0 环境与基线核对（0.5 天）

1. 按 `docs/06` 6.1 的顺序启动：先写心跳 → `docker start 67qsi-k1` → 启动渲染器。启动前先停掉 `hywk-train`，遵守「训练和仿真不同时跑」。
2. 确认相机仍是 1280×720，`camera_info` 的内参没变（上次是 fx=fy=649.46，cx=640，cy=360）。
3. 在容器里用 `ros2 topic list` 和 SDK 查清楚：有没有深度话题；`rt/low_state` 是否有 22 个关节，头部 yaw/pitch 的索引是什么；`rt/odometer_state` 和 `rt/fall_down` 有没有数据。
4. 从 `K1.xml` 读出相机挂载高度，和 `CamPose(0.435, …)` 对比。
5. 测仿真的实时率：固件用墙钟时间，仿真如果跑得比实时慢，里程计和跟踪会有偏差。

验收：一份接口清单，写进 `docs/00` 新的一节。

### P1 构建镜像 `hywk-sim-build`（1–1.5 天）

Dockerfile 基于 `virtual-robot:0.9.8-alpha-humble`：

- apt 安装：`libopencv-dev`（4.5.4）、`libeigen3-dev`、`libsfml-dev`（可选）、`zstd`
- 源码编译：Boost 1.89（只编 `program_options`、`filesystem`、`serialization`）、loguru、rerun C++ SDK 0.23.3（带 Arrow）、TFLite 2.16（CMake 编出 `boost_sysroot.cmake` / `tflite_sysroot.cmake` 需要的那串 `.a`）
- 预编译包：onnxruntime 1.20 x86_64 CPU 版 tar 包、SIMDe 头文件
- 组装 `/opt/hywk-sysroot`：放 SDK 头文件和 `.a`；FastDDS、fastcdr、foonathan 软链到 `/opt/ros/humble/lib`

本机访问 PyPI 和 GitHub 只有几百 KB/s，所以 tar 包先下到 `tools/` 再拷进镜像。不跑 `install.bash --simulation`：那个脚本要队内私有镜像和 SFTP。

验收：`cmake -DSIMULATION_MODE=ON -DROBOT_MODEL=k1 -DCAMERA_MODEL=studio_sim -DDETECTOR_BACKEND=ort` 配置通过。

### P2 编译适配（2–3 天）

1. **CMake**：仿真模式也要编 `camera` 和 `sensor`；新增 `CAMERA_MODEL=studio_sim`；新增 `DETECTOR_BACKEND=ort`，仿真时跳过 `trt_6.2` 和 CUDA。
2. **NEON**：前面那 4 个文件改为在 x86 上包含 `simde/arm/neon.h`。
3. **`main.cpp`**（仿真分支）：
   - 改用 `AdultSize` 场地
   - 创建 `StudioSimCamera`、`Sensor`、`AlwaysPlayGC`
   - 修掉 `camera->stop()` 的空指针
   - 球衣号支持从环境变量读
4. **`SimMock::start()`**：等 `rt/low_state` 有数据后，调用 `ChangeMode(kWalking)`。

验收：`fw_salvador` 能链接成功，`--help` 能正常输出。

### P3 仿真相机（1–1.5 天）

- **`sim/sim_bridge/hywk_cam_shm_bridge.py`**：订阅压缩图像，解码成 1280×720 BGRA，按 `booster_camera::ShmHeader` 格式写进共享内存，然后 `sem_post`。
- **`camera/studio_sim/`**：新增一个 `CameraConnector`，从共享内存读图，填好 `data_bgra`、内参和 `timestamp_us`，深度全部填 0。

验收：rerun 里能看到 `image/rgb`；帧率不低于渲染帧率；端到端延迟写进日志。

### P4 ONNX 检测后端（1–1.5 天）

- **新增 `vision/booster_vision/ort/impl.{h,cpp}`**，类名 `YoloV8DetectorORT`，接口和 TensorRT 版相同：
  - `PreProcess`：照搬原代码，只改两处——通道顺序改 RGB（编译开关可切回）、超出图像的行补零
  - `PostProcess`：逐字复用，保留 0.2 阈值、球单独做 NMS、NMS 参数 0.25/0.4、丢弃小于 3 像素的框
  - 模型路径从 `HYWK_DET_MODEL` 读，默认 `/root/workspace/hywk/models/s1_720v2_best.onnx`
- **离线等价性**：写一个小工具 `ort_det_check`，在 `sim_720p_v2` 的 200 张验证图上和 `firmware_equiv.py`、Ultralytics 的结果对比，要求类别一致、IoU 大于 0.9。
- **补测两项**：
  - 贴顶黑边验证集上的 Ball AP（s1_720v2 还没测过，S1 测过）
  - RGB 和 BGR 输入的 Ball AP 差距
- **测速**：CPU 上 yolov8s 640 预计每帧几十毫秒。超过 100 ms 的话，备选是换 yolov8n，或者把推理放到能用 GPU 的 `hywk-train` 里。

验收：形状、类别、NMS 与 `firmware_equiv.py` 一致；模型文件就是 `s1_720v2_best.onnx`。

### P5 运动和传感器联调（1–2 天）

- 核对 `Sensor` 收到 22 个关节，头部 yaw/pitch 的索引正确。
- 核对 `Move` 和 `RotateHead` 在仿真里生效，速度上限合理。
- 核对摔倒后的 `GetUp` 流程。
- 用真值标定相机高度和俯仰：把球放在已知位置，比较固件投影出的地面坐标和物理真值。

### P6 闭环验收（2–3 天）

场景：1 台 K1 + 1 个球，`AlwaysPlayGC`，策略 `robocup`。

新增 `sim/tools/gt_compare.py`：订阅 `physics_state` 作为真值，和固件日志里的球、自身定位对比。

验收门槛（沿用 `docs/06` 6.3，并加定位）：

| 项目 | 门槛 |
| --- | --- |
| 球在 3 m 以内时，检测与 `/soccer/sim/vision/detections` 对比的召回 | 不低于 0.9 |
| 球在 3 m 以内时，视觉球位置和真值的距离误差 | 小于 0.3 m |
| 自身定位误差 | 小于 0.5 m / 15° |
| 只用视觉，走到球旁 0.5 m 以内 | 复位 5 次，成功不少于 4 次 |
| 连续运行 10 分钟 | 可用内存不低于 3 GB，机器不卡 |

### P7 可选扩展

- 多机场景 `football_match_pitch_6_K1`：每台机器人一个固件实例，要处理队内 UDP 通信和 DDS 的隔离。
- 推理放到 GPU 上。
- 用 TORSO-21 和真机数据训 S2，降低仿真到真实的差距。

整体估计 10–14 个工作日，其中 P1 受网速影响最大。

## 6. 启动顺序（计划）

内存规则和 `docs/06` 第 2 节相同：可用内存低于 3 GB 就停相机渲染。

1. 停 `hywk-train`（如果在跑）。
2. 写心跳：`~/.VirtualRobots/67qsi/.simulator-owner/heartbeat`。
3. 检查 `robot_k1.basset` 相机仍是 1280×720；不是就重跑 `vision-train/scripts/patch_robot_camera.py`。
4. `docker start 67qsi-k1`。
5. 宿主机 `booster-camera-renderer --fps 5 --allow-software-gl`，物理端口和相机端口按 `docker port` 现查。
6. 容器内：相机 shm 桥 → `fw_salvador`（`HYWK_DET_MODEL`、`NAO_TFLITE_PATH`）。
7. 可选：宿主机 rerun、容器内 `gt_compare.py`。

每一步之后看 `free -h`。不要同时开五个 `robot_process` 和这份固件。

## 7. 风险

| 风险 | 影响 | 应对 |
| --- | --- | --- |
| 预编译的 SDK 和 ROS 自带的 FastDDS 2.6 ABI 不匹配 | 编过了也跑不起来 | P1 先编一个只调用 `B1LocoClient::Move` 的最小程序验证 |
| TFLite 源码编译太慢或失败 | 场地边线检测起不来 | 退路：把场地边线模型转成 ONNX，`TFLiteExecuter` 改用 ORT 实现 |
| 仿真比实时慢，导致里程计和跟踪漂移 | 定位漂、追球不稳 | P0 先测实时率；必要时降低渲染帧率 |
| 验证集和训练集来自同一批采集，0.941 偏乐观 | 闭环达不到门槛 | 以 P6 的闭环结果为准 |
| Studio 重启后还原相机补丁 | `PreProcess` 对 320×240 直接 `exit(1)` | 启动脚本里检查分辨率，不对就停下 |
| 只有 CPU，帧率偏低 | 视觉周期 >100 ms | 换 yolov8n，或把推理放到 GPU 容器 |
| 采数据 / 闭环时机器卡死 | 进度中断 | 第 6 节的启动顺序和内存规则 |

## 8. 新增和修改的文件

全部在 `sim/` 下，`deploy/` 不动：

```text
sim/Firmware-Salvador/
  CMakeLists.txt, booster_sdk.cmake, sim_toolchains.cmake   改
  main.cpp, sim_mock/sim_mock.cpp                           改
  camera/studio_sim/                                        新
  vision/booster_vision/ort/, detector.cpp, config.h        新/改
  camera/pub_sub/image.h, vision/base_detector.h,
  vision/integral_image.cpp                                 SIMDe
  toolchains/StudioSim.Dockerfile                           新
sim/sim_bridge/hywk_cam_shm_bridge.py                       新
sim/tools/gt_compare.py, sim/run_studio_sim.sh              新
```

模型文件复制（不改训练产物）：

```text
~/.VirtualRobots/67qsi/workspace/hywk/models/s1_720v2_best.onnx
← vision-train/exports/s1_720v2_best.onnx
```

## 9. 开工前三项默认

这三项先按推荐默认值执行。要改再说。

1. **输入通道顺序**：仿真里改成 RGB，和训练保持一致。另一种是保持固件原样送 BGR，再按 BGR 重新训练模型。
2. **推理设备**：先用 CPU 跑 ORT。GPU 留作后备。
3. **场地边线模型**：先尝试从源码编译 TFLite。不行再改成 ONNX。

## 10. 下一步

计划到此为止。（2026-11-19 更新：已执行到 P5，见第 11 节；P6 未完成。）原计划的开工顺序：

1. 停 `hywk-train`，按第 6 节只开容器和 5 帧相机。
2. 核对相机分辨率、内参、SDK 关节话题。
3. 开始 P1 构建镜像。

## 11. 实施进展（2026-11-19）

方案批准后按 P1→P5 实施。本节记录实际做了什么、验收结果，以及和第 2、5 节的差异。完整命令见 `docs/00` 第 23 节，代码改动见 [patches/2026-11-19-studio-sim.patch](patches/2026-11-19-studio-sim.patch)。

### 11.1 已完成的阶段

**P1 构建镜像 `hywk-sim-build:latest`**（`sim/Firmware-Salvador/toolchains/StudioSim.Dockerfile`）：

- 基础镜像 `virtual-robot:0.9.8-alpha-humble`，apt 装 `libopencv-dev`（4.5.4）、`libeigen3-dev`、ninja。
- Boost 1.89 源码编译 `program_options` / `filesystem` / `serialization` 三个库。
- loguru 2.1.0 编成 `libloguru.a`。
- rerun 0.23.3：官方 `rerun_cpp_sdk.zip` **不是**预编译 SDK，只有 C 库和头文件，C++ 部分要对着 Arrow 编。按 SDK 自带的 `download_and_build_arrow.cmake`（固定 Arrow 18.0.0），用 `-DARROW_COMPUTE=OFF -DARROW_IPC=ON` 编静态 Arrow，再 `-DRERUN_DOWNLOAD_AND_BUILD_ARROW=OFF` 编 SDK。
- onnxruntime 1.20.1（官方 x64 CPU 包）、SIMDe 0.8.2。
- TFLite 用仓库自带的 `vision/tflite/x64` 预编译 `.a`（**不需要**按第 5 节从源码编），按 `tfliteexecuter` 期望的 `tensorflow/lite/...` 布局补了头文件。
- Booster SDK、FastDDS 2.6、foonathan 0.7.1 从镜像自身拷进 `/opt/hywk-sysroot`。

> 事故记录：第一次构建用了 `-j$(nproc)`=32 路并行编 Boost/Arrow，15 GB、0 swap 的机器被拖死并重启（2026-11-17）。之后固定 `-j8`，并用 `docker build -m 8g --memory-swap 8g`，超限只会 OOM 掉构建容器，不会拖死桌面。

**P2 编译适配**：`cmake -DSIMULATION_MODE=ON -DROBOT_MODEL=k1 -DCAMERA_MODEL=studio_sim -DDETECTOR_BACKEND=ort` 配置通过，`fw_salvador` 链接成功，`--help` 输出 6 个选项、退出码 0。

**P3 仿真相机**：`camera/studio_sim/` + `sim/sim_bridge/hywk_cam_shm_bridge.py`。实测容器内 1280×720、渲染 5.0 fps，桥接 4.5 fps，解码 4 ms、写共享内存 3.4 ms。

**P4 ONNX Runtime 检测后端**：`vision/booster_vision/ort/`。离线验收用 `ort_det_check` 跑 `sim_720p_v2` 的 200 张验证图，再和 `firmware_equiv.py`（同一模型、RGB、同一套前/后处理）比对：

| 项目 | 结果 |
| --- | --- |
| 图片 | 200 |
| C++ 检测框 | 1140 |
| 类别多重集差异 | 0 |
| 检测集合差异 | 0 |
| IoU（最小 / 平均） | **1.0000 / 1.0000** |

注意这个对照的独立性有限：`firmware_equiv.py` 和 C++ 后端是同一套预处理/后处理的两种实现，1.0000 说明「C++ 与 Python 重写一致」，不等于和训练侧（Ultralytics letterbox）或 TensorRT 一致。方案第 5 节 P4 要求的两项补测（`s1_720v2` 贴顶黑边 Ball AP、RGB/BGR 输入差距）和 CPU 单帧耗时还没做。

**P5 运动与传感器联调**：`fw_salvador` 在 `67qsi-k1` 里跑起来，`rt/low_state` 的 `serial=22`、`parallel=0`，`SimMock` 成功 `ChangeMode(kWalking)`，运动循环 5 ms；策略日志出现 `Kickoff done` 和 `new Role`；物理真值显示机器人从 `(-5.0, 4.97)` 走到 `(-4.27, 4.77)`，`Move`/`RotateHead` 生效；摔倒后 `GetUp` 流程也跑过一次。

**深度接入与闭环（2026-11-19 晚补做）**：上一轮定位一直是 `(0,0,0)`，根因是 `CamUtils::project` 在 `cam_pose.plane` 为空时直接返回 `nullopt`——深度填 0 → RANSAC 没有平面 → 所有特征被丢弃 → 定位永不初始化。把仿真里**本来就有**的 `/rgbd_camera/depth/image_raw`（5 Hz、mono16 1280×720）接进共享内存后：

- 共享内存帧变成 48 字节头 + `bgra\0` + BGRA + uint16 深度，桥和 `studio_sim_camera.cpp` 同步改。
- 干净出生点（球 `(0,0)`、机器人 `(-5.0, 4.97)`）下，定位第 2 帧初始化到 `(-5.08, 4.73)`，**初始误差约 0.25 m**。
- 闭环成立：机器人在 15 s 内跟到球旁（`ball_rel` 到 0.08 m），球召回 75/75。
- 新增 `sim/tools/record_truth.py`（physics websocket 真值）和 `sim/tools/gt_compare.py`（trace vs 真值）。15 s 窗口：自定位 mean 0.85 m / p90 1.43 m；球绝对位置 mean 1.05 m；球距离误差随距离近似线性（2 m 内 0.59 m、6–9 m 1.87 m）。**仍未达到 P6 的 0.5 m / 0.3 m 门槛**，下一步是相机高度/俯仰与投影的标定。

### 11.2 实施中发现并修复的问题（原方案未列）

| # | 问题 | 位置 | 处理 |
| --- | --- | --- | --- |
| 12 | `PostProcess` 里 `continue` 跳过了 `data += dimensions`，遇到边界框后指针错位，随机漏掉一半检测 | `ort/impl.cpp` | 改成 `row = data + i * dimensions` 按行索引 |
| 13 | `Sensor` 析构无条件 `channel_subscriber_odo->CloseChannel()`，但该订阅在构造函数里是注释掉的 → 退出时段错误 | `sensor/sensor.cpp` | 加判空 |
| 14 | 仿真 `low_state` 是 `serial=22, parallel=0`，原代码两个数组都按 22 读 → 回调线程越界段错误 | `sensor/sensor.cpp` | 按消息实际长度读 |
| 15 | 里程计区间 `from > to` 时循环走过 `end()`，视觉线程 200% CPU 卡死 | `sensor_pub_sub.cpp` | 反向区间直接返回，另加 10 万次上限 |
| 16 | 渲染器的 `header.stamp` 是仿真秒（1.58e10 µs），固件 `time_us()` 是 epoch µs，里程计查不到 | 相机桥 | 共享内存里写收帧时的墙钟时间 |
| 17 | `ROBOT_SUBMODEL` 为空时 `if(${ROBOT_SUBMODEL} STREQUAL ...)` 直接报错；toolchain 里设 `CMAKE_SYSTEM_NAME` 后 CMake 不再找 `/usr/lib/x86_64-linux-gnu/cmake/opencv4` | `CMakeLists.txt`、`sim_toolchains.cmake` | 变量加引号；设 `CMAKE_LIBRARY_ARCHITECTURE` |
| 18 | `tfliteexecuter` 链 `-lclog`，但 x64 预编译包没有 `libclog.a` | `tflite_sysroot.cmake`、`tfliteexecuter/CMakeLists.txt` | 有才链 |
| 19 | `ball_tracker.cpp` 包含了 TFLite 内部头 `kernels/internal/compatibility.h`，但没用到，x64 头文件也没有 | 删除 |
| 20 | 路径写死 `/home/booster/{logs,etc/...}` | `logging.cpp`、`config.h` | `HYWK_LOG_DIR`、`HYWK_DET_MODEL`、`NAO_TFLITE_PATH` |
| 21 | 没有 rerun viewer 时 `connect_grpc(...).exit_on_failure()` 会退出 | `logging.cpp` | `HYWK_RERUN_ONLINE=0` 时改写文件流 |
| 22 | `main.cpp` 里相机线程先于 `Sensor` 启动，开头几百帧因没有 IMU 状态被丢弃 | `main.cpp` | 先建 `Sensor` 再 `camera->start()` |
| 23 | Ctrl+C 后卡死：视觉线程阻塞在 `image_subscriber.next()`，`join()` 永远不返回 | `main.cpp` | 停相机后往 `images` 发一个空帧哨兵，视觉循环见 `running==false` 即退出 |
| 24 | `~TeamComNetwork` 里 sender 线程阻塞在 `broadcast.next()`，析构时 join 挂死 | `tc_network.h` | `shutdown` 改 atomic，析构时 publish 一条哑数据唤醒 sender |
| 25 | `~ParameterTuner` 里 `close()` 不能唤醒阻塞在 `accept()` 的线程 | `parameter_tuner.cpp` | 先 `shutdown(fd, SHUT_RDWR)` 再 `close()` |
| 26 | `~Camera` 时 `cam_thread` 仍是 joinable → `std::terminate`（SIGABRT） | `camera.cpp` | `stop()` 里 join 采集线程 |

### 11.3 未完成 / 已知阻塞

- **定位精度不够**：定位已经能初始化并跟踪（初始 0.25 m），但 15 s 窗口 mean 0.85 m / p90 1.43 m，未达 0.5 m 门槛；球绝对位置 mean 1.05 m，未达 0.3 m。球距离误差随距离近似线性增长，先要标定相机高度/俯仰和投影（方案 P5 第 4 条）。
- **球偶尔丢失**：15 s 窗口召回 75/75，但 75 s 窗口只有 48%；机器人走远/球出界时检测不到，需要看检测阈值和球在画面中的尺寸。
- `sim/tools/gt_compare.py` 没写；P6 的 10 分钟稳定性、内存 ≥3 GB 门槛没测。
- P0 的接口清单只做了一部分：容器里有 `/low_state`（serial=22、parallel=0）、`/odometer_state`、`/fall_down`；**深度话题是有的**：`/rgbd_camera/depth/image_raw` 5 Hz、mono16 1280×720、非零占比 100%（min 648 / max 65535 / mean 18735），目前还没接进共享内存。相机内参 1280×720，`k=[649.457, 0, 640, 0, 649.457, 360]`，与 `K1.xml` 的 `fovy=58` 一致。
- 阶段补丁没有按 P1/P2/P3/P4 拆开，只留了一个总的 `docs/patches/2026-11-19-studio-sim.patch`（30 个文件；`team_strategy_debugger/` 的改动是本轮之前就有的，未包含）。

### 11.4 独立子代理验收结论（2026-11-19）

派了一个独立子代理按 P1–P5 自查（不启动容器、只做只读核对 + 离线比对），结论：

| 阶段 | 结论 | 依据 |
| --- | --- | --- |
| P1 镜像 | PASS | `hywk-sim-build:latest`；sysroot 里 rerun 0.23.3 / Arrow 18.0.0 / Boost 1.89.0 / ORT 1.20.1 / TFLite / SDK 齐全 |
| P2 编译 | PASS | `--help` 6 项、exit 0；`ldd` 无 cuda/nvinfer；`deploy/` 无改动；按 compile_commands 对 3 个关键 TU 做 `-fsyntax-only` 通过 |
| P3 相机 | 部分 | 桥 4.99–5.01 fps、decode 3.5 ms / write 3.3 ms；但方案要求的「端到端延迟写进日志」没做 |
| P4 检测 | PASS | 200 张 / 1140 框 / 类别差异 0 / IoU min=mean=1.0000；两次产出的 jsonl 逐字节相同 |
| P5 运动 | 部分 | ChangeMode 成功、双循环启动、trace 5 fps；但 robot/ball 全 0/nan，真值 pose 在边线外（y≈5.0，场地半场 4.5） |

子代理指出的、本次未处理的点：

1. 视觉每秒统计用的是 `LOG_F(1, ...)`，默认级别下被吞掉，运行时看不到 fps/耗时；应提升到 INFO 或加环境变量开关。
2. P3 的端到端延迟日志没写。
3. P4 两项补测（`s1_720v2` 贴顶黑边 Ball AP、RGB/BGR 输入差距）和 CPU 单帧耗时还没做。
4. 优雅退出（Ctrl+C → `camera->stop()` → 线程 join）当时没有验证；**2026-11-19 17:38 已补测**：修掉 4 处阻塞后，SIGINT 后打印 `All threads joined` 并正常退出（见第 2 节 23–26 行）。
5. 编译参数里还残留 `/l4t/targetfs/...` 的死 include 路径（来自上游 `vision/CMakeLists.txt`），不影响 x86 构建，可以清掉。

### 11.5 深度接线的遗留问题（2026-11-19 夜）

最后一轮复测时发现：容器重启后 `/rgbd_camera/depth/image_raw` 会整帧返回 `65535`（无效值），而桥只判断「收到过深度」，于是把一帧全无效的深度一直复用；`RANSAC` 因此没有平面，定位又退回 `(0,0,0)`。

已做（不需要跑仿真）：

- 桥增加**新鲜度检查**：超过 1 s 没有新深度就把 header 的 `depth_step` 写成 0，固件侧据此把深度留 0，不会拿旧帧当有效几何。
- 修正两处深度 `stride`：`htwk_vision.cpp` 的 `estimate_plane_ransac` 和 `ball_tracker.cpp` 的深度采样从 `Image::WIDTH` 改成 `Image::DEPTH_WIDTH`（当前都是 1280，换 realsense 配置才有区别）。
- 更新桥的文档字符串（原来还写着 32 字节头、没有深度）。

复测结论：`65535` 是**瞬时**的——渲染器还没完全起来时深度整帧无效；等 10 s 后同一话题是 `min 1481 / max 65535 / 59% 像素有效`。所以启动脚本/验收里要等第一帧有效深度再跑固件。

同一次复测还暴露并修掉了两个自己引入的问题：

- 我给 RANSAC 平面加的「内点数」校验用错了坐标系：`estimate_plane_ransac` 拟合的是它自己的世界系（x=cam_z, y=-cam_x, z=-cam_y），我按相机系算内点，结果合法平面也判 0 内点、定位又回到 0。已改成同一坐标系，复测 `inliers=13984, ok=1`。
- 平面 gate 现在要求 `|c| >= 0.80`（水平）且到相机距离在 `cam_h ± 0.10`，斜面/墙面会被拒绝；平面无效时保留上一帧好平面最多 1 s。

**场地坐标系差 180°**：同一时刻固件定位在 `(-5.60,-2.96)`，MuJoCo 真值在 `(6.02, 2.52)`——几乎是取反。也就是说仿真的出生半场与固件「己方半场 = -x」的约定相反，直接比位置会得到 10 m 以上的假误差。`gt_compare.py` 增加 `--align`，用最小二乘刚体变换（旋转 + 平移，不含缩放）把两边对齐后再算残差：

```text
aligned rigid transform: rot +161.6 deg t=(-0.45,+1.92)
aligned self error [m]: mean 0.813  p90 1.738  max 1.961
```

也就是说扣掉坐标系约定后，自定位残差约 0.8 m（p90 1.74 m），仍未达 0.5 m；下一步是先把两侧半场约定对齐（GC/出生点），再标定相机高度/俯仰。

### 11.6 静态检查（2026-11-19 夜，不跑仿真）

在 build 镜像里按 `compile_commands.json` 的原始参数对 4 个关键 TU 加 `-Wall -Wextra` 做 `-fsyntax-only`：

```text
main.cpp                        rc 0
camera/studio_sim/...cpp        rc 0
sensor/sensor.cpp               rc 0
vision/booster_vision/ort/impl.cpp  rc 0（一个 unused 变量，已删）
```

剩下的告警都是上游代码里的 `-Wmissing-field-initializers`（`tc_data.h`、`sensor.cpp` 的 `Odometer` 聚合初始化），不是这次移植引入的。

`gt_compare.py` 的球指标也改严了：原来只有“有球输出”的比例（75/75），现在同时给“球误差 < 0.3 m 的比例”——同一份 trace12 是 **5/75 = 6.7%**，比“召回 100%”诚实得多。

### 11.7 结论（2026-11-19）

按本文实施到的状态：

- **完成**：x86 构建链路（镜像 + `/opt/hywk-sysroot` + `fw_salvador`）、仿真相机（RGB+深度）与共享内存桥、ONNX Runtime 检测后端（200 张离线等价验收 PASS）、SIMDe/TFLite/Boost/rerun 适配、`deploy/` 未动；在 `67qsi-k1` 里跑通了「相机 → YOLO → 地面位置 → 策略 → 走路」：定位初始化误差 0.25 m，机器人从出生点走到球旁（`ball_rel` 0.08 m，全程约 12 m），摔倒后 `GetUp`、`Kickoff done`、角色分配都发生过。
- **未达 P6 数值门槛**：扣掉两侧 180° 坐标系约定后，自定位残差 mean 0.81 m / p90 1.74 m；球绝对位置在 `<3 m` 时只有 6.7% 的帧误差 `<0.3 m`。原因与后续步骤见 11.3/11.5/11.6，主要是半场约定对齐、相机高度/俯仰标定、以及球框到地面点的几何。
- 运行时已全部停止（容器、渲染器、桥、固件），代码与文档已留档；下次继续从 11.3 的「定位精度」开始。
