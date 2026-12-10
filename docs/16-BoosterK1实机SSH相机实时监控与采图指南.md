# 16 · Booster K1 实机 SSH 相机实时监控与采图指南

> 本文档面向通过 **SSH（无线 WLAN 或有线网线）连接 Booster K1**，在**主机（本电脑）上实时查看 K1 相机画面与机器人状态（里程计、IMU 姿态、头部关节角）**，同时在主机端按键/点击完成高清原图拍照采集与数据回传。
> 配套工具已构建在仓库 `tools/` 目录下并在本电脑完成本地回环验证，可开箱即用。

---

## 一、架构与现状说明（为什么不能直接跨机 `ros2 topic echo`）

1. **K1 机载相机话题现状（实机已验证）**：
   - K1 开机默认运行 `booster_camera` 与 `cam_stream_receiver_ros2`，发布以下常用话题：
     - `/boostercamera/head/rgb`（头部彩色图像）
     - `/boostercamera/head/rgb/camera_info`
     - `/boostercamera/head/depth`（深度图）
     - `/boostercamera/head/combine/rgb`
     - `/booster_video_stream`
     - `/yolo_detection_server/detection_results/vis`（机载检测叠加画面）
     - 同步遥测：`/odometer_state`（`booster_interface/msg/Odometer`）、`/low_state`（`booster_interface/msg/LowState`）、`/joint_states`。
2. **直接跨机 ROS2 看图的三道坑**：
   - **FastDDS 网段白名单限制**：K1 上 `/opt/booster/BoosterRos2/fastdds_profile.xml` 仅放行 `127.0.0.1` 与 `192.168.125..128.101`，默认不会向 `192.168.20.x`（无线）或 `192.168.10.x`（有线）广播图像。
   - **无线带宽压力**：未经压缩的 `1280×720` RGB 图在 `30 FPS` 下约 `66 MB/s`，直接跨 Wi-Fi 传输极易卡顿掉帧。
   - **本电脑 Python 环境冲突（已实查）**：本电脑 `~/.local/lib/python3.10/site-packages/` 装有 `numpy 2.2.6`，与系统 `/opt/ros/humble` 自带的 `cv_bridge` / `cv2 4.5.4` 存在 ABI 冲突（直接 `import cv2` 会报 `_ARRAY_API not found`），需加 `PYTHONNOUSERSITE=1` 隔离。

因此推荐采用 **方案 A（SSH 隧道 + 机载轻量 MJPEG 实时推流 + 原图本地/机载双存）**：
- 预览流在 K1 端缩放到 `640px` 宽以低带宽 MJPEG 推送到主机浏览器或本机 OpenCV 窗口；
- 拍照时在 K1 端以**原始全分辨率（本机实测 `544×448`；ZED2 机型为 `1280×720`）**直接落盘，并记录同帧位姿/IMU/头角元数据 `meta.jsonl`（也支持主机端同步镜像保存）。

### 1.3 实机相机型号与分辨率实查结论（2026-12-10）

已在实机 `192.168.10.102` 实查确认：
- **相机硬件类型**：`/opt/booster/perception_info.yaml` 显示 `Camera: BoosterMipi`（固件 `v1.1.0`），即内置于头部的 **X5 / MIPI 双目立体视觉模组**（`lsusb` 下无外接 USB 相机，非 ZED2i/RealSense）。
- **图像链路**：头部 X5 模组（`192.168.127.10`）运行 `cam_rectify_stream.service` → 主控 Orin 上 `cam_stream_receiver_ros2` 提取左目发 `/boostercamera/head/rgb`（**`544×448`, `nv12`**）并用 `stereo_k1_v1.0.0.trt` 算深度发 `/boostercamera/head/depth`。
- **分辨率是否可改**：**常规运行下不可调高，固定为 `544×448`**（`cam_stream_receiver_ros2` 无分辨率参数、`booster_camera.launch.py` 与 `/opt/booster/vision.yaml` 内外参及深度引擎均绑定 `544×448`，且 X5 模组侧 `booster_x5_manager.sh --head check` 实查 `start_high_resolution_camera.service` 为未安装）。后续对接 `Firmware-Salvador` 时直接使用其 `CAMERA_MODEL=booster_camera`（`544×448`）分支即可匹配。

---

## 二、本电脑端已构建的配套工具与环境检查

### 2.1 本仓库已构建脚本清单

| 脚本路径 | 运行位置 | 作用 |
| :--- | :--- | :--- |
| [tools/k1_cam_live_capture.py](file:///home/ibiruai/hywk-k1/tools/k1_cam_live_capture.py) | K1 机载端 | 订阅 ROS2 图像与 `/odometer_state`、`/low_state`、`/joint_states`，开启 HTTP `:8790` 实时监控网页与 MJPEG 流，支持网页/快捷键/自动间隔存高清原图 |
| [tools/launch_k1_cam.sh](file:///home/ibiruai/hywk-k1/tools/launch_k1_cam.sh) | 本电脑 | 一键 `scp` 上传脚本到 K1，建立 `ssh -L 8790:127.0.0.1:8790` 端口转发并在 K1 拉起服务 |
| [tools/pc_k1_cam_viewer.py](file:///home/ibiruai/hywk-k1/tools/pc_k1_cam_viewer.py) | 本电脑 | 桌面端 OpenCV 实时看图与遥测 HUD 弹窗（内置 `PYTHONNOUSERSITE=1` 自避冲突），支持按 `Space` 让 K1 拍照并同步拉取一份原图到本电脑指定目录 |

### 2.2 本电脑必要的环境准备（一次性检查/构建）

1. **验证本电脑 ROS2 + OpenCV 环境正常（绕过用户级 `numpy 2.2.6` 冲突）**：
   ```bash
   source /opt/ros/humble/setup.bash
   PYTHONNOUSERSITE=1 python3 -c "import numpy, cv2, rclpy, cv_bridge; print('OK:', numpy.__version__, cv2.__version__)"
   # 期望输出：OK: 1.21.5 4.5.4
   ```
2. **如需后续使用原生 `rqt_image_view` 跨机看压缩图（方案 B 才需要）**：
   本电脑已装 `ros-humble-rqt-image-view` 与 `rviz2`，但尚未安装压缩传输插件；若需用压缩话题可补充安装：
   ```bash
   sudo apt update && sudo apt install -y ros-humble-image-transport-plugins
   ```
3. **给脚本确认可执行权限**：
   ```bash
   cd /home/ibiruai/hywk-k1
   chmod +x tools/k1_cam_live_capture.py tools/pc_k1_cam_viewer.py tools/launch_k1_cam.sh
   ```

---

## 三、第 1 步：SSH 连接 K1 并核查相机话题

### 3.1 确认网络连接

- **无线连接（推荐带轮/走动采图时使用）**：确保电脑与 K1 同在一个 Wi-Fi 下（如此前实测：`booster@192.168.20.243`）。
  ```bash
  ping -c 2 192.168.20.243
  ssh booster@192.168.20.243 "hostname && ip -br addr"
  ```
- **有线直连备用**：若换用网线直连 `192.168.10.102`，确保本机有线网卡在 `192.168.10.0/24`（仅需设置一次）：
  ```bash
  nmcli connection modify "有线连接 1" ipv4.method manual ipv4.addresses 192.168.10.200/24 ipv4.never-default yes
  nmcli connection up "有线连接 1"
  ssh booster@192.168.10.102 "hostname"
  ```

### 3.2 在 K1 上检查相机话题与分辨率

```bash
ssh booster@192.168.20.243
source /opt/ros/humble/setup.bash

# 1. 列出所有图像/相机话题
ros2 topic list | grep -iE "image|camera|rgb|video|vis"

# 2. 检查主相机话题的发布者 QoS（确认是 RELIABLE 还是 BEST_EFFORT）
ros2 topic info /boostercamera/head/rgb --verbose

# 3. 查看分辨率与编码格式（只看前 20 行避免打印像素数组）
timeout 4 ros2 topic echo /boostercamera/head/rgb --once | head -n 20
```

> **记录确认（已在实机 `192.168.10.102` 核查验证）**：
> - 本台 K1 上 `/boostercamera/head/rgb` 实测为 `sensor_msgs/msg/Image`，`Reliability: RELIABLE`、`Durability: VOLATILE`，分辨率为 **`width: 544, height: 448`**，编码为 **`nv12`**（[tools/k1_cam_live_capture.py](file:///home/ibiruai/hywk-k1/tools/k1_cam_live_capture.py) 已内置 `nv12` 解码）。
> - 如果要看压缩图或检测叠加图（如 `/yolo_detection_server/detection_results/vis`），用 `ros2 topic info` 确认类型是否为 `CompressedImage`。
> - 若没有看到任何相机进程，检查 `ps aux | grep -E "booster_camera|cam_stream"`，确保未误停官方感知服务。

---

## 四、第 2 步：启动实时监控与拍照采集（推荐方案 A）

### 4.1 一键启动（本电脑单条命令）

在本电脑打开一个终端运行（参数依次为：`K1_IP`、`批次名`、`相机话题`）：

```bash
cd /home/ibiruai/hywk-k1
bash tools/launch_k1_cam.sh 192.168.20.243 20261210_k1_batch1 /boostercamera/head/rgb
```

脚本会自动完成：
1. 将 `tools/k1_cam_live_capture.py` 上传到 `booster@192.168.20.243:~/k1_cam_live_capture.py`；
2. 建立 SSH 端口转发隧道（本机 `127.0.0.1:8790` ↔ K1 `127.0.0.1:8790`）；
3. 在 K1 上拉起监控服务（终端里也可以直接按 `Enter` / `空格` 拍照、`a` 开关自动连拍、`q` 退出）。

> **如果采的是压缩话题或 `sensor_data`（BEST_EFFORT）QoS**：
> 可直接 SSH 上 K1 手动启动并加上对应参数（在另开终端用 `ssh -N -L 8790:127.0.0.1:8790 booster@192.168.20.243` 做转发）：
> ```bash
> source /opt/ros/humble/setup.bash
> source /opt/booster/BoosterRos2Interface/install/setup.bash
> python3 ~/k1_cam_live_capture.py \
>   --topic /boostercamera/head/rgb \
>   --qos sensor_data \
>   --tag 20261210_k1_batch1 \
>   --preview-width 640 \
>   --preview-quality 75
> ```
> 若需要无损 PNG 存盘，追加 `--png`。

### 4.2 在本电脑查看实时画面与操控拍照（二选一）

#### 方式 1：浏览器实时看板（最简单，零弹窗依赖）

直接在本电脑浏览器打开：
```text
http://127.0.0.1:8790
```
界面实时显示：
- **左侧**：640px 流畅 MJPEG 实时画面；
- **右侧状态栏**：话题名、**原图分辨率**、**相机实时 FPS**、**里程计 `(x, y)`**、**IMU `yaw / pitch / roll`**、**头部实测/目标 `(yaw, pitch)`**、已保存张数；
- **采图操作**：点 **「📸 拍一张」** 或按键盘 **`Space`** 立即存一张全分辨率原图；点 **「▶ 开启连拍」** 按设定间隔（默认 `1.2 s`）自动拍。
- **头部云台控制**：直接用电脑键盘方向键 **`↑`（抬头）/ `↓`（低头）/ `←`（左转）/ `→`（右转）** 或点击网页方向按钮调整头角，按 **`R` / `0` /「回正」** 归零（可在右侧调单步弧度，默认 `0.08 rad ≈ 4.6°`，限位自动保护在 `yaw ±0.95 rad, pitch -0.25~0.70 rad`）。

#### 方式 2：本电脑 OpenCV 桌面窗口 + 自动镜像落盘到本地

在本电脑另开一个终端执行（不加 `--local-save` 则只存 K1；加上 `--local-save` 会在按 `Space` 拍照时**顺便把原图直接保存到本电脑**）：

```bash
cd /home/ibiruai/hywk-k1
python3 tools/pc_k1_cam_viewer.py \
  --url http://127.0.0.1:8790 \
  --local-save vision-train/data/k1_real/20261210_k1_batch1/images
```

窗口快捷键：
- **`Space` / `s`**：触发 K1 保存高清原图（并同步下载到 `--local-save`）；
- **方向键 `↑↓←→`（或 `i/k/j/l`）**：控制头部抬头/低头/左转/右转；
- **`r` / `0`**：头部回正 `(0, 0)`；
- **`a`**：开启 / 暂停 K1 定时自动连拍；
- **`q` / `Esc`**：退出窗口。

### 4.3 在实时视角中叠出机载视觉模型检测框（已实机验证）

K1 机载 `/home/booster/Workspace/robocup_demo` 内置足球检测模型（默认 `best_digua_second_10.3.engine`，支持 `Ball / Goalpost / Person / LCross / TCross / XCross / PenaltyPoint / Opponent / BRMarker` 9 类，约 `30 FPS` 推理并发布 `/booster_soccer/detection`）：

1. **在 K1 上拉起足球视觉节点**（⚠️ 注意：上游 `vision_node.cpp:182-183` 在 `save_data:=false` 时会空指针崩溃，**必须传 `save_data:=true save_depth:=false save_fps:=1`**，同时 `show_det:=false` 避免无头环境弹窗）：
   ```bash
   ssh booster@<K1_IP> "
   source /opt/ros/humble/setup.bash
   source /home/booster/Workspace/robocup_demo/install/setup.bash
   cd /home/booster/Workspace/robocup_demo
   nohup ros2 launch vision launch.py vision_config_path:=/home/booster/Workspace/robocup_demo/src/vision/config sim:=false save_data:=true save_depth:=false save_fps:=1 show_det:=false > ~/vision_node.log 2>&1 < /dev/null &
   "
   ```
2. **视角效果**：`k1_cam_live_capture.py` 会自动订阅 `/booster_soccer/detection`（也兼容 `/yolo_detection_server/detection_results`）并在网页实时画面上画出检测框、类别名、置信度与估算距离（按键 **`B`** 或点击 **「🔲 检测框」** 随时开关显示）；**按 `Space` 存盘的图片仍保持干净无框原图**，同时把同帧检测框记录进 `meta.jsonl`。
3. **用完关闭视觉节点**：`ssh booster@<K1_IP> "pkill -x vision_node"`（如需清理其顺带记录的日志图：`rm -rf ~/Workspace/vision_log/*`）。

---

## 五、第 3 步：配合遥控/SDK 调头低头拍各角度数据

采脚下球、角点、对手等样本时（场景配比见 [13-BoosterK1实机场地采图与微调训练指南.md](13-BoosterK1实机场地采图与微调训练指南.md#L342-L353)），可同时通过遥控手柄或另开一个 SSH 终端用 `B1LocoClient` 调整 K1 头部俯仰/偏航角：

```bash
ssh booster@192.168.20.243 "FASTRTPS_DEFAULT_PROFILES_FILE=/opt/booster/BoosterRos2/fastdds_profile_udp_only.xml python3 - << 'EOF'
import time
import booster_robotics_sdk_python as sdk

sdk.ChannelFactory.Instance().Init(0, '')
client = sdk.B1LocoClient()
client.Init()
client.WaitForService(5000, True)

# RotateHead(pitch, yaw)：pitch 正值为低头，yaw 正值为向左转头（弧度）
client.RotateHead(0.55, 0.0)   # 低头看脚前近景球
time.sleep(0.5)
EOF"
```

> **安全提醒**：
> - 低头俯仰建议控制在 `0.0 ~ 0.80 rad`，偏航 `±0.70 rad` 内；
> - 如需让机器人站稳原地采图且不乱走，保持 `kPrepare` 或 `kWalking` 下 `Move(0, 0, 0)`；
> - 严禁裸跑 `deploy/Firmware-Salvador/SetupK1.bash` 或未修改的 `install.bash`。

---

## 六、第 4 步：数据回传与后续接入训练

采图结束后，在 K1 上图片和同帧元信息保存在 `~/k1_capture/<批次名>/`：
- `images/frame_000000.jpg`（全分辨率原图）
- `meta.jsonl`（每张图对应的 `t_us`、分辨率、里程计、IMU 与头角）

在本电脑把全批次目录增量拉回本地：

```bash
mkdir -p /home/ibiruai/hywk-k1/vision-train/data/k1_real
rsync -avP booster@192.168.20.243:~/k1_capture/ /home/ibiruai/hywk-k1/vision-train/data/k1_real/
```

拉回后可直接衔接 [13-BoosterK1实机场地采图与微调训练指南.md](13-BoosterK1实机场地采图与微调训练指南.md#L397-L450) 进行 `s1_720v3` 贴顶预标注与 `labelImg` 精修。

---

## 七、备选方案 B：本电脑原生 ROS2 GUI（`rqt_image_view` / `rviz2`）跨机直连

如果你确实需要在本电脑用原生 `rqt_image_view` 或 `rviz2` 看图像，需做以下两步配置：

1. **放行跨机 FastDDS 传输**：
   - 在本电脑创建 `/tmp/fastdds_pc.xml`（把 `<address>` 换成当前网卡 IP，如无线 `192.168.20.125` 或有线 `192.168.10.200`）：
     ```xml
     <?xml version="1.0" encoding="UTF-8" ?>
     <profiles xmlns="http://www.eprosima.com/XMLSchemas/fastRTPS_Profiles">
       <transport_descriptors>
         <transport_descriptor>
           <transport_id>udp_lan</transport_id>
           <type>UDPv4</type>
           <interfaceWhiteList>
             <address>127.0.0.1</address>
             <address>192.168.20.125</address>
           </interfaceWhiteList>
         </transport_descriptor>
       </transport_descriptors>
       <participant profile_name="pc_dds" is_default_profile="true">
         <rtps>
           <userTransports><transport_id>udp_lan</transport_id></userTransports>
           <useBuiltinTransports>false</useBuiltinTransports>
         </rtps>
       </participant>
     </profiles>
     ```
   - K1 侧若节点也用了限制白名单的 `fastdds_profile.xml`，需在 K1 端起一个带目标网段白名单的转发节点或使用不限制 `interfaceWhiteList` 的 profile；无线场景建议先用 `image_transport` 转成 `compressed` 再跨机看。
2. **在本电脑启动 `rqt_image_view` 或 `rviz2`**：
   ```bash
   source /opt/ros/humble/setup.bash
   export FASTRTPS_DEFAULT_PROFILES_FILE=/tmp/fastdds_pc.xml
   # 若启动任何 Python ROS2 节点（含 rqt），建议加上 PYTHONNOUSERSITE=1 避开 numpy 2.x 冲突
   PYTHONNOUSERSITE=1 ros2 run rqt_image_view rqt_image_view
   ```

---

## 八、常见故障排查

| 现象 | 常见原因 | 解决命令 / 办法 |
| :--- | :--- | :--- |
| **浏览器或客户端一直黑屏、`res=0x0`** | ① 话题 QoS 不匹配（发布者为 `BEST_EFFORT`）；<br>② 订阅了 `CompressedImage` 却没加 `--compressed` | 先在 K1 用 `ros2 topic info <TOPIC> --verbose` 看 `Reliability`；若为 `BEST_EFFORT` 启动时加 `--qos sensor_data`；若是压缩图加 `--compressed` |
| **本电脑运行 Python 报 `numpy.core.multiarray failed to import` / `_ARRAY_API not found`** | `~/.local` 下的 `numpy 2.2.6` 覆盖了系统 `numpy 1.21.5` | 执行命令前加 `PYTHONNOUSERSITE=1`（`tools/pc_k1_cam_viewer.py` 已内置自动处理） |
| **`http://127.0.0.1:8790` 打不开** | `launch_k1_cam.sh` 未开或 `8790` 端口被占用 | 更换端口重试：`K1_CAM_PORT=8791 bash tools/launch_k1_cam.sh 192.168.20.243` |
| **无线画面卡顿掉帧** | 局域网 Wi-Fi 信号波动或预览分辨率偏高 | 启动 `k1_cam_live_capture.py` 时调小预览流：`--preview-width 480 --preview-quality 60`（不影响本地存原图画质） |
| **网页里 `odom` / `rpy` 显示 `N/A`** | 未 `source /opt/booster/BoosterRos2Interface/install/setup.bash` | 确认 `launch_k1_cam.sh` 或启动命令前已 source `BoosterRos2Interface/install/setup.bash` |

---

## 九、每次启动的手动操作清单（速查）

### 9.1 已一次性配好、以后无需重复的工作
- ✅ 本电脑到 K1 的免密 SSH（有线 `192.168.10.102` 与无线 `192.168.20.243`）。
- ✅ 本电脑有线网卡 `192.168.10.200/24` 静态 IP 配置（插上网线即通）。
- ✅ K1 端 Python/OpenCV/ROS2 环境，以及内置 X5 相机开机自启服务。

### 9.2 每次开机/重新采图只需手动做这 4 步

1. **选定连线方式并确认 IP**：
   - 有线调试用 `192.168.10.102`；无线走动采图拔掉网线，确认与 K1 同连 `3000M-EMMC_5G`，使用 `192.168.20.243`。
2. **指定本次「批次名」并一键启动推流**（更换 `<批次名>` 可避免不同场景/光照照片混在同一目录）：
   ```bash
   cd /home/ibiruai/hywk-k1
   bash tools/launch_k1_cam.sh <K1_IP> <批次名> /boostercamera/head/rgb
   ```
3. **在本电脑打开画面并操作采图**：
   - 浏览器打开 `http://127.0.0.1:8790`（或直连 `http://<K1_IP>:8790`），或者另开终端运行 `python3 tools/pc_k1_cam_viewer.py --url http://127.0.0.1:8790 --local-save vision-train/data/k1_real/<批次名>/images`；
   - 手动用遥控手柄移动/转头（或执行 `RotateHead` 调低头角），停稳后按 `Space` 或点「📸 拍一张」。
4. **用完停服务并拉回图像**：
   - 在 `launch_k1_cam.sh` 终端按 `q` 或 `Ctrl+C` 即可自动停止远端推流与 SSH 隧道（若为 `nohup` 后台启动，需手动 `ssh booster@<K1_IP> "kill \$(cat ~/k1_cam_live.pid)"`）；
   - 如未开启 `--local-save`，拉回图像到本机：
     ```bash
     rsync -avP booster@<K1_IP>:~/k1_capture/ /home/ibiruai/hywk-k1/vision-train/data/k1_real/
     ```

> **异常前提提醒**：正常开机相机驱动会自启；仅当你此前手动停过 K1 官方感知服务（`booster_camera` / `cam_stream_receiver_ros2`）跑自研固件时，采图前需先恢复该服务或重启机器人。

---

## 十、实机联调工作总结与工程结论（2026-12-10）

### 10.1 本次完成与实机验收项
1. **硬件与存储勘测（`192.168.10.102`）**：
   - 确认 K1 根分区剩余空间 `375G`（PC 本机剩余 `128G`）；
   - 实查本台 K1 相机为内置 `BoosterMipi`（固件 `v1.1.0`，X5 模组 `192.168.127.10` `cam_rectify_stream.service` → `cam_stream_receiver_ros2`），`/boostercamera/head/rgb` 固定输出 **`544×448 nv12`**（`RELIABLE + VOLATILE`，`~28–35 Hz`），模组侧无 `start_high_resolution_camera.service`。
2. **本电脑工具构建与实机联调**：
   - 解决本电脑用户级 `numpy 2.2.6` 与系统 `cv_bridge` / `cv2 4.5.4` 的 ABI 冲突（通过 `PYTHONNOUSERSITE=1` 隔离）；
   - 构建 [tools/k1_cam_live_capture.py](file:///home/ibiruai/hywk-k1/tools/k1_cam_live_capture.py)、[tools/pc_k1_cam_viewer.py](file:///home/ibiruai/hywk-k1/tools/pc_k1_cam_viewer.py) 与 [tools/launch_k1_cam.sh](file:///home/ibiruai/hywk-k1/tools/launch_k1_cam.sh)；
   - 在实机上跑通：**实时画面推流 + 遥测显示 + `Space` 存干净原图与 `meta.jsonl` + 网页 `↑↓←→`/`R` 控头 + 叠加机载 `vision_node` 检测框（`~30 FPS`）**，验收通过后已干净停掉调试进程。

### 10.2 关键踩坑与根因结论
1. **同进程 `rclpy` 与 `B1LocoClient` 的 FastDDS 冲突原因**：
   - K1 `server_motion`（`rt/LocoApiTopic`）启动时强制加载 `fastdds_profile_udp_only.xml`（仅 `UDPv4` 且 `data_sharing: OFF`），而相机/视觉节点走默认 FastDDS（含 `SHM` 与 `data_sharing: AUTOMATIC`）；
   - 单进程混用会导致 `B1LocoClient` 的 `WaitForService` 超时（`req_matched=0 resp_matched=0`）；
   - **解法**：在 `k1_cam_live_capture.py` 中将控头 `B1LocoClient` 拆进**独立常驻子进程**（单独设置 `FASTRTPS_DEFAULT_PROFILES_FILE=/opt/booster/BoosterRos2/fastdds_profile_udp_only.xml`），通过 `stdin/stdout` 管道通信，彻底消除冲突。
2. **`robocup_demo` `vision_node` 空指针崩溃**：
   - `vision_node.cpp:182-183` 在 `save_data:=false` 时将 `data_logger_` 置为 `nullptr` 后紧接着调用 `data_logger_->LogYAML(...)` 导致段错误（`exit code -11`）；
   - 调试期使用 `save_data:=true save_depth:=false save_fps:=1 show_det:=false` 绕过并实测通过。

### 10.3 上场部署与开发模式差异
- **赛前采图/调试**：按本文档使用 `k1_cam_live_capture.py`（可按需配 `vision_node` 看框）。
- **正式上场比赛**：不开 `k1_cam_live_capture.py`：
  - 若跑 `robocup_demo`：`vision_node` 与 `brain` 本身多进程隔离，需修复 `vision_node.cpp` 空指针或按 `save_data:=true save_fps:=1` 启动并定期清理 `~/Workspace/vision_log/`；
  - 若迁移仓库 `deploy/Firmware-Salvador`：其运动/传感器全走原生 C++ SDK（可按需挂 `fastdds_profile_udp_only.xml`），且需针对这台 `BoosterMipi`（`544×448 nv12` ROS2 话题）补一个轻量的独立「ROS2 `nv12` → POSIX 共享内存」相机桥对接 [booster_camera.cpp](file:///home/ibiruai/hywk-k1/deploy/Firmware-Salvador/camera/booster_camera/booster_camera.cpp#L21-L26)。
