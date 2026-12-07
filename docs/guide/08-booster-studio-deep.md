# 08 · Booster Studio 深度教程（K1 仿真 + 视觉调试）

> 这不是官方文档的翻译。官方文档偏“点哪里”，这篇讲**它内部怎么跑、为什么这么点、出问题去哪儿看**。基于本机 Booster Studio `1.110.1`、virtual-robot 镜像 `0.9.8-alpha-humble` 整理；不同版本 UI 文案可能略有差异。

## 0. 先建立正确的心智模型

Booster Studio 不是一个单体程序，它是四层：

```text
┌─────────────────────────────────────────────┐
│ 1. Studio UI（Electron / VS Code 外壳）      │
│    机器人列表、布局、Image/3D/Plot 面板      │
└───────────────┬─────────────────────────────┘
                │ WebSocket
┌───────────────▼─────────────────────────────┐
│ 2. 容器内的桥接层                            │
│    ros_bridge 8765   camera_hub 9876         │
│    agent_manager 16888                       │
└───────────────┬─────────────────────────────┘
                │
┌───────────────▼─────────────────────────────┐
│ 3. 仿真运行时                                │
│    physics 8788、扩展进程、ROS 2 节点         │
│    （67qsi-k1 容器）                         │
└───────────────┬─────────────────────────────┘
                │ 相机帧
┌───────────────▼─────────────────────────────┐
│ 4. 宿主机渲染器                              │
│    booster-camera-renderer（MuJoCo/软件 GL） │
└─────────────────────────────────────────────┘
```

记住三件事：

1. **Studio UI 只负责显示和发命令**，物理和相机在容器/宿主机进程里。
2. **端口是动态的**，每次重启容器都可能变，不能写死。
3. **资产和场景是文件**，Studio 启动时会按内置包校验/还原，改内置文件不是长期方案。

## 1. 文件地图

```text
~/.config/Booster Studio/simulator-library/
├── assets/                 # .basset，机器人/物体
│   ├── robot_k1.basset
│   └── ...
└── scenes/                 # .bscene，场地 + 机器人引用
    ├── football_pitch_K1.bscene
    └── ...

~/.VirtualRobots/<container-id>/
├── workspace/              # 挂进容器的 /root/workspace
│   ├── .booster/           # 模型缓存、渲染缓存
│   ├── live.jpg
│   └── ...
└── .simulator-owner/heartbeat   # 租约心跳

容器内：
/root/.env                  # SCENE_KEY、相机、场景等启动参数
/root/workspace/            # 与宿主机 workspace 同一份
/opt/booster/...            # SDK / ROS / 运行时
```

关键文件：

- `*.basset`：zip，里面有 `manifest.json` 和嵌套的 `model.mjspec.zip`；机器人 XML 在后者里。
- `*.bscene`：zip，`manifest.json` 记录场景依赖资产的 `preferred_key` 和 `sha256`。
- `~/.VirtualRobots/<id>/.simulator-owner/heartbeat`：12 秒不更新，容器会被回收。

## 2. 启动生命周期

### 2.1 租约

Studio 的虚拟机器人不是普通 `docker run`，它有一个“所有者租约”：

```bash
LEASE=~/.VirtualRobots/67qsi/.simulator-owner/heartbeat
mkdir -p "$(dirname "$LEASE")"
while true; do date -Is > "$LEASE"; sleep 4; done
```

不写心跳，容器会自己退出。容器退出后 `docker ps` 看不到，但 `docker ps -a` 里是 `Exited`。

### 2.2 容器启动时做什么

大致顺序：

1. 读 `/root/.env`，确定 `SCENE_KEY`、机器人、相机。
2. 从 `simulator-library` 把场景和资产 stage 到工作目录。
3. 校验场景依赖的资产 sha256；不匹配直接拒绝启动。
4. 起 physics（8788）、camera hub（9876）、ros bridge（8765）、agent manager（16888）。
5. 起扩展进程（detection、rgb publisher 等）。
6. 宿主机渲染器连 physics，往 camera hub 发帧。

对应日志：

```bash
docker logs -f 67qsi-k1
```

重点看：

```text
startup: scene_key=...
Active scene staged: ...
scene dependency[...] sha256=...
camera received ... size=1280x720
```

### 2.3 端口发现

```bash
docker port 67qsi-k1 8788   # physics
docker port 67qsi-k1 9876   # camera hub
docker port 67qsi-k1 8765   # ros bridge
docker port 67qsi-k1 16888  # agent manager
```

每次重启都重新查，脚本里也要动态取。

## 3. UI 结构

### 3.1 左侧“机器人”

- `机器人`：机器人列表，真机/虚拟机器人/云机器人。
- `+`：连接机器人、创建虚拟机器人。
- 点某台机器人：打开它的调试页，默认组件包括关节状态、摄像头视频、运动控制、头部控制、电池/温度图表。

这是官方文档明确写的默认组件，也是你“在 Studio 里操控 + 看画面”的入口。

### 3.2 布局（Layout）

Studio 的面板布局可以保存/导入/导出，文件是 `.json` 风格的 `.layout`，例如：

```text
k1-robocupdemo/booster_soccer.layout
```

结构大致是：

```json
{
  "configById": {
    "Image!3rp8xxh": {
      "imageTopic": "/camera/robot0_rgbd_camera/rgb/image_compressed",
      "customLayers": [
        {
          "name": "Detection",
          "visible": true,
          "code": "@on_message(topic='/booster_soccer/detection') ..."
        }
      ]
    }
  },
  "layout": "..."
}
```

导入：

```text
Ctrl+Shift+P → 导入布局 → 从文件导入布局……
```

选中 `.layout`，确认覆盖当前布局。

### 3.3 加面板

通用路径：

1. 面板工具栏找 `+ / Add panel`。
2. 选面板类型：`Image`、`3D`、`Plot`、`Raw Messages`、`Topic Graph`。
3. 面板设置里选 `Topic`。

如果找不到按钮，用命令面板：

```text
Ctrl+Shift+P → 输入 “面板” 或 “Add panel”
```

### 3.4 Image 面板

最重要的面板。它订阅 `sensor_msgs/CompressedImage` 或 `sensor_msgs/Image`。

- `Topic`：选图像话题。
- `Custom layers`：可以在图上叠 JS 画的框/文字。
- 多开几个 Image 面板，可以并排看“原图 / 模型标注图 / 深度图”。

本机项目里常用的：

```text
/rgbd_camera/rgb/image_compressed       原图
/vision/annotated/compressed            模型 + 真值框（烧进图里）
/rgbd_camera/depth/image_raw            深度
```

### 3.5 3D 面板

看机器人姿态、TF、点云、场地。话题通常由 ros bridge 提供；如果 3D 里机器人不动，先看 `/tf`、`/joint_states` 是否有数据。

### 3.6 Plot / Raw Messages

- `Plot`：画数值曲线，比如关节角度、电池、温度。
- `Raw Messages`：看某个 topic 的原始消息，调 schema 时非常有用。

调试自定义消息（比如 `/soccer/sim/vision/detections`）先用 Raw Messages 确认字段名，再写 custom layer。

## 4. 话题体系

### 4.1 在容器里看

```bash
docker exec 67qsi-k1 bash -lc '
  source /opt/ros/humble/setup.bash
  source /opt/booster/BoosterRos2/install/setup.bash
  ros2 topic list'
```

常用：

```text
/rgbd_camera/rgb/image_compressed
/rgbd_camera/rgb/camera_info
/rgbd_camera/depth/image_raw
/soccer/sim/vision/detections
/soccer/sim/vision/field_lines
/tf
/joint_states
/clock
```

频率：

```bash
ros2 topic hz /rgbd_camera/rgb/image_compressed
```

看一条：

```bash
ros2 topic echo --once /rgbd_camera/rgb/camera_info
ros2 topic echo --once /soccer/sim/vision/detections
```

### 4.2 camera hub 和 ROS 是两条路

- **camera hub（9876）**：渲染器把 JPEG 帧发到这里，Studio 的相机面板直接订阅。
- **ROS（8765 桥接）**：`rgb_publisher` 把帧转成 `/rgbd_camera/rgb/image_compressed`，给 ROS 节点/面板用。

所以“Studio 相机有画面，但 ROS 话题没数据”是可能的：camera hub 通了，rgb publisher 没起。反过来也一样。

### 4.3 相机内参

```bash
ros2 topic echo --once /rgbd_camera/rgb/camera_info
```

1280×720 时应该是：

```text
width: 1280
height: 720
fx/fy ≈ 649.46
cx ≈ 640
cy ≈ 360
```

内参不对，视觉投影一定错。

## 5. 控制机器人

### 5.1 UI 的运动控制

连接机器人后的默认组件里有“运动控制/头部控制”。先把模式切到 `WALK`，再给速度。速度从小开始（0.1–0.2 m/s）。

### 5.2 Python SDK

容器里有 boosteros：

```bash
docker exec -it 67qsi-k1 bash -lc '
  source /opt/ros/humble/setup.bash
  source /opt/booster/BoosterRos2/install/setup.bash
  export PYTHONPATH=/opt/booster/python3/site-packages:$PYTHONPATH
  python3'
```

```python
from boosteros.robots.booster import BoosterRobot

r = BoosterRobot()
r.set_mode("walk")
r.set_velocity(0.2, 0.0, 0.0)   # vx, vy, wz
r.set_velocity(0.0, 0.0, 0.0)
```

头部：

```python
r.set_head_angle(pitch, yaw)
```

### 5.3 键盘遥控

宿主机脚本只写命令文件，容器里的 `teleop_file.py` 负责发速度：

```bash
python3 /home/ibiruai/HYWK-K1-冠军代码/vision-train/sim_bridge/teleop_host.py
```

`W/S/A/D/Q/E`，空格停，`X` 退出。

### 5.4 仿真控制命令

physics 的 WebSocket 可以直接发命令。已用过的：

```python
import asyncio, json, websockets

async def main():
    async with websockets.connect("ws://127.0.0.1:<物理端口>", max_size=None) as ws:
        for cmd in [
            {"type": "command", "command": "reset_robot", "params": {"robot_name": "robot1"}},
            {"type": "command", "command": "reset_ball", "params": {}},
            {"type": "command", "command": "set_speed", "params": {"speed_factor": 0.5}},
        ]:
            await ws.send(json.dumps(cmd))
            await asyncio.sleep(0.5)

asyncio.run(main())
```

慢动作采集时把 `speed_factor` 调小，正常训练/演示调回 1.0。

## 6. 资产和场景

### 6.1 basset 结构

```text
robot_k1.basset
├── manifest.json
└── model.mjspec.zip
    └── K1.xml
```

`K1.xml` 里相机：

```xml
<camera name="rgbd_camera" ... resolution="320 240" fovy="58"/>
```

改分辨率就是改这里，然后重算 basset 的 sha256。

### 6.2 bscene 依赖

```json
"dependencies": [{
  "preferred_key": "robot_k1",
  "sha256": "...",
  "builtin_id": "builtin-asset-robot_k1",
  "builtin_revision": "2026.08.2"
}]
```

**builtin 场景必须保留 `builtin_id` / `builtin_revision`，只改 sha256。** 删掉会报：

```text
scene dependency[0] must contain the canonical robot dependency fields
```

### 6.3 为什么改了会被还原

`robot_k1` 是 builtin 资产。Studio 启动时按内置包重新展开，覆盖用户改过的文件。表现：

- `robot_k1.basset` hash 从改后的 `693f...` 回到 `4eb6...`
- 相机从 1280×720 回到 320×240

临时方案：每次启动后重打补丁。

长期方案：复制成自定义资产/场景，用新的 key，Studio 不把它当内置包。已验证的做法见 `03b-camera-resolution-permanent.md`：自定义资产和场景依赖都要带 `builtin_id`/`builtin_revision`，`robot_instances.asset_key` 也要改。

### 6.4 渲染器和 FPS

1280×720 软件 GL 大约 5 fps。`--fps 5` 是上限，不是模型慢。

渲染器在宿主机跑：

```bash
booster-camera-renderer \
  --physics-url ws://127.0.0.1:<物理端口> \
  --camera-publish-url ws://127.0.0.1:<相机端口>/publish \
  --mujoco-library .../libmujoco.so.3.10.0 \
  --model-cache-dir .../workspace/.booster/native-render-models \
  --fps 5 --allow-software-gl
```

## 7. 把模型接进来

### 7.1 两条路线

| 路线 | 输入 | 用在哪 |
| --- | --- | --- |
| ONNX | 640×640 | 仿真、x86、demo vision |
| TensorRT engine | 640×640 | Orin 真机固件 |

engine 绑定 GPU 架构和 TensorRT 版本，4060 编的不能给 Orin。

### 7.2 仿真路线

容器里跑 `live_overlay.py`：

- 订阅 `/rgbd_camera/rgb/image_compressed`
- onnxruntime CPU 推理 `s1_720v2_best.onnx`
- 画绿框（`/soccer/sim/vision/detections`）+ 彩框（模型）
- 发布 `/vision/annotated/compressed`

Studio 的 Image 面板选这个 topic 就能看。

### 7.3 自定义 layer 画检测框

如果不想把框烧进图，可以让 Image 面板订阅原图，再用 custom layer 画。示例（`vision_msgs/Detection2DArray`）：

```python
@on_message(topic='/soccer/sim/vision/detections', anti_flicker=True)
def draw_gt(msg):
    for d in msg.detections:
        if not d.results:
            continue
        name = d.results[0].hypothesis.class_id
        cx = d.bbox.center.position.x
        cy = d.bbox.center.position.y
        w = d.bbox.size_x
        h = d.bbox.size_y
        draw2d.box(int(cx - w/2), int(cy - h/2),
                   int(cx + w/2), int(cy + h/2)) \
            .stroke_color("#00FF00FF") \
            .stroke_width(2) \
            .label(name)
```

注意：

- 字段名先用 Raw Messages 确认。
- 坐标是图像像素，不是归一化。
- 面板的 custom layer 是 JS 沙箱，不是 C++。

### 7.4 真机路线

1. Orin 上用 TRT 10.3 编 engine。
2. 替换 `/home/booster/etc/booster_vision/best_orin_0710_10.3.engine`。
3. 改固件 `trt_6.2/impl.cpp`：BGR→RGB、居中 letterbox、减 pad、720 高度越界。
4. 验证 engine 和 ONNX 的框一致。

详见 `06-live-viewer.md` 和主文档 `06` 第 18 节。

## 8. 调试手册

### 8.1 先看哪

```bash
docker ps -a --filter name=67qsi-k1
docker logs --tail 100 67qsi-k1
docker exec 67qsi-k1 bash -lc 'ps aux | head -30'
docker exec 67qsi-k1 bash -lc 'ss -ltnp'
```

### 8.2 常见现象

| 现象 | 原因 | 处理 |
| --- | --- | --- |
| 容器起来几秒就 Exited | 租约心跳没写 | 起心跳循环 |
| `scene dependency ... canonical fields` | 场景依赖删了 builtin 字段 | 加回 `builtin_id` / `builtin_revision` |
| 相机 320×240 | 资产被 Studio 还原 | 重打补丁 + 重启容器 |
| `docker port` 报 no public port | 容器没 running | `docker start`，等 15 秒 |
| Studio 相机有画面，ROS 没图 | rgb publisher 没起 | 看扩展日志 / `ros2 node list` |
| ROS 有图，Studio 没画面 | camera hub/渲染器问题 | 看渲染器日志和 `camera received` |
| Image 面板没 topic | Studio 只列连接时存在的 topic | 刷新/重连；确认容器里 `ros2 topic list` 有 |
| 网页 8781 打不开 | live_view 没起/被清理 | 单独起 `live_view.py` |
| 遥控没反应 | `teleop_file.py` 没跑 | `pgrep -af teleop_file.py`，重起 |
| 文件归 root | 容器里写出的文件 | `sudo chown -R $USER` 或脚本用 `--user` |

### 8.3 日志位置

```text
容器：docker logs 67qsi-k1
渲染器：/tmp/hywk-renderer.log（脚本起的）
网页：/tmp/hywk-live-view.log
叠加：workspace/live_overlay.log
遥控：workspace/teleop.log
```

## 9. 端到端实战

目标：Studio 里看到模型框，并能用键盘控制。

```bash
# 1. 一键起仿真 + 渲染 + 模型 + 网页 + 遥控服务
bash /home/ibiruai/HYWK-K1-冠军代码/vision-train/scripts/start_live.sh
```

```bash
# 2. 另开终端，键盘遥控
python3 /home/ibiruai/HYWK-K1-冠军代码/vision-train/sim_bridge/teleop_host.py
```

Studio 里：

1. `Ctrl+Shift+P → 导入布局 → 从文件导入布局……`
2. 选 `k1-robocupdemo/booster_soccer.layout`
3. Image 面板 Topic 改成 `/vision/annotated/compressed`
4. 点终端，按 `W`，看机器人前进、框跟着动

验证：

```bash
cat ~/.VirtualRobots/67qsi/workspace/live.json
# fps / counts / gt
```

## 10. 练习

1. **并排看原图和标注图**：加两个 Image 面板，分别选 `/rgbd_camera/rgb/image_compressed` 和 `/vision/annotated/compressed`。
2. **Raw Messages 读真值**：订阅 `/soccer/sim/vision/detections`，找到 `class_id`、`bbox.center.position` 字段。
3. **自定义 layer**：把第 7.3 节的代码贴进 Image 面板的 custom layer，画真值框。
4. **改相机**：按 `03-camera-resolution.md` 改到 1280×720，确认 `camera_info` 和 `live.jpg` 都变了。
5. **换模型**：把 `live_overlay.py` 的 `MODEL` 换成 `s1_sim_v1_best.onnx`，对比 320 模型在 1280 图上的表现。
6. **慢动作**：`set_speed 0.2`，观察渲染延迟和框的跟随。

## 11. 官方文档 vs 本教程

官方：

- [产品手册](https://docs.booster.tech/zh-CN/product-manual/)
- [Booster Studio 使用指南](https://docs.booster.tech/zh-CN/docs/product-manual/booster-studio/quick-start/download-install/)
- [连接机器人](https://docs.booster.tech/zh-CN/docs/product-manual/booster-studio/debug-robot/connect-robot/)
- [话题列表](https://docs.booster.tech/zh-CN/docs/product-manual/booster-studio/debug-robot/robot-topic/)

官方讲“点哪里”，本教程讲“为什么、内部是什么、坏了怎么修”。遇到 UI 文案不一致，以你当前版本为准；遇到端口/路径，一律动态查。
