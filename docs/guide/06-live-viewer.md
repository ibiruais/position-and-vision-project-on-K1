# 06 · 实时看视觉模型效果（网页 / Studio）

目标：让最新视觉模型（当前默认 `s1_720v3_best.onnx`，贴顶黑边 `--mode top_aligned`；旧版 `s1_720v2_best.onnx` 需传 `--mode letterbox`）实时吃仿真相机画面，把“模型框 + 几何真值框”画出来，可以边走边看。

有两种看法：

- 浏览器：`http://127.0.0.1:8781`
- Booster Studio：Image 面板选 `/vision/annotated/compressed`

两种用的是同一个容器内进程。

## 0. 命令总结（推荐）

一键脚本会做：租约心跳 → 启动容器 → 查端口 → 起渲染器 → 起模型叠加 → 起遥控服务/位姿桥 → 起网页。

```bash
bash /home/ibiruai/HYWK-K1-冠军代码/vision-train/scripts/start_live.sh
```

看到最后一行：

```text
[6/6] 打开: http://127.0.0.1:8781
```

然后打开：

```text
http://127.0.0.1:8781
```

遥控（另开终端）：

```bash
python3 /home/ibiruai/HYWK-K1-冠军代码/vision-train/sim_bridge/teleop_host.py
```

停止：

```bash
bash /home/ibiruai/HYWK-K1-冠军代码/sim/run_studio_sim.sh --stop
pkill -f live_view.py
```

脚本用 `setsid` 把渲染器、网页放到独立会话；在桌面终端里跑会一直留着。如果从 DSH 网页终端跑，工具结束子进程可能被清理，这是终端环境的问题，不是脚本的问题。网页打不开就单独起：

```bash
python3 /home/ibiruai/HYWK-K1-冠军代码/vision-train/sim_bridge/live_view.py
```


## 1. 启动仿真和相机

```bash
# 租约心跳（另开终端一直跑）
LEASE=/home/ibiruai/.VirtualRobots/67qsi/.simulator-owner/heartbeat
mkdir -p "$(dirname "$LEASE")"
while true; do date -Is > "$LEASE"; sleep 4; done
```

```bash
docker start 67qsi-k1
sleep 15

PHYS=$(docker port 67qsi-k1 8788 | awk -F: '{print $2}' | head -1)
CAM=$(docker port 67qsi-k1 9876 | awk -F: '{print $2}' | head -1)
echo "physics=$PHYS camera=$CAM"
```

起渲染器（换成本机实际端口）：

```bash
DISPLAY=:0 /usr/share/booster-studio/resources/app/booster-native/statics/native-tools/x86_64-unknown-linux-gnu/booster-camera-renderer \
  --physics-url "ws://127.0.0.1:$PHYS" \
  --camera-publish-url "ws://127.0.0.1:$CAM/publish" \
  --mujoco-library /usr/share/booster-studio/resources/app/booster-native/statics/native-tools/x86_64-unknown-linux-gnu/libmujoco.so.3.10.0 \
  --model-cache-dir /home/ibiruai/.VirtualRobots/67qsi/workspace/.booster/native-render-models \
  --fps 5 --allow-software-gl
```

确认帧：

```bash
docker logs --tail 30 67qsi-k1 2>&1 | grep "camera received" | tail -1
# size=1280x720
```

## 2. 容器里装 onnxruntime

容器自带 numpy/opencv，没有 onnxruntime。装到 `/root/workspace/pylibs`：

```bash
docker exec 67qsi-k1 bash -lc '
  env -u http_proxy -u https_proxy -u all_proxy \
  PIP_INDEX_URL=https://mirrors.aliyun.com/pypi/simple/ \
  /usr/local/booster_robot/booster_robocup_sim/.venv/bin/python -m pip install \
    --target /root/workspace/pylibs --progress-bar off onnxruntime'
```

约 184 MB。如果网络太慢，也可以从宿主机 CPU 环境拷：

```bash
SRC=/home/ibiruai/venvs/hywk-yolo/lib/python3.10/site-packages
DST=/home/ibiruai/.VirtualRobots/67qsi/workspace/pylibs
mkdir -p "$DST"
cp -a "$SRC"/onnxruntime* "$SRC"/coloredlogs* "$SRC"/humanfriendly* \
      "$SRC"/flatbuffers* "$SRC"/packaging* "$SRC"/google "$SRC"/protobuf* \
      "$SRC"/sympy "$SRC"/mpmath* "$DST"/
```

验证：

```bash
docker exec 67qsi-k1 bash -lc \
  'PYTHONPATH=/root/workspace/pylibs /usr/local/booster_robot/booster_robocup_sim/.venv/bin/python -c "import onnxruntime; print(onnxruntime.__version__)"'
```

## 3. 放模型和脚本

```bash
WS=/home/ibiruai/.VirtualRobots/67qsi/workspace
VT=/home/ibiruai/HYWK-K1-冠军代码/vision-train

cp "$VT/exports/s1_720v3_best.onnx" "$WS/"
cp "$VT/sim_bridge/live_overlay.py" "$WS/"
cp "$VT/sim_bridge/live_view.py" "$WS/"
cp "$VT/sim_bridge/teleop_file.py" "$WS/"
cp "$VT/sim_bridge/teleop_keys.py" "$WS/"
```

## 4. 启动叠加进程

```bash
docker exec -d 67qsi-k1 bash -lc '
  source /opt/ros/humble/setup.bash
  source /opt/booster/BoosterRos2/install/setup.bash
  export PYTHONPATH=/opt/booster/python3/site-packages:/root/workspace/pylibs:$PYTHONPATH
  /usr/local/booster_robot/booster_robocup_sim/.venv/bin/python -u \
    /root/workspace/live_overlay.py \
    > /root/workspace/live_overlay.log 2>&1'
```

它会：

- 订阅 `/rgbd_camera/rgb/image_compressed`
- 跑 `s1_720v3_best.onnx`（CPU，默认 `--mode top_aligned`）
- 画绿框（`/soccer/sim/vision/detections` 几何真值）+ 彩框（模型）
- 写 `live.jpg` / `live.json`
- 发布 `/vision/annotated/compressed`

检查：

```bash
tail -5 /home/ibiruai/.VirtualRobots/67qsi/workspace/live_overlay.log
cat /home/ibiruai/.VirtualRobots/67qsi/workspace/live.json
```

## 5. 网页看

```bash
python3 /home/ibiruai/HYWK-K1-冠军代码/vision-train/sim_bridge/live_view.py
```

然后打开：

```text
http://127.0.0.1:8781
```

页面每 200 ms 刷新一张，左侧显示 FPS、真值框数、每类计数及遥控按键；右侧实时面板显示**自己的坐标、球的坐标、实际坐标、实际球坐标、2D/yaw 实时误差、累计 `mean/p90/max` 统计**与 14×9 m 俯视小地图。

`start_live.sh` 默认会同时以 `HYWK_NO_MOTION=1` 被动定位模式拉起 `fw_salvador`（只输出 `live_trace.jsonl`，不干扰键盘/网页遥控）；如果只想看检测框不跑定位，可传 `--no-loc`：

```bash
bash /home/ibiruai/HYWK-K1-冠军代码/vision-train/scripts/start_live.sh --no-loc
```

## 6. 网页遥控（可选）

页面底部有 W/S/A/D/Q/E/停 按钮，也可以键盘。一键脚本已经启动；如果要手动重启，宿主机写 `teleop_cmd.txt`，容器里：

```bash
docker exec -d 67qsi-k1 bash -lc '
  source /opt/ros/humble/setup.bash
  source /opt/booster/BoosterRos2/install/setup.bash
  export PYTHONPATH=/opt/booster/python3/site-packages:$PYTHONPATH
  python3 -u /root/workspace/teleop_file.py \
    > /root/workspace/teleop.log 2>&1'
```

网页按钮和键盘都写同一个文件；`teleop_file.py` 每 50 ms 读一次，超过 0.6 秒没更新就发 0。

## 7. 在 Booster Studio 里看

不用网页：

1. 在 Studio 里导入布局 `k1-robocupdemo/booster_soccer.layout`。
2. Image 面板的话题改成 `/vision/annotated/compressed`。
3. 如果列表里没有，刷新 ROS 连接，不要重启 Studio。

## 8. 在 Studio 终端里键盘遥控

```bash
python3 /home/ibiruai/HYWK-K1-冠军代码/vision-train/sim_bridge/teleop_host.py
```

`W/S` 前后，`A/D` 左右，`Q/E` 转向，空格停，`X` 退出。它只写 `teleop_cmd.txt`，不直接调 SDK，所以不需要进容器。

## 9. 停

```bash
docker exec 67qsi-k1 bash -lc 'pkill -f live_overlay.py; pkill -f teleop_file.py'
pkill -f live_view.py
pkill -f booster-camera-renderer
```

容器可以继续留着，也可以 `docker stop 67qsi-k1`。

## 10. 常见问题

- **live.json 一直不更新**：相机渲染没起，或 `onnxruntime` 不在 `PYTHONPATH`。
- **网页 404**：`live_view.py` 没起，或 `live.jpg` 还没生成。
- **框偏移**：确认相机是 1280×720（自定义场景 `football_pitch_K1_720`）；`s1_720v3_best.onnx` 必须配 `--mode top_aligned`（默认），旧 `s1_720v2_best.onnx` 必须配 `--mode letterbox`，`s1_sim_v1` 是 320 训练的不能混用。
- **Studio 里没有话题**：Studio 的 ROS 连接只列启动时存在的 topic，刷新/重连；或者直接用网页。
