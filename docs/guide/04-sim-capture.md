# 04 · 在 Booster Studio 仿真里采照片和标注

目标：让仿真 K1 走一圈，自动导出 1280×720 图片 + YOLO 标签，并且正负样本都有。

## 0. 前提

- `67qsi-k1` 容器存在，场景 `football_pitch_K1`，相机已经改到 1280×720（见 `03-camera-resolution.md`）。
- 脚本在 `vision-train/sim_bridge/`：
  - `sim_yolo_exporter.py`：订阅相机和几何真值，写图 + `.txt`
  - `collect_tour.py`：控制机器人走位、转头、写 `capture_ready`
- 相机渲染器在宿主机跑，不在容器里。

## 1. 保持容器租约

Studio 的虚拟机器人靠 `.simulator-owner/heartbeat` 续租，超过 12 秒不写，容器会退出。另开一个终端一直跑：

```bash
LEASE=/home/ibiruai/.VirtualRobots/67qsi/.simulator-owner/heartbeat
mkdir -p "$(dirname "$LEASE")"
while true; do date -Is > "$LEASE"; sleep 4; done
```

## 2. 启动容器和查端口

```bash
docker start 67qsi-k1
sleep 15
docker ps --filter name=67qsi-k1 --format '{{.Status}}'

docker port 67qsi-k1 8788   # 物理
docker port 67qsi-k1 9876   # 相机 hub
```

记下两个宿主端口，后面替换 `<物理端口>`、`<相机端口>`。

## 3. 启动相机渲染

```bash
DISPLAY=:0 /usr/share/booster-studio/resources/app/booster-native/statics/native-tools/x86_64-unknown-linux-gnu/booster-camera-renderer \
  --physics-url "ws://127.0.0.1:<物理端口>" \
  --camera-publish-url "ws://127.0.0.1:<相机端口>/publish" \
  --mujoco-library /usr/share/booster-studio/resources/app/booster-native/statics/native-tools/x86_64-unknown-linux-gnu/libmujoco.so.3.10.0 \
  --model-cache-dir /home/ibiruai/.VirtualRobots/67qsi/workspace/.booster/native-render-models \
  --fps 5 --allow-software-gl
```

1280×720 下软件 GL 大约 5 fps，别再往上加；帧率越高，渲染延迟和标签错位越难控制。

确认有帧：

```bash
docker logs --tail 30 67qsi-k1 2>&1 | grep "camera received" | tail -1
# size=1280x720
```

## 4. 把脚本和位姿桥接放进容器

```bash
cp /home/ibiruai/HYWK-K1-冠军代码/vision-train/sim_bridge/sim_yolo_exporter.py \
   /home/ibiruai/.VirtualRobots/67qsi/workspace/hywk_sim_yolo_exporter.py
cp /home/ibiruai/HYWK-K1-冠军代码/vision-train/sim_bridge/collect_tour.py \
   /home/ibiruai/.VirtualRobots/67qsi/workspace/hywk_collect_tour.py

docker exec -d 67qsi-k1 \
  /usr/local/booster_robot/booster_robocup_sim/.venv/bin/python -u \
  /root/workspace/hywk_studio_pose_bridge.py \
  /root/workspace/hywk-studio-pose.txt ws://127.0.0.1:8788

sleep 3
cat /home/ibiruai/.VirtualRobots/67qsi/workspace/hywk-studio-pose.txt
# 球 x y 机器人 x y yaw
```

## 5. 采正样本

导出器只会在 `capture_ready=1` 时存图；巡游脚本会在机器人停住、头固定、等 0.9 秒后写 1，保持 4–6 秒再写 0。这样画面基本静止，标签和图像不会因为渲染延迟错开。

```bash
rm -f /home/ibiruai/.VirtualRobots/67qsi/workspace/capture_ready

docker exec -d 67qsi-k1 bash -lc '
  source /opt/ros/humble/setup.bash
  source /opt/booster/BoosterRos2/install/setup.bash
  export PYTHONPATH=/opt/booster/python3/site-packages:$PYTHONPATH
  python3 -u /root/workspace/hywk_sim_yolo_exporter.py \
    --out /root/workspace/yolo_dataset \
    --max 1600 \
    --tag 20261118_720p_pos_gated \
    --ready-file /root/workspace/capture_ready \
    > /root/workspace/exporter-posg.log 2>&1'

docker exec -d 67qsi-k1 bash -lc '
  source /opt/ros/humble/setup.bash
  source /opt/booster/BoosterRos2/install/setup.bash
  export PYTHONPATH=/opt/booster/python3/site-packages:$PYTHONPATH
  python3 -u /root/workspace/hywk_collect_tour.py \
    --mode mixed --duration 2400 --seed 91 \
    > /root/workspace/tour-posg.log 2>&1'
```

看进度：

```bash
tail -f /home/ibiruai/.VirtualRobots/67qsi/workspace/exporter-posg.log
# saved=... last_det=... skipped=...
```

到 1600 会打印 `DONE {...}`。按 5 fps、静止窗口，约 30 分钟。

## 6. 采负样本

负样本是“画面里没有目标”的帧。让机器人走到围墙边、面对白墙，头固定，导出器只保存在没有检测框的帧。

```bash
docker exec 67qsi-k1 bash -lc 'pkill -f collect_tour.py'

rm -f /home/ibiruai/.VirtualRobots/67qsi/workspace/capture_ready

docker exec -d 67qsi-k1 bash -lc '
  source /opt/ros/humble/setup.bash
  source /opt/booster/BoosterRos2/install/setup.bash
  export PYTHONPATH=/opt/booster/python3/site-packages:$PYTHONPATH
  python3 -u /root/workspace/hywk_sim_yolo_exporter.py \
    --out /root/workspace/yolo_dataset \
    --max 400 --negatives 400 \
    --tag 20261118_720p_neg_gated \
    --ready-file /root/workspace/capture_ready \
    > /root/workspace/exporter-negg.log 2>&1'

docker exec -d 67qsi-k1 bash -lc '
  source /opt/ros/humble/setup.bash
  source /opt/booster/BoosterRos2/install/setup.bash
  export PYTHONPATH=/opt/booster/python3/site-packages:$PYTHONPATH
  python3 -u /root/workspace/hywk_collect_tour.py \
    --mode wall --duration 400 --seed 101 \
    > /root/workspace/tour-negg.log 2>&1'
```

看到 `DONE` 后检查：

```bash
cat /home/ibiruai/.VirtualRobots/67qsi/workspace/yolo_dataset/20261118_720p_neg_gated/summary.json
# negatives 应为 400，class_counts 全 0
```

## 7. 收数据

```bash
cp -a /home/ibiruai/.VirtualRobots/67qsi/workspace/yolo_dataset/20261118_720p_pos_gated \
      /home/ibiruai/HYWK-K1-冠军代码/vision-train/data/sim/
cp -a /home/ibiruai/.VirtualRobots/67qsi/workspace/yolo_dataset/20261118_720p_neg_gated \
      /home/ibiruai/HYWK-K1-冠军代码/vision-train/data/sim/
```

每批目录结构：

```text
images/frame_000000.jpg ...
labels/frame_000000.txt ...
labels/classes.txt
data.yaml
summary.json
```

## 8. 停采集

先发零速度，再杀进程，否则最后一条速度会一直生效：

```bash
docker exec 67qsi-k1 bash -lc '
  source /opt/ros/humble/setup.bash
  source /opt/booster/BoosterRos2/install/setup.bash
  export PYTHONPATH=/opt/booster/python3/site-packages:$PYTHONPATH
  python3 - <<PY
from boosteros.robots.booster import BoosterRobot
r = BoosterRobot(); r.set_mode("walk"); r.set_velocity(0, 0, 0)
PY'

docker exec 67qsi-k1 bash -lc 'pkill -f collect_tour.py'
```

渲染器用 `Ctrl+C` 或 `pkill -f booster-camera-renderer` 停。

## 9. 生成数据集清单

```bash
cd /home/ibiruai/HYWK-K1-冠军代码/vision-train
python3 scripts/build_dataset.py --name sim_720p_v2 \
  --sim data/sim/20261118_720p_pos_gated \
  --sim data/sim/20261118_720p_neg_gated
```

输出会打印训练/验证的类别直方图。每个批次按时间顺序前 80% 训练、后 20% 验证。

## 10. 注意

- 不要在机器人、头部运动时保存：1280×720/5 fps 下渲染延迟会让框偏移几十像素；静止窗口是必须的。
- 负样本不要用“检测偶尔失败”的帧冒充；要真的把相机对着空墙/空场。
- 采完先发零速度再杀进程，这是踩过的坑。
