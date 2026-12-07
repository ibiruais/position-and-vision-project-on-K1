# Booster Studio 完整仿真操作指南

本文总结使用本仓库 **`sim/` 仿真链路 + Booster Studio 虚拟机器人（`67qsi-k1`）** 从零编译、启动仿真、网页可视化与闭环精度验收的完整操作步骤。以下所有命令均在宿主机 Ubuntu 终端执行（`REPO=/home/ibiruai/hywk-k1`）。

---

## 一、环境与前提检查

1. **可用内存确认**：本机 15 GiB 内存且无 swap，仿真前确保未开启训练容器 `hywk-train`，宿主机可用内存建议 `>= 3 GB`：
   ```bash
   free -h
   ```
2. **确认相机分辨率为 `1280×720`**：
   - 如尚未创建 720p 自定义场景，可先执行（详细说明见 [03b-camera-resolution-permanent.md](guide/03b-camera-resolution-permanent.md)）：
     ```bash
     cd /home/ibiruai/hywk-k1/vision-train
     python3 scripts/make_custom_720_scene.py
     ```
   - 确认 Booster Studio 至少已创建并启动过虚拟机器人 `67qsi`（对应容器 `67qsi-k1`，场景 `SCENE_KEY=football_pitch_K1_720`）。
3. **运行一键前置检查**：
   ```bash
   cd /home/ibiruai/hywk-k1
   bash sim/run_studio_sim.sh --check
   ```
   输出 `[hywk] prerequisites OK` 与 `camera resolution: 1280 720` 即表示容器、`s1_720v3_best.onnx`、渲染器、构建镜像 `hywk-sim-build:latest` 与可执行文件 `fw_salvador` 就绪。

---

## 二、编译与安装固件 `fw_salvador`

> 如果没有修改 `sim/Firmware-Salvador/` 下源码，工作区已有编译安装好的 `sim/Firmware-Salvador/build-studio-sim/install/bin/fw_salvador`，可直接跳到第三节。

修改过 C++ 代码后，需在编译容器 `hywk-sim-build:latest` 中编完并执行 **`cmake --install`**（`run_studio_sim.sh` 拷贝的是 `install/bin/fw_salvador`，漏掉安装步骤会跑到旧二进制）。为避免宿主机卡顿，建议限制并行度 `-j2` 与 4 GB 内存上限：

- **日常增量编译与安装**：
  ```bash
  docker run --rm -m 4g --memory-swap 4g \
    -v /home/ibiruai/hywk-k1:/workspace \
    -w /workspace/sim/Firmware-Salvador \
    hywk-sim-build:latest \
    bash -c "cmake --build build-studio-sim -j2 && cmake --install build-studio-sim --prefix build-studio-sim/install"
  ```
- **如果是首次从零配置 CMake**：
  ```bash
  docker run --rm -m 4g --memory-swap 4g \
    -v /home/ibiruai/hywk-k1:/workspace \
    -w /workspace/sim/Firmware-Salvador \
    hywk-sim-build:latest \
    bash -c "cmake -S . -B build-studio-sim -DSIMULATION_MODE=ON -DROBOT_MODEL=k1 -DCAMERA_MODEL=studio_sim -DDETECTOR_BACKEND=ort -DCMAKE_BUILD_TYPE=RelWithDebInfo && cmake --build build-studio-sim -j2 && cmake --install build-studio-sim --prefix build-studio-sim/install"
  ```

---

## 三、启动仿真（按需求三选一）

### 方式 A：全自动闭环仿真（自主找球、自定位、走位踢球）

适合让 `fw_salvador` 完整接管机器人踢球策略并观察闭环效果：

```bash
cd /home/ibiruai/hywk-k1
rm -f ~/.VirtualRobots/67qsi/workspace/hywk/logs/trace.jsonl
HYWK_TRACE=/root/workspace/hywk/logs/trace.jsonl \
HYWK_DEBUG_LOC=1 \
HYWK_DEBUG_PLANE=1 \
bash sim/run_studio_sim.sh
```

脚本会依次拉起：`heartbeat` 租约心跳 → `67qsi-k1` 容器 → 宿主机 `booster-camera-renderer`（5 FPS）→ `hywk_cam_shm_bridge.py` + `hywk_studio_pose_bridge.py` → `fw_salvador`（`robocup` 策略）。

查看实时日志：
```bash
tail -f ~/.VirtualRobots/67qsi/workspace/hywk/logs/fw.log
tail -f ~/.VirtualRobots/67qsi/workspace/hywk/logs/bridge.log
```

**常用调试环境变量**（启动前加在命令行即可）：
- `HYWK_OWN_HALF=-1|1`：设置己方半场（默认 `-1` 即 `-x` 半场，若出生在 `+x` 半场设 `1`）
- `HYWK_USE_SDK_ODOM=1|0`：是否启用 `rt/odometer_state` 差分里程计（默认 `1`，置 `0` 回退开环积分）
- `HYWK_FORCE_KINEMATIC_PLANE=1`：强制使用运动学地面平面

---

### 方式 B：网页实时看视觉框 + 看定位坐标与误差 + 人工遥控（最推荐调试）

适合边用 `W/S/A/D/Q/E` 遥控行走，边在浏览器里直观检查视觉检测框、**自己的坐标 / 球的坐标 / 实际坐标 / 实际球坐标 / 实时误差**与 14×9 m 俯视小地图：

```bash
cd /home/ibiruai/hywk-k1
bash vision-train/scripts/start_live.sh
```

等待输出 `[6/6] 打开: http://127.0.0.1:8781` 后，在浏览器打开 **`http://127.0.0.1:8781`**：
- `fw_salvador` 会以 **`HYWK_NO_MOTION=1`（被动定位模式）** 同步运行，只计算并输出 `live_trace.jsonl`，**不会和你的键盘/网页遥控抢运动控制**；
- 如果只想看 YOLO 框不跑定位，可传：`bash vision-train/scripts/start_live.sh --no-loc`；
- 也支持在独立终端用键盘遥控：`python3 /home/ibiruai/hywk-k1/vision-train/sim_bridge/teleop_host.py`。

---

### 方式 C：在已打开的 Booster Studio 虚拟机器人里直接联动（例如 `ibiruais3` → `95vrd-k1`）

当你在桌面 **Booster Studio** 里已经创建并启动了虚拟机器人（如 `ibiruais3`，对应容器 `95vrd-k1`、工作区 `~/.VirtualRobots/95vrd/workspace`，且场景已切到 `football_pitch_K1_720`）：

> **关键原则**：Booster Studio 自己已经起好了容器、`booster-physics` 和 30 FPS 渲染器，**不要运行不带参数的 `run_studio_sim.sh` 或 `start_live.sh`**（会抢内存或重启渲染器）。只需用 `--firmware-only` 挂载到对应 `HYWK_VIRTUAL_ROBOT`！

1. **确认虚拟机器人 ID 与 1280×720 场景**：
   - 在 Booster Studio 中将 `ibiruais3` 的场景选为 `football_pitch_K1_720` 并保持运行（`docker ps` 中可见 `95vrd-k1` 为 `Up` 状态）。
   - 查看对应工作区目录名（如 `95vrd`）：`ls ~/.VirtualRobots/` 与 `docker ps`。

2. **将固件直接挂载注入运行中的 `ibiruais3`（`95vrd-k1`）**：
   ```bash
   cd /home/ibiruai/hywk-k1
   rm -f ~/.VirtualRobots/95vrd/workspace/hywk/logs/trace.jsonl
   HYWK_VIRTUAL_ROBOT=95vrd \
   HYWK_TRACE=/root/workspace/hywk/logs/trace.jsonl \
   HYWK_DEBUG_LOC=1 \
   bash sim/run_studio_sim.sh --firmware-only
   ```
   执行后，固件会直接接入 Studio 当前画面和运控，你会在 **Booster Studio 的 3D 视口**里看到 `ibiruais3` 自主站立、转头找球、定位并踢球。

3. **（可选）同时在浏览器看实时定位坐标、误差与小地图**：
   另外开一个终端启动宿主机网页（指定 `HYWK_VIRTUAL_ROBOT=95vrd`）：
   ```bash
   HYWK_VIRTUAL_ROBOT=95vrd python3 /home/ibiruai/hywk-k1/vision-train/sim_bridge/live_view.py
   ```
   浏览器打开 `http://127.0.0.1:8781` 即可实时对照 `ibiruais3` 的估计坐标、真值坐标与误差（如果还想在网页和 Studio Image 面板 `/vision/annotated/compressed` 里看 YOLO 检测框，可按 [06-live-viewer.md](guide/06-live-viewer.md) 第 2–4 节在 `95vrd-k1` 中启动 `live_overlay.py`）。

4. **停止固件（不影响 Booster Studio 窗口）**：
   只停掉固件与网页、不关 Studio 容器：
   ```bash
   docker exec 95vrd-k1 bash -lc "pkill -INT -f fw_salvador || true; pkill -f hywk_cam_shm_bridge.py || true; pkill -f '[h]ywk_studio_pose_bridge.py' || true"
   pkill -f '[l]ive_view.py' || true
   ```

---

## 四、定量闭环精度验收（对比 MuJoCo 真值）

如果想跑一段并输出量化误差报告（`SELF: PASS` / `BALL: PASS`），按下面 4 步走：

1. **清空旧日志并启动全自动闭环仿真**：
   ```bash
   cd /home/ibiruai/hywk-k1
   rm -f ~/.VirtualRobots/67qsi/workspace/hywk/logs/trace_eval.jsonl \
         ~/.VirtualRobots/67qsi/workspace/hywk/logs/truth_eval.jsonl
   HYWK_TRACE=/root/workspace/hywk/logs/trace_eval.jsonl \
   bash sim/run_studio_sim.sh
   ```
   *(注意：`HYWK_TRACE` 以追加方式写文件，每次新测试务必更换文件名或先删除旧文件。)*

2. **在容器内启动真值录制脚本**（必须使用容器 `.venv` 下的 Python，系统 Python 无 `msgpack`）：
   ```bash
   docker exec -d 67qsi-k1 bash -lc \
     "cd /root/workspace/hywk && source /opt/ros/humble/setup.bash && exec /usr/local/booster_robot/booster_robocup_sim/.venv/bin/python -u record_truth.py --out /root/workspace/hywk/logs/truth_eval.jsonl > logs/truth.log 2>&1"
   ```

3. **让机器人自主运行 45–60 秒后，先发 `SIGINT` 落盘再停机**：
   ```bash
   docker exec 67qsi-k1 bash -lc "pkill -INT -f fw_salvador || true; pkill -INT -f record_truth.py || true; sleep 2"
   bash /home/ibiruai/hywk-k1/sim/run_studio_sim.sh --stop
   ```

4. **计算对比误差**：
   ```bash
   python3 /home/ibiruai/hywk-k1/sim/tools/gt_compare.py \
     --trace ~/.VirtualRobots/67qsi/workspace/hywk/logs/trace_eval.jsonl \
     --truth ~/.VirtualRobots/67qsi/workspace/hywk/logs/truth_eval.jsonl \
     --align
   ```
   验收标准：
   - `SELF: PASS (p90 < 0.5 m)`
   - `BALL: PASS (p90 < 0.3 m)`（统计球距 `< 3 m` 帧）

---

## 五、停止与清理

每次跑完仿真后务必执行清理，释放容器与渲染器占用的内存：

```bash
bash /home/ibiruai/hywk-k1/sim/run_studio_sim.sh --stop
pkill -f '[l]ive_view.py' || true
```

确认无残留并检查内存：
```bash
docker ps -a --filter name=67qsi-k1 --format "{{.Names}} {{.Status}}"
free -h
```

---

## 六、常见问题排查

| 现象 | 原因与处理 |
| :--- | :--- |
| `camera is '320 240', expected '1280 720'` | Studio 启动或切换场景用回了内置 `robot_k1.basset`，按第一节运行 `make_custom_720_scene.py` 或在 Studio 中切回 `football_pitch_K1_720` |
| `less than 3 GB available` | `hywk-train` 或残留渲染器占内存；先停掉训练或执行 `sim/run_studio_sim.sh --stop` 后重试 |
| `record_truth.py` 报 `No module named 'msgpack'` | 误用了系统 `python3`，必须使用容器内 `/usr/local/booster_robot/booster_robocup_sim/.venv/bin/python` |
| 终端 `curl http://127.0.0.1:8781/...` 返回 `502` | 本机开启了 `http_proxy`（如 `127.0.0.1:7890`），加 `--noproxy '*'` 即可（`start_live.sh` 已内置兼容） |
| 改了代码但仿真行为没变 | 忘记在编译容器执行 `cmake --install build-studio-sim --prefix build-studio-sim/install` |
