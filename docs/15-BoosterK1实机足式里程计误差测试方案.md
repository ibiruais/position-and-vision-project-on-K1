# 15 · Booster K1 实机足式里程计误差测试方案（4m → 右转90° → 3m → 右转90° → 绕圈）

> 本文档针对 **Booster K1 实机**设计一套标准化的五段式轨迹测试与统计方案：
> **前走 4 m → 右转 90° → 前走 3 m → 右转 90° → 绕圈走一会 → 分段与全程统计**。
> 方案直接对接 K1 `rt/odometer_state` 与 `rt/low_state` 传感器数据，并配套自动化分析脚本 [eval_k1_odom.py](file:///home/ibiruai/hywk-k1/tools/eval_k1_odom.py) 完成分段切分、误差拆解与尺度标定。

---

## 一、路线设计与坐标系定义

### 1.1 轨迹平面图与关键点位

按机器人右手坐标系定义（**`+X` 向前、`+Y` 向左、逆时针左转为 `+yaw`、顺时针右转为 `-yaw`**），起点设为 $P_0 = (0.00, 0.00, 0^\circ)$：

```text
  P0 (0, 0, 0°) ──────── Stage 1: 前走 4.00 m ────────> P1 (4.00, 0, 0°)
    \                                                      │
     \  3-4-5 直角校验线:                                   │ Stage 2: 原地右转 90°
      \  P0 到 P3 理论对角线 = 5.00 m                       ▼ (-90°)
       \                                                P2 (4.00, 0, -90°)
        \                                                  │
         \                                                 │ Stage 3: 前走 3.00 m
          \                                                ▼
           └─────────────────────────────────────────> P3 (4.00, -3.00, -90°)
                                                           │ Stage 4: 原地右转 90°
                                                           ▼ (-180°)
                        ┌─────── Stage 5: 绕圈 ──────┐  P4 (4.00, -3.00, -180°)
                        │   (例如半径 1.0 m 顺/逆    │◄────┘
                        │    时针走 1~2 圈后停稳)     │────► 回到 P4 或实测终点 P5
                        └────────────────────────────┘
```

### 1.2 为什么这套五段路线能一次测全关键误差

| 阶段 | 动作 | 目标位姿 $(x, y, \psi)$ | 重点考核指标 |
| :--- | :--- | :--- | :--- |
| **Stage 1** | 前走 `4.00 m` | `(4.00, 0.00, 0°)` | 前向距离误差、纵向尺度比 $s_x$、纯直行侧向漂移、直行航向漂移 |
| **Stage 2** | 原地右转 `90°` | `(4.00, 0.00, -90°)` | 单次右转航向角误差、**原地转向中心偏心引起的虚假平移** |
| **Stage 3** | 前走 `3.00 m` | `(4.00, -3.00, -90°)` | 转向后的直行距离精度、折线后段误差（可通过 `P0-P3` 斜边 `5.00 m` 直接验直角） |
| **Stage 4** | 原地右转 `90°` | `(4.00, -3.00, -180°)` | 第二次右转精度及累计 `180°` 调头航向一致性 |
| **Stage 5** | 绕圈走一会（`20–30 s`） | 回到 `P4` 或实测点 `P5` | `vx + wz` 连续弧线耦合、转向与平移交叉误差、全路径闭合差与相对行程误差 `RTE%` |

---

## 二、测试对象（对比两路里程计）

参考 [09-定位误差诊断与修复方案.md](09-定位误差诊断与修复方案.md) 与 [14-K1定位实机上机与场地自适应配置方案.md](14-K1定位实机上机与场地自适应配置方案.md)，评估脚本会**基于同一份实机数据同时重构两条轨迹**，便于直接判断偏差来源：

1. **Traj A（纯 SDK 原始里程计）**：直接取 `rt/odometer_state`（ROS2 `/odometer_state`）输出的 `(x, y, theta)` 相对起点变换。
2. **Traj B（固件主路径融合里程计）**：严格复现 [sim/.../sensor.cpp](file:///home/ibiruai/hywk-k1/sim/Firmware-Salvador/sensor/sensor.cpp#L67-L83) 与 [sensor_pub_sub.cpp](file:///home/ibiruai/hywk-k1/sim/Firmware-Salvador/sensor/pub_sub/sensor_pub_sub.cpp#L13-L25) 逻辑：
   - 用 `getRelativePosition()` 计算 `rt/odometer_state` 相邻帧局部增量 $(\Delta x_{\text{body}}, \Delta y_{\text{body}})$；
   - 过滤单步跳变 $\sqrt{\Delta x^2 + \Delta y^2} > 0.20\text{ m}$ 的异常帧并计数；
   - 用 `rt/low_state` 中 IMU `imu_state.rpy[2]` 的 `yaw_diff` 替换航向增量进行积分。

> **隔离前提**：测试期间**关闭视觉定位回拉**，只记录运动与传感器数据，确保测出的是纯足式里程计的真实开环误差。

---

## 三、场地布置与操作执行规程

### 3.1 地面真值布点（仅需卷尺 + 美纹纸胶带 + 激光点/角尺）

1. 在待测地面（建议与实际赛场一致，如人造草坪或室内地胶）贴出：
   - 起点十字标记 $P_0(0, 0)$ 与正前方向线（$+X$ 轴）；
   - 沿 $+X$ 量 `4.00 m` 贴出 $P_1(4.00, 0)$ 十字标记；
   - 从 $P_1$ 垂直向右（$-Y$ 方向）量 `3.00 m` 贴出 $P_3(4.00, -3.00)$；
   - **3-4-5 勾股校验**：用卷尺拉 $P_0$ 到 $P_3$ 对角距离，调整 $P_3$ 直到严格等于 **`5.000 m`**，确保拐角严格为 $90.0^\circ$；
   - 在 $P_3$（即 $P_4$）周围地面可用胶带标出一个半径 `1.0 m`（或 `1.2 m`）的引导圆环（或中间摆一个锥桶），使 Stage 5 绕圈后能尽量回到 $P_4$ 十字标记处（如未回到 $P_4$，只需在终点停稳处用卷尺测出最终坐标 $P_5$ 即可）。
2. **提升读数精度技巧**：在 K1 躯干下沿或脚踝外侧临时固定一个小激光笔（垂直向下照地面点）或用刚性定位角尺贴紧脚框；静止停稳时读取地面点的真实坐标 $(x_{\text{gt}}, y_{\text{gt}})$ 与朝向 $\psi_{\text{gt}}$，误差可控制在 ±3–5 mm / ±0.5°。

### 3.2 两种走法（遥控引导 vs 自动脚本）

**关键操作规则（两种走法通用）**：
- **每完成一个 Stage，必须让机器人原地完全静止停稳 2–3 秒**再开始下一段（起跑前与终点结束后也各静止 2–3 秒）。这样分析脚本可以依据零速区间自动精准切出 5 个阶段，无需人工对齐时间。
- 建议重复跑 **3 轮**（并可在不同地面各跑一轮对比）。

1. **方式 A：遥控器人工引导（推荐优先使用）**
   - 人工用 K1 官方遥控器控制机器人尽量踩准地面标记完成「前走 4 m → 停 3 s → 右转 90° → 停 3 s → 前走 3 m → 停 3 s → 右转 90° → 停 3 s → 绕圈 1~2 圈回到 $P_4$ → 停 3 s」。
   - 若某段停稳时未完全压在 `4.00 m` 或 `-90°` 线上，**无需挪动机器人**，直接用卷尺记下这一段真实停驻点 $(x_{\text{gt},i}, y_{\text{gt},i}, \psi_{\text{gt},i})$，供统计脚本对齐。
2. **方式 B：脚本/策略自动下发速度（`Move(vx, vy, wz)`）**
   - 若通过代码按时间下发开环指令（注意不要把「指令积分值」当真值）：
     - Stage 1：下发 `vx = 0.4~0.5 m/s, vy = 0, wz = 0`（约 `8–10 s`）→ 停 `3 s`；
     - Stage 2：下发 `vx = 0, vy = 0, wz = -0.5 rad/s`（约 `3.14 s`，**注意右转为负**）→ 停 `3 s`；
     - Stage 3：下发 `vx = 0.4~0.5 m/s, vy = 0, wz = 0`（约 `6–7.5 s`）→ 停 `3 s`；
     - Stage 4：下发 `vx = 0, vy = 0, wz = -0.5 rad/s`（约 `3.14 s`）→ 停 `3 s`；
     - Stage 5：下发 `vx = 0.35 m/s, vy = 0, wz = -0.35 rad/s`（半径约 `1.0 m`，持续 `18–36 s`，走 1~2 整圈）→ 停 `3 s`。
   - **重要提醒**：双足机器人开环走 `8 s` 不一定刚好走 `4.000 m`。每次停稳时务必读取该段地面**实际物理停位**写入真值 JSON（`--gt-json`），这样算出的才是「里程计 vs 物理世界」的纯误差。

---

## 四、实机数据录制

> **上机安全红线**（详见 [14-K1定位实机上机与场地自适应配置方案.md](14-K1定位实机上机与场地自适应配置方案.md#L464-L468)）：严禁裸跑 `deploy/Firmware-Salvador/SetupK1.bash` 或未改造的 `install.bash`；现场建议有人牵保护绳虚随（不要拉扯施力）。

SSH 登录 K1 后确认话题并录包：

```bash
source /opt/ros/humble/setup.bash
ros2 topic list | grep -E "odometer|low_state"
ros2 topic hz /odometer_state

mkdir -p ~/odo_eval_bags && cd ~/odo_eval_bags
ros2 bag record -o route_4m_3m_circle_run1 /odometer_state /low_state
```

将录得的数据导出为 CSV（需包含表头 **`t_us,sdk_x,sdk_y,sdk_theta,imu_yaw,gyro_z`**，其中 `t_us` 为微秒时间戳，`sdk_x/y/theta` 来自 `Odometer`，`imu_yaw = imu_state.rpy[2]`，`gyro_z = imu_state.gyro[2]`；若直接走 FastDDS C++ SDK 也可按同样表头实时落盘 CSV）。

---

## 五、自动计算与统计

仓库已提供分析脚本 [tools/eval_k1_odom.py](file:///home/ibiruai/hywk-k1/tools/eval_k1_odom.py)，自动完成：**静止停顿检测与 5 阶段切分 → 轨迹 A/B 重构 → 分段误差与全程指标统计 → 尺度系数反算**。

### 5.1 运行方式

1. **标准跑法（每段基本踩在默认目标点，Stage 5 绕 1 整圈回到 `P4`）**：
   ```bash
   python3 tools/eval_k1_odom.py \
     --csv route_4m_3m_circle_run1.csv \
     --out-json route_run1_report.json \
     --plot route_run1_traj.png
   ```

2. **自定义每段实测真值（推荐，若停位与 `(4.0, 0)` / `(4.0, -3.0)` 有偏差或绕圈停在任意点 `P5`）**：
   新建 `gt_run1.json`（只填需要覆盖的段；Stage 5 若只测终点位姿、不统计绕圈整周角误差，可将 `dyaw_deg` 设为 `null`）：
   ```json
   {
     "stage1": {"x": 3.92, "y": -0.06, "yaw_deg": 1.2},
     "stage2": {"x": 3.92, "y": -0.06, "yaw_deg": -88.5, "dyaw_deg": -89.7},
     "stage3": {"x": 3.98, "y": -3.04, "yaw_deg": -89.0},
     "stage4": {"x": 3.98, "y": -3.04, "yaw_deg": -178.5, "dyaw_deg": -89.5},
     "stage5": {"x": 3.85, "y": -3.12, "yaw_deg": -176.0, "dyaw_deg": null}
   }
   ```
   执行对比：
   ```bash
   python3 tools/eval_k1_odom.py \
     --csv route_4m_3m_circle_run1.csv \
     --gt-json gt_run1.json \
     --out-json route_run1_report.json \
     --plot route_run1_traj.png
   ```

3. **如自动停顿切分失败（例如某段停顿不足 1 秒）**：
   可放宽 `--min-pause-s 0.6` / `--v-thresh 0.06`，或直接用 `--split-times-s t0,t1,t2,t3,t4,t5` 手动传入 6 个静止时刻（单位：相对起始秒数）。

### 5.2 输出统计指标解读

脚本会分别打印 **Traj A（纯 SDK）** 与 **Traj B（SDK 平移 + IMU 航向）** 的 5 段与全程报表：

- **Stage 1 / Stage 3（直行段）**：
  - `seg_chord` & `err`：本段里程计测得直行距离与误差（m）；
  - `scale`：单段建议尺度因子（$\Delta d_{\text{gt}} / \Delta d_{\text{odo}}$）；
  - `lat_drift`：本段侧向偏漂（m），排查左右腿对称性；
  - `cum_err`：截至该段末的全局累计位置误差（m）与航向误差（deg）。
- **Stage 2 / Stage 4（右转 90° 段）**：
  - `seg_dyaw` & `err`：本段测得转角与理论 `-90°`（或实测转角）误差；
  - `chord`：原地转弯期间里程计误计的**虚假平移距离**（m）。
- **Stage 5（绕圈段）**：
  - `seg_path`：绕圈段自身走过的弧长（m）；
  - `chord`：绕圈起止点间的净位移（若回到 `P4` 则直接反映绕圈闭合差）；
  - `seg_dyaw` & `err`：绕圈累计转角及误差。
- **SUMMARY（全程汇总）**：
  - `total_path`：全程累计路程（m）；
  - `final_pos_err` & `RTE (%)`：全程最终位置误差及占总路程百分比；
  - `final_yaw_err`：全程最终航向误差（deg）；
  - `recommended odom_scale_x`：结合 Stage 1（4 m）+ Stage 3（3 m）共 7 m 直行数据加权算出的推荐前向尺度因子；
  - `SDK jumps(>0.2m)`：统计是否发生单步超阈值跳变帧。

---

## 六、验收标准与参数回填

### 6.1 验收门槛参考

| 检查项 | 合格目标 | 超差排查方向 |
| :--- | :--- | :--- |
| **Stage 1 + Stage 3 直行精度** | 标定前若原始误差 `< 5%` 可保持默认；标定后 `< 5%`（草坪 `< 8%`），侧偏 `< 0.15 m` | 明显比例偏差按 `recommended odom_scale_x` 修正；单侧偏大检查左右腿零偏或步态不对称 |
| **Stage 2 + Stage 4 原地右转 90°** | 单次转角误差 `< 2°`，原地虚假平移 `< 0.10 m` | 对比 Traj A 与 Traj B：若 A 偏 B 准，说明必须走固件 `IMU yaw_diff` 融合路径 |
| **Stage 5 绕圈 & 全程汇总** | 绕圈后最终位置误差 `< 0.35–0.50 m`（`RTE < 3%–4%`），航向误差 `< 3°–4°` | 若直行准但绕圈误差猛增，说明转弯时线速度存在尺度衰减或离心打滑 |
| **单步跳变次数** | 正常行走期间 `jumps == 0` | 若频繁触发 `> 0.20 m` 跳变，检查模式切换或通信丢包 |

### 6.2 回填到 `field_config.json`

将 3 轮测试算出的平均 `recommended odom_scale_x`（结合必要的侧移校准 `odom_scale_y`）写入机器人 `/home/booster/etc/field_config.json`（见 [14-K1定位实机上机与场地自适应配置方案.md](14-K1定位实机上机与场地自适应配置方案.md#L96-L101)）：

```json
"odometer_calibration": {
  "use_sdk_odom": true,
  "odom_scale_x": 1.0,
  "odom_scale_y": 1.0,
  "sdk_jump_gate_m": 0.20
}
```

带入标定后的 `--scale-x` 重新运行一次 `tools/eval_k1_odom.py`（或实机复跑一轮 5 段路线），确认 `final_pos_err` 与各段误差明显收敛即完成标定闭环。

---

## 七、实机实测记录与结论（2026-12-08）

### 7.1 实测环境与接口特性确认

- **通信方式**：无线 WLAN `booster@192.168.20.243`（`3000M-EMMC_5G` 网段；有线直连口为 `192.168.10.102`）。
- **话题与频率**：
  - `/odometer_state`（`booster_interface/msg/Odometer`）与 `/low_state`（`booster_interface/msg/LowState`）在 `RELIABLE + VOLATILE` QoS 下均稳定以 **~365 Hz** 发布；
  - 测试期间通过 K1 端 `/home/booster/record_odom.py` 以 `~100 Hz` 同步记录 `t_us, sdk_x, sdk_y, sdk_theta, imu_yaw, gyro_z`；
  - 通过 Python SDK（`booster_robotics_sdk_python.B1LocoClient`）下发控制指令时，需设置 `FASTRTPS_DEFAULT_PROFILES_FILE=/opt/booster/BoosterRos2/fastdds_profile_udp_only.xml` 并在 `Init()` 后调用 `WaitForService(5000, True)`。
- **重要动力学与状态机特性**：
  - `Move(vx, vy, wz)` 的 `0.4` 并非 `0.4 m/s`：前向 `vx = 0.4` 起步加速约 `0.8 s`，稳态速度约 **`0.95–1.0 m/s`**；右转 `wz = -0.4` 稳态角速度约 `0.8–0.9 rad/s`（`2.0 s` 约转 `91°`）；
  - `kPrepare ↔ kWalking` 模式切换瞬间，`/odometer_state` 的 `sdk_theta` 会发生约 **`2.85–2.96 rad`** 的偏置跳变（与原始 `imu_yaw` 对齐/清偏置），进入 `kWalking` 稳态后全程与 `imu_state.rpy[2]` 高度一致。

### 7.2 实机测试数据汇总

| 测试轮次 | 指令与动作 | 里程计（Traj A / B）实测结果 | 备注与物理对比 |
| :--- | :--- | :--- | :--- |
| **`walk_2m_run1`** | `Move(0.4, 0, 0)` 持续 `5.0 s` | 切回 `kPrepare` 前（`t=9.30s`）：前向 `+3.806 m`，横向 `-0.660 m`，弦长 **`3.863 m`**，`dyaw = -20.84°` | 物理目测“走了三米有余”，证实 `vx=0.4` 实际接近 `~1.0 m/s` 且与里程计吻合 |
| **`walk_05s_run1`** | `Move(0.4, 0, 0)` 持续 `0.50 s` | 前探 `+0.043 m` 后急停回退，起止净位移 `-0.008 m`（弦长 `0.008 m`），`dyaw = +1.61°` | `0.50 s` 短于步态起步延迟，仅原地晃动踏步 |
| **`walk_4s_run1`** | `Move(0.4, 0, 0)` 持续 `4.00 s` | 前向 `+3.018 m`，横向 `-0.633 m`，弦长 **`3.083 m`**，`dyaw = -1.82°` | 中段航向一度右偏 ~`13°`，停稳回正 |
| **`walk_4s_run2`** | `Move(0.4, 0, 0)` 持续 `4.00 s` | `kWalking` 基准起算：前向 `+3.256 m`，横向 `-0.298 m`，弦长 **`3.269 m`**，`dyaw = -4.33°` | 用户核对直线物理距离：**基本没有误差** |
| **`turn_right_2s_run1`** | `Move(0, 0, -0.4)` 右转 `2.00 s` | `dyaw_sdk = -91.29°`，`dyaw_imu = -91.29°`；原地虚假平移弦长仅 **`0.0417 m`**（4.2 cm） | 峰值 `|gyro_z| = 1.537 rad/s`；双源转角完全一致 |
| **`route_4s_L90_2s`** | 直走 `4.00 s` → 左转 `2.00 s (wz=+0.4)` → 直走 `2.00 s` | 自动切出 4 个静止段（`jumps=0`）：<br>① 直走1：`+2.562 m`, 横向 `-0.318 m`, `dyaw=-12.49°`<br>② 左转：`+85.28°`, 虚假平移 `0.060 m`<br>③ 直走2：`+0.958 m`, 横向 `-0.081 m`, `dyaw=-1.39°`<br>**全程起终点距：`2.9908 m`**（终点 `(+2.946, +0.518) m`, `+71.40°`, 总弧长 `4.389 m`） | Traj A 与 Traj B 航向仅差 `0.01°`；物理实测起终点距离与里程计结果：**基本没有误差** |

### 7.3 最终结论与上机配置建议

1. **实机结论**：在当前测试地面条件下，Booster K1 原生足式里程计（`rt/odometer_state`）在直线推进、原地左右转向及「直行—转弯—直行」组合轨迹下的测量精度均满足定位需求，**基本无系统性尺度偏差**。
2. **参数落地**：`field_config.json` 中保持 `"use_sdk_odom": true`、`"odom_scale_x": 1.0`、`"odom_scale_y": 1.0`、`"sdk_jump_gate_m": 0.20` 即可，无需强行缩放。
3. **固件融合必要性**：实机已复现 `kPrepare ↔ kWalking` 切换时 `sdk_theta` 的约 `2.9 rad` 跳变，固件必须保留 `Sensor::odoHandler()` 的 `getRelativePosition` 增量 + `0.20 m` 跳变门限 + `LowState IMU yaw_diff` 融合机制。
4. **后续待补项**：若上**人造草坪赛场**或需频繁使用纯侧移（`vy`），建议在草坪上按同流程快速复核一次直行与侧移尺度。
