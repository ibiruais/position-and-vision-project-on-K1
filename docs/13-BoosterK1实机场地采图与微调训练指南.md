# 13 · Booster K1 实机场地采图、标注与 S3 微调训练全流程指南

> 本文档面向 **Booster K1 实机上场采图 → 预标与人工精修 → 数据集建库 → 基于 `s1_720v3` 微调（S3）→ Orin 引擎导出与部署** 全链路。
> 全程严格对齐本仓库已验证的 **方案 A（640×360 贴顶 + 下方 280 行纯黑补零）** 训练与推理契约，避免仿真到真机切换时因分辨率、通道顺序或数据同质化导致掉点。

---

## 0. 先对齐硬件与模型契约（上场前必读）

当前仓库最佳纯仿真基线模型为 `vision-train/runs/s1_720v3/weights/best.pt`（对应 ONNX：`vision-train/exports/s1_720v3_best.onnx`）。
在去场地拍照前，必须明确模型接口与真机相机的对应关系：

### 0.1 固定 9 类标签顺序（严禁打乱）

`data.yaml` 与 `classes.txt` 必须严格按以下 9 行顺序（来自 `deploy/Firmware-Salvador/vision/booster_vision/trt_6.2/impl.cpp`）：

| ID | 类别名 | 下游使用情况（`htwk_vision.cpp`） | 实机采图优先级 |
| --- | --- | --- | --- |
| `0` | `Ball` | 投地面发布 + 球单独 NMS（`0.25`） | **最高**（含脚下近景/遮挡/白线上球） |
| `1` | `Goalpost` | 固件里发布循环已注释，但仍需检测防误报 | **高**（单根前立柱） |
| `2` | `Person` | 下游未使用，但能防止把场边人/裁判误报成 `Opponent` | **中**（场边有人时必标） |
| `3` | `L_cross` | 投地面用于定位 | **高** |
| `4` | `T_cross` | 投地面用于定位 | **高** |
| `5` | `X_cross` | 投地面用于定位 | **高** |
| `6` | `Penalty_point` | 投地面用于定位 | **高** |
| `7` | `Opponent` | 投地面用于避障与策略（**仿真里为 0 张！**） | **最高**（实机最大补缺项） |
| `8` | `BR_marker` | 暂无下游使用 | 低（无样本可留空） |

### 0.2 预处理契约（为什么强依赖分辨率检查）

从 `deploy/Firmware-Salvador/CMakeLists.txt` 与 `trt_6.2/impl.cpp` 可知，K1 真机随硬件批次可能装有不同相机：

| 相机型号 | 编译选项 / ROS2 典型话题 | 原图分辨率 | 固件预处理方式 |
| --- | --- | --- | --- |
| **ZED2（HTWK K1 默认）** | `CAMERA_MODEL=zed2`<br>`/zed/zed_node/left/image_rect_color` | **`1280×720`** | 2×2 移位平均缩成 `640×360` **贴顶**，下方 280 行补黑 `0` |
| **RealSense** | `CAMERA_MODEL=realsense`<br>`/camera/camera/color/image_raw` | `1280×800` | 2×2 移位平均缩成 `640×400` 贴顶，下方 240 行补黑 `0` |
| **Booster Camera / D-Robotics** | `CAMERA_MODEL=booster_camera` / `DROBOTICS_CAMERA`<br>`/StereoNetNode/rectified_image` | `544×448` | 从第 48 行起截 `400` 行，左右各补 `48` 列黑边（`640×400` 贴顶） |
| **Orbbec** | `/camera/color/image_raw` | 视相机驱动配置而定 | 建议设为 `1280×720` 对齐 ZED2 |

> **关键结论**：`s1_720v3` 是按 **`1280×720` → `640×360` 贴顶** 训出来的。上真机第一步必须先查清你的 K1 发布出来的图像宽高到底是多少！如果也是 `1280×720`，可以直接无缝接现有 `make_top_aligned_dataset.py` 与 `s1_720v3` 权重；如果是 `544×448` 或 `1280×800`，需调整预处理脚本再微调。

---

## 1. 上场前准备清单

### 1.1 硬件与现场物品

- [ ] **Booster K1 实机**（确认电池电量充足，带备用电池或电源线；确认头部舵机活动正常）。
- [ ] **第 2 台机器人（或同款人形机器人/对手假人）**：强烈建议带至少 1 台用来拍 `Opponent`，否则只能等有比赛队伍时补采。
- [ ] **标准比赛足球**（准备比赛同款球，若有不同磨损/脏污程度更好）。
- [ ] **调试笔记本电脑**（Ubuntu，已装 `ssh` / `rsync` / `scp`）+ 现场路由器或手机热点（确保笔记本与 K1 在同一局域网）。
- [ ] **机器人遥控方式**：官方遥控手柄，或确认笔记本能 SSH 上 K1 发站立/低头/移动指令。
- [ ] **场地条件**：尽量覆盖真实比赛光照（头顶灯全开、侧窗自然光、半暗环境），至少留出一段无人员走动时间专门采“干净场内视角”。

### 1.2 安全注意事项

1. **绝不在未核查环境时运行 `deploy/Firmware-Salvador/SetupK1.bash` 或 `install.bash <IP>`**（上游脚本会覆盖系统配置，误用可能导致无法 SSH）。
2. **采图阶段不需要运行 HTWK 冠军固件或踢球策略**，只需要让 K1 **处于站立（或人工扶稳/吊起/蹲立）并能遥控移动与转头**，同时开启相机节点即可。
3. 采近距离低头脚下球（`0.25–1.0 m`）时，可先让 K1 站稳后关闭行走，只调头部 `pitch` / `yaw`，或由两人配合手动摆球与移动机器人，避免低头时踩球摔倒。

---

## 2. 上机第一步：检查 K1 相机话题与分辨率

通过网线或 Wi-Fi SSH 登录到 Booster K1 的机载计算单元（Jetson Orin）：

```bash
ssh booster@<K1_IP>
```

在 K1 终端中查看当前运行的 ROS2 话题（如果尚未起相机，请先按 K1 官方开机/demo 流程启动相机驱动，如 `zed_wrapper` 或 `StereoNetNode`）：

```bash
source /opt/ros/humble/setup.bash
ros2 topic list | grep -E "image|camera|StereoNet|zed"
```

查看图像话题的真实分辨率、编码格式和帧率（把 `<TOPIC>` 换成上一步查到的彩色图话题，优先选 `rect` 矫正后的彩色图或非压缩/压缩彩色图）：

```bash
# 1. 看话题类型（sensor_msgs/msg/Image 还是 CompressedImage）
ros2 topic info <TOPIC>

# 2. 看实时帧率
ros2 topic hz <TOPIC>

# 3. 看单帧的 width / height / encoding（只打印前 20 行避免刷屏 data 数组）
ros2 topic echo <TOPIC> --once | head -n 20
```

**记录下以下三项再开始采图**：
1. 话题名（例如 `/zed/zed_node/left/image_rect_color` 或 `/StereoNetNode/rectified_image`）
2. 分辨率（期望 **`width: 1280, height: 720`**）
3. 编码（常见 `bgra8`、`bgr8`、`rgb8` 或 `jpeg`）

---

## 3. 实机采图执行方式（推荐方式 A）

仓库里有三种采图方式，**强烈推荐方式 A**（可控、零冗余连拍、直接落盘标准命名）；如果你不想上传脚本，可用方式 B。

### 方式 A（最推荐）：轻量 ROS2 交互式采图脚本 `k1_real_capture.py`

这个脚本专门借鉴了 `s1_720v3` 的成功经验：
- 支持 **手动按键单张抓拍（按 `Enter` 或 `Space`）** —— 走一步、调好头角、停稳拍 1 张，彻底杜绝连拍废片；
- 支持 **自动节流间隔拍（如 `--interval 1.2`）** —— 适合边缓慢遥控走动/扫头边采少量动态模糊帧；
- **内置分辨率校验**（默认 `--expect-w 1280 --expect-h 720`，防采错分辨率）；
- 自动按 `images/frame_XXXXXX.png`（或 `.jpg`）保存，直接符合 `vision-train/data/k1_real/<batch>/images/` 结构。

在 K1 上新建 `~/k1_real_capture.py`：

```python
#!/usr/bin/env python3
"""Booster K1 实机 ROS2 采图脚本（支持手动单拍 & 定时节流自动拍）。"""
import argparse
import sys
import termios
import threading
import tty
from datetime import datetime
from pathlib import Path

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage, Image


def imgmsg_to_bgr(msg: Image) -> np.ndarray:
    h, w, enc = msg.height, msg.width, msg.encoding.lower()
    buf = np.frombuffer(msg.data, dtype=np.uint8)
    if enc == "bgr8":
        return buf.reshape(h, w, 3).copy()
    if enc == "rgb8":
        return cv2.cvtColor(buf.reshape(h, w, 3), cv2.COLOR_RGB2BGR)
    if enc == "bgra8":
        return cv2.cvtColor(buf.reshape(h, w, 4), cv2.COLOR_BGRA2BGR)
    if enc == "rgba8":
        return cv2.cvtColor(buf.reshape(h, w, 4), cv2.COLOR_RGBA2BGR)
    if enc in ("yuv422", "uyvy"):
        return cv2.cvtColor(buf.reshape(h, w, 2), cv2.COLOR_YUV2BGR_UYVY)
    if enc in ("yuyv", "yuv422_yuy2"):
        return cv2.cvtColor(buf.reshape(h, w, 2), cv2.COLOR_YUV2BGR_YUY2)
    raise ValueError(f"Unsupported Image encoding: {msg.encoding}")


class RealCaptureNode(Node):
    def __init__(self, args):
        super().__init__("k1_real_capture")
        self.args = args
        self.out_dir = Path(args.out).expanduser() / args.tag / "images"
        self.out_dir.mkdir(parents=True, exist_ok=True)

        self.lock = threading.Lock()
        self.latest_bgr = None
        self.latest_stamp = 0.0
        self.saved = 0
        self.last_auto_save = 0.0
        self.warned_size = False

        if args.compressed:
            self.create_subscription(
                CompressedImage, args.topic, self.on_compressed, qos_profile_sensor_data
            )
        else:
            self.create_subscription(
                Image, args.topic, self.on_raw, qos_profile_sensor_data
            )
        self.get_logger().info(
            f"Subscribed to {args.topic} (compressed={args.compressed}), saving to {self.out_dir}"
        )

    def _handle_frame(self, bgr: np.ndarray, stamp: float):
        h, w = bgr.shape[:2]
        if (self.args.expect_w and w != self.args.expect_w) or (
            self.args.expect_h and h != self.args.expect_h
        ):
            if not self.warned_size:
                self.get_logger().error(
                    f"Size mismatch! got {w}x{h}, expected {self.args.expect_w}x{self.args.expect_h}"
                )
                self.warned_size = True
            return

        with self.lock:
            self.latest_bgr = bgr
            self.latest_stamp = stamp

        if self.args.mode == "auto":
            now = self.get_clock().now().nanoseconds * 1e-9
            if now - self.last_auto_save >= self.args.interval:
                self.save_latest(reason="auto")
                self.last_auto_save = now

    def on_raw(self, msg: Image):
        bgr = imgmsg_to_bgr(msg)
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        self._handle_frame(bgr, stamp)

    def on_compressed(self, msg: CompressedImage):
        arr = np.frombuffer(msg.data, dtype=np.uint8)
        bgr = cv2.imdecode(arr, cv2.IMREAD_COLOR)
        if bgr is None:
            return
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        self._handle_frame(bgr, stamp)

    def save_latest(self, reason: str = "manual") -> bool:
        with self.lock:
            if self.latest_bgr is None:
                print("\r[WARN] 尚未收到图像帧，检查话题是否正确！", flush=True)
                return False
            img = self.latest_bgr.copy()
        ext = "png" if self.args.png else "jpg"
        fname = self.out_dir / f"frame_{self.saved:06d}.{ext}"
        if self.args.png:
            cv2.imwrite(str(fname), img, [cv2.IMWRITE_PNG_COMPRESSION, 1])
        else:
            cv2.imwrite(str(fname), img, [cv2.IMWRITE_JPEG_QUALITY, 95])
        self.saved += 1
        h, w = img.shape[:2]
        print(f"\r[{reason}] saved #{self.saved:04d} ({w}x{h}) -> {fname.name}", flush=True)
        return True


def key_loop(node: RealCaptureNode, stop_evt: threading.Event):
    fd = sys.stdin.fileno()
    old = termios.tcgetattr(fd)
    print("\n操作键：[Enter / 空格] 拍 1 张 | [q] 退出\n", flush=True)
    try:
        tty.setcbreak(fd)
        while not stop_evt.is_set():
            ch = sys.stdin.read(1)
            if ch in (" ", "\n", "\r"):
                node.save_latest("manual")
            elif ch in ("q", "Q"):
                stop_evt.set()
                break
    finally:
        termios.tcsetattr(fd, termios.TCSADRAIN, old)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--topic", required=True, help="彩色图像话题")
    ap.add_argument("--compressed", action="store_true", help="话题为 CompressedImage 时加上")
    ap.add_argument("--out", default="~/k1_capture", help="根目录")
    ap.add_argument("--tag", default=datetime.now().strftime("%Y%m%d_k1_batch1"), help="批次名")
    ap.add_argument("--mode", choices=("manual", "auto"), default="manual", help="manual=按键拍, auto=定时拍")
    ap.add_argument("--interval", type=float, default=1.2, help="auto 模式保存间隔（秒）")
    ap.add_argument("--expect-w", type=int, default=1280, help="期望宽度（0 表示不校验）")
    ap.add_argument("--expect-h", type=int, default=720, help="期望高度（0 表示不校验）")
    ap.add_argument("--png", action="store_true", help="存无损 PNG（默认 95 质量 JPG，省空间）")
    args = ap.parse_args()

    rclpy.init()
    node = RealCaptureNode(args)
    stop_evt = threading.Event()
    t = None
    if args.mode == "manual":
        t = threading.Thread(target=key_loop, args=(node, stop_evt), daemon=True)
        t.start()
    try:
        while rclpy.ok() and not stop_evt.is_set():
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        pass
    finally:
        stop_evt.set()
        if t is not None:
            t.join(timeout=0.5)
        print(f"\n采集结束，共保存 {node.saved} 张 -> {node.out_dir}")
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
```

#### 实机运行示例（按场景分批建文件夹！）

```bash
source /opt/ros/humble/setup.bash

# 1. 手动单拍（推荐用于 80% 的静态清晰帧：脚下球、角点、对手、负样本）
python3 ~/k1_real_capture.py \
  --topic /zed/zed_node/left/image_rect_color \
  --tag 20261203_k1_feet_ball \
  --mode manual

# 2. 如果你订阅的是 /compressed 话题：加 --compressed
python3 ~/k1_real_capture.py \
  --topic /zed/zed_node/left/image_rect_color/compressed \
  --compressed \
  --tag 20261203_k1_corners \
  --mode manual

# 3. 定时自动拍（仅用于采 20% 机器人慢走/扫头时的真实运动模糊帧，间隔 >= 1.2s）
python3 ~/k1_real_capture.py \
  --topic /zed/zed_node/left/image_rect_color \
  --tag 20261203_k1_walk_blur \
  --mode auto --interval 1.2
```

> **提示**：如果你的 K1 用的是 `544×448` 的 Booster Camera，把 `--expect-w 544 --expect-h 448`（或 `--expect-w 0 --expect-h 0`）。

---

### 方式 B（备选，免传脚本）：直接用 `k1-robocupdemo` 自带的 `save_data`

`k1-robocupdemo` 里的 `vision_node` 本身内置了 `DataLogger`（源码见 `k1-robocupdemo/src/vision/include/booster_vision/base/data_logger.hpp`），会把收到的彩色图存成 `~/Workspace/vision_log/<时间戳>/color_<ts>.jpg`。

**⚠️ 重要避坑**：源码 `data_logger.hpp` 第 63–79 行默认 `save_data_nonstationary: true`，如果采集时没有同时运行发布头部 `pose_data` 的节点，`pose_data` 恒为空，`angle > 1.5 || distance > 0.05` 永远不成立，**会导致一张图都不存！**

如果使用方式 B，务必先修改或覆盖 `vision_local.yaml`：
```yaml
misc:
  save_data_nonstationary: false   # 关闭位姿门控，避免不存图
```
然后启动：
```bash
ros2 launch vision launch.py save_data:=true save_depth:=false save_fps:=1
```
拍完后把 `~/Workspace/vision_log/<时间戳>/color_*.jpg` 挑出清晰不重复的图拷回工作站（注意过滤掉刚开机/搬运时拍到的废图）。

---

## 4. 实机场地采图规划（张数、配比、机位与避坑清单）

根据我们在仿真 `s1_720v2`（1369/1600 连拍同质化）和 `s1_720v3`（离散视角 + 脚下球 + 多样负样本 → Ball mAP50 0.993）中总结出的经验，实机采图**宁缺毋滥、重在覆盖多样性**。

### 4.1 总体数量与阶段划分

| 阶段 | 建议张数 | 用途 | 划分铁律 |
| --- | --- | --- | --- |
| **Phase 1：首轮探路 + 锁定测试集** | **300–500 张** | 建 **固定真机验证/测试集 `k1_real_val`** | **独立拍摄场次**（单独场地时间/独立批次），**终身不进训练集**，绝不与训练集从同一段连续录像随机拆分！ |
| **Phase 2：正式微调训练集** | **1,200–2,000 张** | 建 **`k1_real_train`**，用于 S3 微调 | 分成 **5–8 个独立批次目录**，每批次专注一个任务或一个光照时段 |

### 4.2 各类场景配比清单（直接照表打卡拍）

假设 Phase 2 共采 **1,500 张**，按下面配比分成独立批次目录：

| 批次目录建议名 | 占比 / 建议张数 | 怎么拍（机位、距离、头角、站姿） | 重点覆盖的难点 |
| --- | --- | --- | --- |
| `k1_real_feet_ball` | **20%（~300 张）** | 球放在 K1 脚前 **0.25–1.10 m**，把 K1 头部俯仰 `pitch` 压低到 **0.35–0.83 rad**；球分别放正前方、左脚外侧、右脚外侧、贴近脚尖；每摆一个位置拍 1 张 | 解决近距离大球（`w >= 120 px`）、底边球（`cy >= 0.75`）、球被 K1 自己脚面/小腿部分遮挡 |
| `k1_real_opponent` | **22%（~330 张）** | **仿真 0 样本的最大缺口！** 放 1–2 台 K1（或同尺寸机器人）在场内，距离 **0.8–8.0 m**：<br>• 正面、侧面、背面、斜 45°<br>• 行走抬腿姿态、**倒地躺平/侧卧姿态**<br>• **2 台机前后遮挡**、人机同框、机器人挡住一半球/门柱 | 让模型学会在真机灯光和涂装下认出 `Opponent`（7），并区分“站着的机器”与“倒下的机器” |
| `k1_real_ball_midfar` | **18%（~270 张）** | 球在 **1.5–8.0 m** 全场分布：<br>• 球恰好压在白线/中圈/点球点上<br>• 球在球门网前或门柱旁<br>• 球在顺光、逆光、顶灯高反光、阴影交界处 | 克服白线与球混淆、真实灯光高光与反光导致的球漏检 |
| `k1_real_corners_goal` | **18%（~270 张）** | 走近并环顾 14×9 m 场地特征：<br>• 禁区角 `L_cross`、边线/禁区线 `T_cross`、中圈 `X_cross`、点球点 `Penalty_point`<br>• `1.5–4.0 m` 近景完整球门立柱 `Goalpost` + `4–10 m` 远景门柱（尤其**白门柱叠在白墙/白围板/窗户前**） | 纠正透视角度斜视交点畸变、白色门柱融入白色背景板问题 |
| `k1_real_neg_mixed` | **15%（~225 张）** | **纯负样本（全 0 框，必须无任何目标！）**：<br>• 面向场外围板、墙面、看台（确保画面里没有球/门柱/交点/对手）<br>• 面向纯绿色草皮<br>• **面向无交点的纯白直线、中圈纯弧线**（极重要！专治白线误报 `L/T_cross`）<br>• 低头空看自己双脚与草皮（视野无球） | 专杀真机实场背景误报（白墙误报球、纯白线误报 `L/T`、反光点误报点球点） |
| `k1_real_person_motion` | **7%（~105 张）** | 1. 裁判/队友站在场边或走过（标 `Person`）；<br>2. 启用 `--mode auto --interval 1.2`，让 K1 慢速行走 + 缓慢左右转头时抓拍（约占总样本 10–20% 动态模糊，不必全放一个目录，也可分散到前面各批次里混入少量行走抓拍） | 防止把场边人误认成 `Opponent`，并让模型适应真实行走时的轻微运动模糊 |

> **实操小技巧（提升 3 倍采图效率）**：
> - **拍每张之前至少改变以下 2 项中的 1 项**：① K1 在场上的位置/朝向；② K1 头部俯仰/偏航角；③ 球或对手的位置/姿态。
> - **如果场地灯可以开关或窗帘能拉动**：把 Phase 2 分成 **2~3 种光照条件**（比如上午自然光+顶灯、拉帘纯室内灯、傍晚关部分灯），每种光照都覆盖上述场景，泛化提升最明显。
> - **拍“固定真机测试集 `k1_real_val`”时**：选一个独立的时段或半场方向拍 300 张（覆盖上述全部 6 类，含约 45 张纯负样本），**拍完立即封存为 `val`**。

---

## 5. 数据回传、贴顶预标注与人工精修

### 5.1 回传到工作站

在工作站（`hywk-k1` 所在电脑）执行：

```bash
mkdir -p /home/ibiruai/hywk-k1/vision-train/data/k1_real
rsync -avP booster@<K1_IP>:~/k1_capture/ /home/ibiruai/hywk-k1/vision-train/data/k1_real/
```

确认目录结构如下（每批独立目录，保留原图分辨率 `1280×720` 不覆盖）：

```text
vision-train/data/k1_real/
├── 20261203_k1_val/          # 独立测试/验证集（300~400 张，严禁进训练）
│   ├── images/
│   └── labels/
├── 20261203_k1_feet_ball/
├── 20261203_k1_opponent/
├── 20261203_k1_ball_midfar/
├── 20261203_k1_corners_goal/
└── 20261203_k1_neg_mixed/
```

为每个批次创建 `labels/` 目录与固定 9 类 `classes.txt`：

```bash
cd /home/ibiruai/hywk-k1/vision-train
for d in data/k1_real/*/; do
  mkdir -p "${d}labels"
  printf "Ball\nGoalpost\nPerson\nL_cross\nT_cross\nX_cross\nPenalty_point\nOpponent\nBR_marker\n" > "${d}labels/classes.txt"
done
```

### 5.2 用现有 `s1_720v3` 模型做“贴顶对齐预标注”（大幅省人力）

> **⚠️ 注意坐标陷阱**：
> `s1_720v3_best.onnx` 是在 **`640×640` 贴顶图（有效画面 `y=0..360`，下方 `360..640` 全黑）** 上训练的，不能直接拿 `yolo predict` 跑 `1280×720` 原图，否则比例和 padding 会错位。
> **正确做法**：先把 `1280×720` 原图做 `2×2` 贴顶推理，再把检测框的 `cy` 和 `h` 乘回 `1 / 0.5625`（即 `× 640 / 360`），写成 **对应 `1280×720` 原图的标准 YOLO `.txt` 标签**，然后直接用 `labelImg` 在高清 `1280×720` 原图上检查修改！

你可以直接在工作站跑下面这段一次性预标注命令（确保 `s1_720v3_best.onnx` 或 `best.pt` 在本地，`neg_mixed` 负样本批次**跳过预标注**，保持全空 `.txt` 即可）：

```bash
cd /home/ibiruai/hywk-k1/vision-train
~/venvs/hywk-yolo/bin/python - <<'PY'
from pathlib import Path
import numpy as np
from PIL import Image
from ultralytics import YOLO

BATCH = "20261203_k1_feet_ball"  # 逐个正样本批次替换，纯负样本不要跑！
CONF = 0.25

model = YOLO("runs/s1_720v3/weights/best.pt")
img_dir = Path(f"data/k1_real/{BATCH}/images")
lbl_dir = Path(f"data/k1_real/{BATCH}/labels")
lbl_dir.mkdir(parents=True, exist_ok=True)

imgs = sorted(list(img_dir.glob("*.png")) + list(img_dir.glob("*.jpg")))
for idx, p in enumerate(imgs, 1):
    with Image.open(p) as im:
        rgb = np.asarray(im.convert("RGB"), dtype=np.uint8)
    h, w = rgb.shape[:2]
    assert (w, h) == (1280, 720), f"{p}: {w}x{h}"
    blk = (
        (rgb[0::2, 0::2] >> 2)
        + (rgb[0::2, 1::2] >> 2)
        + (rgb[1::2, 0::2] >> 2)
        + (rgb[1::2, 1::2] >> 2)
    ).astype(np.uint8)
    canvas = np.zeros((640, 640, 3), dtype=np.uint8)
    canvas[:360, :640, :] = blk

    res = model.predict(canvas, imgsz=640, conf=CONF, iou=0.45, verbose=False)[0]
    lines = []
    for box in res.boxes:
        cid = int(box.cls[0])
        cx, cy, bw, bh = box.xywhn[0].tolist()
        # 从 640x640 贴顶画布反算回 1280x720 原图归一化坐标
        cy_orig = cy / 0.5625
        bh_orig = bh / 0.5625
        if 0.0 <= cy_orig <= 1.0 and bh_orig > 0:
            lines.append(f"{cid} {cx:.6f} {cy_orig:.6f} {bw:.6f} {bh_orig:.6f}")
    (lbl_dir / f"{p.stem}.txt").write_text("\n".join(lines) + ("\n" if lines else ""))
    if idx % 50 == 0 or idx == len(imgs):
        print(f"[{BATCH}] pre-labeled {idx}/{len(imgs)}")
PY
```

### 5.3 启动 `labelImg` 人工精修

参照 [docs/guide/01-labelimg.md](file:///home/ibiruai/hywk-k1/docs/guide/01-labelimg.md)，在桌面终端直接打开某个 `k1_real` 批次（**务必确认右上/左侧工具栏保存格式是 `YOLO`**）：

```bash
BATCH="20261203_k1_feet_ball"
/home/ibiruai/venvs/labelimg2/bin/labelImg \
  "/home/ibiruai/hywk-k1/vision-train/data/k1_real/$BATCH/images" \
  "/home/ibiruai/hywk-k1/vision-train/data/k1_real/$BATCH/labels/classes.txt" \
  "/home/ibiruai/hywk-k1/vision-train/data/k1_real/$BATCH/labels"
```

（如果是纯负样本批次，也要用 `labelImg` 或看图工具快速过一遍，确认没有任何误入的球、门柱、交点或对手；凡是有目标的图要么删图、要么补标移出负样本批次。）

---

## 6. 实机人工标注规范（决定最终精度的关键）

人工修框时请严格遵守以下规则，**与仿真训练标注保持 1:1 语义一致**：

1. **宁可标小边缘目标，也不要漏标制造“假负样本”**
   - `s1_720v3` 排查已证明：画面底边或左右边缘被截断只露出一半的球、部分入镜的门柱/机器人，只要人眼能明确认出，**就必须拉框标上**。不标会被 YOLO 当成负样本惩罚，导致真机球在脚边边缘时突然丢框。
   - **纯负样本帧也要生成空的 `.txt` 文件**（0 字节）：确保 `images/` 和 `labels/` 一一对应。
2. **`Ball (0)`**：紧贴可见球体边缘画框（被脚遮挡一部分时，只框可见区域或紧凑包络，不要把整只脚框进去）。
3. **`Goalpost (1)`**：**只框每一根竖直的前门柱**（紧贴单根白柱，从底端到顶端），**不要把整座球门（含横梁和球网）框成一个大框**！与仿真 `detection_utils.py` 对齐。
4. **`L_cross (3)` / `T_cross (4)` / `X_cross (5)` / `Penalty_point (6)`**：
   - 以交点中心或点球点为中心，画一个大约对应实际地面 **`0.3 m × 0.3 m` 范围** 的紧凑框（近大远小，框里包含交点及紧邻一小段白线交叉口即可，不要框几米长的白线）。
   - **纯直白线、纯圆弧线（无交叉）绝对不标！**
5. **`Opponent (7)` vs `Person (2)`**：
   - 场上同类型机器人（无论站立、行走还是倒地）：全部标为 `Opponent (7)`，框紧贴机器人全身轮廓。
   - 场边裁判、操作员、路过人员：标为 `Person (2)`。

### 标注完成后的自动化体检

对每个批次跑 `dataset_stats.py`，确认 `bad=0`、`missing_labels=0`、`missing_images=0`（空标签数 `empty` 仅在负样本中大量出现，正样本批次 `empty` 应接近 0）：

```bash
cd /home/ibiruai/hywk-k1/vision-train
~/venvs/hywk-yolo/bin/python scripts/dataset_stats.py data/k1_real/20261203_k1_feet_ball
```

---

## 7. 建库与 S3 微调训练（基于 `s1_720v3` 方案 A）

### 7.1 Zero-Shot 基线测评（微调前先测一轮 `s1_720v3`）

先把 `k1_real_val` 转为贴顶黑边验证集，测一下纯仿真训出来的 `s1_720v3` 在真机图上的起点分数：

```bash
cd /home/ibiruai/hywk-k1/vision-train

# 1. 建纯实机测试集清单
~/venvs/hywk-yolo/bin/python scripts/build_dataset.py --name k1_real_val_raw \
  --sim-train data/k1_real/20261203_k1_val \
  --sim-val data/k1_real/20261203_k1_val

# 2. 转为 640x640 贴顶黑边无损 PNG
~/venvs/hywk-yolo/bin/python scripts/make_top_aligned_dataset.py \
  --src data/k1_real_val_raw --out data/k1_real_val_top --val-only

# 3. 用 hywk-train 容器测 s1_720v3 在真机验证集上的基线
docker start hywk-train
docker exec hywk-train bash -lc '
  cd /home/ibiruai/hywk-k1/vision-train
  /home/ibiruai/venvs/hywk-yolo-gpu/bin/yolo detect val \
    model=runs/s1_720v3/weights/best.pt \
    data=data/k1_real_val_top/data.yaml \
    imgsz=640 batch=12 device=0 workers=0
'
```

### 7.2 拼装 S3 混合微调数据集（实机 + 仿真 + 可选 TORSO-21）

**千万不要只用少量实机图单训而不混仿真/TORSO**，否则模型容易在之前已经满分的角度和标线上发生“灾难性遗忘”。
推荐比例：**实机全部训练批次 + 仿真 `sim_720p_v3`（约 1:1 到 1:1.5 配比，含 `feet_ball`/`corners`/`mixed`/`neg`）**；如果需要进一步加强多场地泛化，也可按 `docs/06` 加 TORSO-21。

```bash
cd /home/ibiruai/hywk-k1/vision-train

# 1. 拼装原图清单（注意：所有实机训练批进 --sim-train，独立真机验证批进 --sim-val）
~/venvs/hywk-yolo/bin/python scripts/build_dataset.py --name s3_k1_mix \
  --sim-train data/k1_real/20261203_k1_feet_ball \
  --sim-train data/k1_real/20261203_k1_opponent \
  --sim-train data/k1_real/20261203_k1_ball_midfar \
  --sim-train data/k1_real/20261203_k1_corners_goal \
  --sim-train data/k1_real/20261203_k1_neg_mixed \
  --sim-train data/sim/20261130_720p_v3_feet_ball_clean \
  --sim-train data/sim/20261130_720p_v3_corners_clean \
  --sim-train data/sim/20261130_720p_v3_mixed_clean \
  --sim-train data/sim/20261130_720p_v3_neg \
  --sim-val data/k1_real/20261203_k1_val

# 2. 统一转为 640x640 贴顶黑边无损 PNG 数据集
~/venvs/hywk-yolo/bin/python scripts/make_top_aligned_dataset.py \
  --src data/s3_k1_mix --out data/s3_k1_mix_top
```

### 7.3 启动 S3 微调训练（延续 `s1_720v3` 超参，学习率减半）

在运行训练前记得关闭 Booster Studio 仿真/渲染进程，保证宿主机可用内存充足，并固定 **`workers=0`**（避免本机 15 GB 内存被多进程 DataLoader 触发 OOM 颠簸）：

```bash
docker start hywk-train
docker exec hywk-train bash -lc '
  cd /home/ibiruai/hywk-k1/vision-train
  /home/ibiruai/venvs/hywk-yolo-gpu/bin/yolo detect train \
    data=data/s3_k1_mix_top/data.yaml \
    model=runs/s1_720v3/weights/best.pt \
    imgsz=640 epochs=50 batch=12 device=0 workers=0 \
    optimizer=SGD lr0=0.004 lrf=0.05 \
    flipud=0.0 fliplr=0.5 translate=0.05 scale=0.35 \
    mosaic=0.3 close_mosaic=15 \
    project=runs name=s3_k1_real exist_ok=True plots=False
'
```

### 7.4 双重回归验证（真机涨点 + 仿真不退化）

训练完成后，分别在**实机验证集**与**仿真回归集**上跑 `val`：

```bash
# 1. 实机独立验证集（重点看 Ball、Opponent、L/T/X、Penalty_point 的 mAP50 与 Recall）
docker exec hywk-train bash -lc '
  cd /home/ibiruai/hywk-k1/vision-train
  /home/ibiruai/venvs/hywk-yolo-gpu/bin/yolo detect val \
    model=runs/s3_k1_real/weights/best.pt \
    data=data/k1_real_val_top/data.yaml \
    imgsz=640 batch=12 device=0 workers=0
'

# 2. 仿真贴顶验证集回归（确认没有忘掉仿真场景与脚下球）
docker exec hywk-train bash -lc '
  cd /home/ibiruai/hywk-k1/vision-train
  /home/ibiruai/venvs/hywk-yolo-gpu/bin/yolo detect val \
    model=runs/s3_k1_real/weights/best.pt \
    data=data/sim_720p_v3_top/data.yaml \
    imgsz=640 batch=12 device=0 workers=0
'
```

**推荐验收门槛**：
- 实机独立验证集 `Ball` mAP50 ≥ `0.85`（最好 ≥ `0.90`）、`Opponent` mAP50 ≥ `0.80`；
- 在纯负样本图片上跑 `predict(conf=0.2)` 误报率明显低于 `s1_720v3`；
- 仿真验证集 `sim_720p_v3_top` all mAP50 保持在 `0.93+` 以上（无明显遗忘）。

---

## 8. 导出 ONNX、C++ 等价校验与 Orin 真机部署提醒

### 8.1 导出 ONNX 与离线等价检查

```bash
cd /home/ibiruai/hywk-k1/vision-train
~/venvs/hywk-yolo/bin/yolo export \
  model=runs/s3_k1_real/weights/best.pt \
  format=onnx imgsz=640 opset=17 simplify=False

cp runs/s3_k1_real/weights/best.onnx exports/s3_k1_real_best.onnx
```

检查输入输出形状必须为 `[1, 3, 640, 640] -> [1, 13, 8400]`，并用现有离线验证工具链在几百张实机图上跑一遍 C++ `ort_det_check` + `det_compare.py`（确保 `IoU min/mean = 1.0000`）。

### 8.2 部署到 Booster K1 实机 Orin 时的 3 个必检项

1. **TensorRT `.engine` 必须在 K1 的 Jetson Orin 本机现编**（x86 4060 编出的引擎架构为 `sm_89`，Orin 为 `sm_87` 且需与机上 TensorRT 版本完全一致）：
   ```bash
   # 在 K1 的 Jetson Orin 上执行
   /usr/src/tensorrt/bin/trtexec \
     --onnx=s3_k1_real_best.onnx \
     --saveEngine=best_orin_0710_10.3.engine \
     --fp16
   ```
   若部署进 HTWK 冠军固件，引擎默认读取路径为 `/home/booster/etc/booster_vision/best_orin_0710_10.3.engine`。

2. **部署进 `deploy/Firmware-Salvador` 前，必须修复 `trt_6.2/impl.cpp` 的两处旧代码 Bug**（可对照 `sim/Firmware-Salvador/vision/booster_vision/ort/impl.cpp` 已修复版本）：
   - **越界行比较 Bug**（原文件第 304 行）：`if (src_y >= CAMERA_WIDTH)` 把纵坐标和宽度 `1280` 比较，导致 `1280×720` 下读取第 `720..799` 行越界内存！应改为 `if (src_y + 1 >= src_h || src_x + 1 >= src_w)`；
   - **BGR / RGB 通道顺序 Bug**（原文件第 321–323 行）：原版把 `b_avg` 写入 `r_plane`、把 `r_avg` 写入 `b_plane`，实际喂给网络的是 BGR，而 Ultralytics 模型按 RGB 训练！需修正为 `r_plane = r_avg`, `g_plane = g_avg`, `b_plane = b_avg`（即启用类似 `DETECTOR_INPUT_RGB` 的逻辑）。

3. **先上真机离线/静态看框验证，再上场踢球**：
   把新模型放上 K1 后，先抱起或让 K1 原地站立，把球和另一台机器人分别放在脚前、3 m 处、5 m 处、白线上，在订阅可视化或日志里确认检测框类别、置信度、地面投影距离都正确，再切入自主行走与比赛策略。
