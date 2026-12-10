#!/usr/bin/env python3
"""Booster K1 onboard live camera + telemetry HTTP monitor & photo capture node.

Runs on K1 (ROS2 Humble). Subscribes to a camera topic (default /boostercamera/head/rgb)
and optional telemetry topics (/odometer_state, /low_state, /joint_states), serves an
MJPEG stream + web control UI over HTTP (default :8790), and saves full-resolution
images plus JSONL metadata on trigger (web button, HTTP API, auto interval, or TTY key).
"""

from __future__ import annotations

import argparse
import json
import math
import os
import signal
import subprocess
import sys
import termios
import threading
import time
import tty
from datetime import datetime
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from typing import Any, Dict, Optional
from urllib.parse import parse_qs, urlparse

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage, Image, JointState

try:
    from booster_interface.msg import LowState, Odometer  # type: ignore

    HAS_BOOSTER_MSG = True
except ImportError:
    HAS_BOOSTER_MSG = False

try:
    import booster_robotics_sdk_python as booster_sdk  # type: ignore

    HAS_BOOSTER_SDK = True
except ImportError:
    HAS_BOOSTER_SDK = False

try:
    from vision_interface.msg import Detections as SoccerDetections  # type: ignore

    HAS_SOCCER_DET = True
except ImportError:
    HAS_SOCCER_DET = False

try:
    from detection.msg import DetectionMsgs as GeneralDetections  # type: ignore

    HAS_GENERAL_DET = True
except ImportError:
    HAS_GENERAL_DET = False

HEAD_YAW_MIN, HEAD_YAW_MAX = -0.95, 0.95
HEAD_PITCH_MIN, HEAD_PITCH_MAX = -0.25, 0.70

DET_COLORS = {
    "Ball": (0, 140, 255),
    "Goalpost": (255, 180, 0),
    "Opponent": (220, 60, 220),
    "Person": (0, 220, 255),
    "LCross": (80, 230, 100),
    "TCross": (80, 230, 100),
    "XCross": (80, 230, 100),
    "PenaltyPoint": (60, 255, 180),
    "BRMarker": (200, 160, 255),
}


def draw_detections_on_bgr(img: np.ndarray, dets: list[Dict[str, Any]]) -> np.ndarray:
    vis = img.copy()
    h, w = vis.shape[:2]
    for d in dets:
        x1 = max(0, min(w - 1, int(d["xmin"])))
        y1 = max(0, min(h - 1, int(d["ymin"])))
        x2 = max(0, min(w - 1, int(d["xmax"])))
        y2 = max(0, min(h - 1, int(d["ymax"])))
        label = str(d["label"])
        conf = float(d["conf"])
        color = DET_COLORS.get(label, (120, 220, 255))
        cv2.rectangle(vis, (x1, y1), (x2, y2), color, 2)
        txt = f"{label} {conf:.2f}"
        pos = d.get("pos")
        if pos and len(pos) >= 2 and (abs(pos[0]) + abs(pos[1])) > 0.01:
            txt += f" {math.hypot(pos[0], pos[1]):.1f}m"
        (tw, th), _ = cv2.getTextSize(txt, cv2.FONT_HERSHEY_SIMPLEX, 0.46, 1)
        ty_bg = max(th + 4, y1)
        cv2.rectangle(vis, (x1, ty_bg - th - 4), (min(w - 1, x1 + tw + 6), ty_bg), color, -1)
        cv2.putText(vis, txt, (x1 + 3, ty_bg - 3), cv2.FONT_HERSHEY_SIMPLEX, 0.46, (15, 15, 15), 1, cv2.LINE_AA)
    return vis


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
    if enc == "nv12":
        yuv = buf[: h * 3 // 2 * w].reshape((h * 3 // 2, w))
        return cv2.cvtColor(yuv, cv2.COLOR_YUV2BGR_NV12)
    if enc in ("mono8", "8uc1"):
        return cv2.cvtColor(buf.reshape(h, w), cv2.COLOR_GRAY2BGR)
    raise ValueError(f"Unsupported Image encoding: {msg.encoding}")


INDEX_HTML = """<!doctype html>
<html lang="zh-CN">
<head>
<meta charset="utf-8">
<title>K1 实机相机实时监控与采图</title>
<style>
  *{box-sizing:border-box}
  body{margin:0;padding:16px;background:#111317;color:#eef1f5;font-family:system-ui,-apple-system,sans-serif}
  .wrap{max-width:1160px;margin:0 auto;display:grid;grid-template-columns:1fr 330px;gap:16px}
  @media(max-width:900px){.wrap{grid-template-columns:1fr}}
  .card{background:#1a1e25;border:1px solid #2b313c;border-radius:10px;padding:14px}
  img{width:100%;height:auto;border-radius:6px;border:1px solid #333;background:#000;display:block}
  h2{margin:0 0 10px 0;font-size:17px}
  .kv{display:flex;justify-content:space-between;padding:6px 0;border-bottom:1px solid #262b35;font-size:14px}
  .kv span:last-child{font-family:ui-monospace,monospace;color:#8ee0a1}
  .btns{display:flex;flex-direction:column;gap:10px;margin-top:14px}
  button{padding:11px 14px;border:none;border-radius:8px;font-size:15px;font-weight:600;cursor:pointer}
  .btn-snap{background:#2d7ff9;color:#fff}
  .btn-snap:hover{background:#1b6be2}
  .btn-auto{background:#2c3340;color:#eef1f5;border:1px solid #404959}
  .btn-auto.on{background:#1f8b4c;border-color:#2ab061}
  .dpad{display:grid;grid-template-columns:repeat(3,1fr);gap:6px;margin-top:8px}
  .dpad button{padding:9px 6px;font-size:13px;background:#262c37;color:#eef1f5;border:1px solid #3a4252}
  .dpad button:hover{background:#323a48}
  .dpad button.center{background:#3a2f24;border-color:#6d553b;color:#ffd479}
  .row{display:flex;gap:8px;align-items:center;font-size:13px;color:#bcc4d0}
  input[type=number]{width:74px;padding:6px;border-radius:6px;border:1px solid #404959;background:#111317;color:#fff}
  #msg{margin-top:10px;font-size:13px;color:#ffd479;min-height:18px;word-break:break-all}
</style>
</head>
<body>
<div class="wrap">
  <div class="card">
    <h2>📷 K1 实时画面（Space 拍照 · 方向键 ↑↓←→ 控头 · R 回正）</h2>
    <img id="stream" src="/stream.mjpg" alt="K1 Camera Stream">
  </div>
  <div class="card">
    <h2>🤖 机器人实时状态与采图</h2>
    <div class="kv"><span>话题</span><span id="topic">-</span></div>
    <div class="kv"><span>原图分辨率</span><span id="res">-</span></div>
    <div class="kv"><span>相机帧率</span><span id="fps">0.0 Hz</span></div>
    <div class="kv"><span>里程计 (x, y)</span><span id="odom">-</span></div>
    <div class="kv"><span>航向 / 俯仰 / 横滚</span><span id="rpy">-</span></div>
    <div class="kv"><span>头部实测 (yaw, pitch)</span><span id="head">-</span></div>
    <div class="kv"><span>头部目标 (yaw, pitch)</span><span id="headTarget">-</span></div>
    <div class="kv"><span>检测框叠层</span><span id="detInfo">-</span></div>
    <div class="kv"><span>已保存张数</span><span id="saved">0</span></div>
    <div class="kv"><span>输出目录</span><span id="out" style="font-size:12px">-</span></div>
    <div class="btns">
      <button class="btn-snap" onclick="snap()">📸 拍一张（无框原图 · Space）</button>
      <div class="row">
        <button id="detBtn" class="btn-auto" style="flex:1" onclick="toggleDet()">🔲 叠检测框 (B)</button>
      </div>
      <div class="row">
        <button id="autoBtn" class="btn-auto" style="flex:1" onclick="toggleAuto()">▶ 开启连拍</button>
        <label>间隔(s)<input id="interval" type="number" step="0.2" min="0.2" value="1.2"></label>
      </div>
      <div style="border-top:1px solid #262b35;padding-top:10px;margin-top:4px">
        <div class="row" style="justify-content:space-between">
          <span style="font-weight:600">🧭 头部云台（键盘 ↑↓←→）</span>
          <label>步长(rad)<input id="headStep" type="number" step="0.02" min="0.02" max="0.30" value="0.08" style="width:66px"></label>
        </div>
        <div class="dpad">
          <div></div>
          <button onclick="stepHead(0, -1)">↑ 抬头</button>
          <div></div>
          <button onclick="stepHead(1, 0)">← 左转</button>
          <button class="center" onclick="setHead(0, 0)">回正 (R)</button>
          <button onclick="stepHead(-1, 0)">→ 右转</button>
          <div></div>
          <button onclick="stepHead(0, 1)">↓ 低头</button>
          <div></div>
        </div>
      </div>
    </div>
    <div id="msg">就绪</div>
  </div>
</div>
<script>
let autoOn = false;
let detOn = true;
let lastHeadMs = 0;
async function refresh() {
  try {
    const r = await fetch('/status.json');
    const d = await r.json();
    document.getElementById('topic').textContent = d.topic;
    document.getElementById('res').textContent = d.width + 'x' + d.height;
    document.getElementById('fps').textContent = d.fps.toFixed(1) + ' Hz';
    document.getElementById('odom').textContent = d.odom ? `(${d.odom[0].toFixed(2)}, ${d.odom[1].toFixed(2)}) m` : 'N/A';
    document.getElementById('rpy').textContent = d.imu_deg ? `${d.imu_deg[2].toFixed(1)}° / ${d.imu_deg[1].toFixed(1)}° / ${d.imu_deg[0].toFixed(1)}°` : 'N/A';
    document.getElementById('head').textContent = d.head_rad ? `(${d.head_rad[0].toFixed(2)}, ${d.head_rad[1].toFixed(2)})` : 'N/A';
    document.getElementById('headTarget').textContent = d.head_target ? `(${d.head_target[0].toFixed(2)}, ${d.head_target[1].toFixed(2)})` : 'N/A';
    document.getElementById('detInfo').textContent = d.det_active ? `${d.det_source} (${d.det_count} 框)` : '未收到检测流';
    document.getElementById('saved').textContent = d.saved;
    document.getElementById('out').textContent = d.out_dir;
    autoOn = d.auto_enabled;
    const btn = document.getElementById('autoBtn');
    btn.textContent = autoOn ? '⏸ 暂停连拍' : '▶ 开启连拍';
    btn.classList.toggle('on', autoOn);
    detOn = d.show_det;
    const dbtn = document.getElementById('detBtn');
    dbtn.textContent = detOn ? '🔲 检测框: 开 (B)' : '⬜ 检测框: 关 (B)';
    dbtn.classList.toggle('on', detOn);
  } catch (e) {}
}
async function snap() {
  const r = await fetch('/api/snap', {method: 'POST'});
  const d = await r.json();
  document.getElementById('msg').textContent = d.ok ? ('已保存: ' + d.file) : ('失败: ' + d.error);
  refresh();
}
async function toggleAuto() {
  const iv = document.getElementById('interval').value || '1.2';
  const next = autoOn ? 0 : 1;
  const r = await fetch(`/api/auto?enable=${next}&interval=${encodeURIComponent(iv)}`, {method: 'POST'});
  const d = await r.json();
  document.getElementById('msg').textContent = d.auto_enabled ? `连拍已开启 (${d.interval}s)` : '连拍已暂停';
  refresh();
}
async function toggleDet() {
  const next = detOn ? 0 : 1;
  const r = await fetch(`/api/det?enable=${next}`, {method: 'POST'});
  const d = await r.json();
  document.getElementById('msg').textContent = d.show_det ? '预览检测框已开启' : '预览检测框已隐藏';
  refresh();
}
async function stepHead(yawSign, pitchSign) {
  const step = parseFloat(document.getElementById('headStep').value || '0.08') || 0.08;
  const dyaw = (yawSign * step).toFixed(4);
  const dpitch = (pitchSign * step).toFixed(4);
  const r = await fetch(`/api/head?dyaw=${dyaw}&dpitch=${dpitch}`, {method: 'POST'});
  const d = await r.json();
  document.getElementById('msg').textContent = d.ok
    ? `头部目标: yaw=${d.target_yaw.toFixed(2)}, pitch=${d.target_pitch.toFixed(2)}`
    : ('转头失败: ' + d.error);
  refresh();
}
async function setHead(yaw, pitch) {
  const r = await fetch(`/api/head?yaw=${yaw}&pitch=${pitch}`, {method: 'POST'});
  const d = await r.json();
  document.getElementById('msg').textContent = d.ok
    ? `头部回正: yaw=${d.target_yaw.toFixed(2)}, pitch=${d.target_pitch.toFixed(2)}`
    : ('回正失败: ' + d.error);
  refresh();
}
window.addEventListener('keydown', (e) => {
  if (document.activeElement && document.activeElement.tagName === 'INPUT') return;
  if (e.code === 'Space') {
    e.preventDefault();
    snap();
    return;
  }
  const now = performance.now();
  if (e.code === 'ArrowUp' || e.code === 'ArrowDown' || e.code === 'ArrowLeft' || e.code === 'ArrowRight') {
    e.preventDefault();
    if (now - lastHeadMs < 120) return;
    lastHeadMs = now;
    if (e.code === 'ArrowUp') stepHead(0, -1);
    else if (e.code === 'ArrowDown') stepHead(0, 1);
    else if (e.code === 'ArrowLeft') stepHead(1, 0);
    else if (e.code === 'ArrowRight') stepHead(-1, 0);
  } else if (e.code === 'KeyR' || e.key === '0') {
    e.preventDefault();
    setHead(0, 0);
  } else if (e.code === 'KeyB') {
    e.preventDefault();
    toggleDet();
  }
});
setInterval(refresh, 500);
refresh();
</script>
</body>
</html>
"""


class K1CamMonitorNode(Node):
    def __init__(self, args: argparse.Namespace) -> None:
        super().__init__("k1_cam_live_capture")
        self.args = args
        self.batch_dir = Path(args.out).expanduser() / args.tag
        self.img_dir = self.batch_dir / "images"
        self.img_dir.mkdir(parents=True, exist_ok=True)
        self.meta_path = self.batch_dir / "meta.jsonl"

        self.lock = threading.Lock()
        self.frame_cond = threading.Condition(self.lock)
        self.latest_bgr: Optional[np.ndarray] = None
        self.latest_preview_jpg: Optional[bytes] = None
        self.latest_full_jpg: Optional[bytes] = None
        self.frame_seq = 0
        self.width = 0
        self.height = 0
        self.fps = 0.0
        self._fps_times: list[float] = []

        self.saved = self._count_existing_frames()
        self.last_saved_name = ""
        self.auto_enabled = args.auto
        self.auto_interval = args.interval
        self.last_auto_ts = 0.0

        self.odom: Optional[list[float]] = None
        self.imu_deg: Optional[list[float]] = None
        self.head_rad: Optional[list[float]] = None
        self.head_target: Optional[list[float]] = None

        self.show_det = not args.no_det
        self.latest_dets: list[Dict[str, Any]] = []
        self.latest_det_ts = 0.0
        self.det_source = ""

        self._sdk_lock = threading.Lock()
        self._loco_client: Any = None
        self._sdk_init_err: Optional[str] = None

        if args.qos == "sensor_data":
            cam_qos = qos_profile_sensor_data
        else:
            cam_qos = QoSProfile(
                depth=5,
                reliability=ReliabilityPolicy.RELIABLE,
                durability=DurabilityPolicy.VOLATILE,
            )

        if args.compressed:
            self.create_subscription(CompressedImage, args.topic, self._on_compressed, cam_qos)
        else:
            self.create_subscription(Image, args.topic, self._on_raw, cam_qos)

        tel_qos = QoSProfile(
            depth=10,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
        )
        self.create_subscription(JointState, "/joint_states", self._on_joints, tel_qos)
        if HAS_BOOSTER_MSG and not args.no_telemetry:
            self.create_subscription(Odometer, "/odometer_state", self._on_odom, tel_qos)
            self.create_subscription(LowState, "/low_state", self._on_low_state, tel_qos)
        if HAS_SOCCER_DET and not args.no_det:
            self.create_subscription(SoccerDetections, args.soccer_det_topic, self._on_soccer_det, tel_qos)
        if HAS_GENERAL_DET and not args.no_det:
            self.create_subscription(GeneralDetections, args.general_det_topic, self._on_general_det, tel_qos)

        self.get_logger().info(
            f"Subscribed {args.topic} (compressed={args.compressed}, qos={args.qos}) -> {self.img_dir}"
        )

    def _count_existing_frames(self) -> int:
        existing = list(self.img_dir.glob("frame_*.*"))
        return len(existing)

    def _on_joints(self, msg: JointState) -> None:
        yaw = pitch = None
        for name, pos in zip(msg.name, msg.position):
            low = name.lower()
            if "head" in low and "yaw" in low:
                yaw = float(pos)
            elif "head" in low and "pitch" in low:
                pitch = float(pos)
        if yaw is None and len(msg.position) >= 2 and not msg.name:
            yaw, pitch = float(msg.position[0]), float(msg.position[1])
        if yaw is not None or pitch is not None:
            with self.lock:
                self.head_rad = [yaw or 0.0, pitch or 0.0]
                if self.head_target is None:
                    self.head_target = [
                        max(HEAD_YAW_MIN, min(HEAD_YAW_MAX, self.head_rad[0])),
                        max(HEAD_PITCH_MIN, min(HEAD_PITCH_MAX, self.head_rad[1])),
                    ]

    def _on_odom(self, msg: Any) -> None:
        with self.lock:
            self.odom = [float(msg.x), float(msg.y), math.degrees(float(msg.theta))]

    def _on_low_state(self, msg: Any) -> None:
        rpy = msg.imu_state.rpy
        with self.lock:
            self.imu_deg = [math.degrees(float(rpy[0])), math.degrees(float(rpy[1])), math.degrees(float(rpy[2]))]

    def _on_soccer_det(self, msg: Any) -> None:
        dets = []
        for obj in msg.detected_objects:
            pos = [float(v) for v in obj.position[:2]] if len(obj.position) >= 2 else None
            dets.append({
                "label": str(obj.label),
                "conf": float(obj.confidence),
                "xmin": int(obj.xmin),
                "ymin": int(obj.ymin),
                "xmax": int(obj.xmax),
                "ymax": int(obj.ymax),
                "pos": pos,
            })
        with self.lock:
            self.latest_dets = dets
            self.latest_det_ts = time.monotonic()
            self.det_source = "soccer"

    def _on_general_det(self, msg: Any) -> None:
        now = time.monotonic()
        dets = []
        for obj in msg.objects:
            pos = [float(v) for v in obj.position[:2]] if len(obj.position) >= 2 else None
            dets.append({
                "label": str(obj.tag),
                "conf": float(obj.conf),
                "xmin": int(obj.xmin),
                "ymin": int(obj.ymin),
                "xmax": int(obj.xmax),
                "ymax": int(obj.ymax),
                "pos": pos,
            })
        with self.lock:
            # Prefer soccer detections when active within the last 0.8s
            if self.det_source == "soccer" and (now - self.latest_det_ts) < 0.8:
                return
            self.latest_dets = dets
            self.latest_det_ts = now
            self.det_source = "yolo11"

    def _on_raw(self, msg: Image) -> None:
        try:
            bgr = imgmsg_to_bgr(msg)
        except Exception as exc:
            self.get_logger().error(f"Decode image error: {exc}")
            return
        self._handle_bgr(bgr)

    def _on_compressed(self, msg: CompressedImage) -> None:
        arr = np.frombuffer(msg.data, dtype=np.uint8)
        bgr = cv2.imdecode(arr, cv2.IMREAD_COLOR)
        if bgr is not None:
            self._handle_bgr(bgr)

    def _handle_bgr(self, bgr: np.ndarray) -> None:
        h, w = bgr.shape[:2]
        now = time.monotonic()
        with self.lock:
            dets_to_draw = (
                list(self.latest_dets)
                if (self.show_det and self.latest_dets and (now - self.latest_det_ts) < 0.8)
                else []
            )
        prev_src = draw_detections_on_bgr(bgr, dets_to_draw) if dets_to_draw else bgr
        if self.args.preview_width > 0 and w > self.args.preview_width:
            ph = max(1, int(round(h * self.args.preview_width / float(w))))
            prev = cv2.resize(prev_src, (self.args.preview_width, ph), interpolation=cv2.INTER_AREA)
        else:
            prev = prev_src
        ok, enc = cv2.imencode(".jpg", prev, [int(cv2.IMWRITE_JPEG_QUALITY), self.args.preview_quality])
        preview_bytes = enc.tobytes() if ok else None

        should_auto = False
        with self.lock:
            self.latest_bgr = bgr
            self.latest_preview_jpg = preview_bytes
            self.latest_full_jpg = None
            self.width = w
            self.height = h
            self.frame_seq += 1
            self._fps_times.append(now)
            cutoff = now - 2.0
            while self._fps_times and self._fps_times[0] < cutoff:
                self._fps_times.pop(0)
            if len(self._fps_times) >= 2:
                span = self._fps_times[-1] - self._fps_times[0]
                self.fps = (len(self._fps_times) - 1) / max(span, 1e-3)
            if self.auto_enabled and (now - self.last_auto_ts >= self.auto_interval):
                self.last_auto_ts = now
                should_auto = True
            self.frame_cond.notify_all()

        if should_auto:
            self.save_snapshot(reason="auto")

    def get_status(self) -> Dict[str, Any]:
        now = time.monotonic()
        with self.lock:
            det_active = (now - self.latest_det_ts) < 0.8 and bool(self.det_source)
            return {
                "topic": self.args.topic,
                "width": self.width,
                "height": self.height,
                "fps": round(self.fps, 2),
                "saved": self.saved,
                "last_saved": self.last_saved_name,
                "auto_enabled": self.auto_enabled,
                "interval": self.auto_interval,
                "out_dir": str(self.img_dir),
                "odom": self.odom,
                "imu_deg": self.imu_deg,
                "head_rad": self.head_rad,
                "head_target": self.head_target,
                "show_det": self.show_det,
                "det_active": det_active,
                "det_source": self.det_source if det_active else "",
                "det_count": len(self.latest_dets) if det_active else 0,
            }

    def set_det(self, enabled: bool) -> Dict[str, Any]:
        with self.lock:
            self.show_det = enabled
            return {"show_det": self.show_det}

    def _ensure_head_worker(self) -> Any:
        if self.args.no_head_ctrl:
            raise RuntimeError("Head control disabled (--no-head-ctrl)")
        if not HAS_BOOSTER_SDK:
            raise RuntimeError("booster_robotics_sdk_python not installed")
        if self._loco_client is not None and self._loco_client.poll() is None:
            return self._loco_client

        worker_code = (
            "import json, sys, booster_robotics_sdk_python as sdk\n"
            "sdk.ChannelFactory.Instance().Init(0, '')\n"
            "c = sdk.B1LocoClient()\n"
            "c.Init()\n"
            "ok = c.WaitForService(4000, True)\n"
            "print(json.dumps({'ready': ok}), flush=True)\n"
            "if not ok: sys.exit(1)\n"
            "for line in sys.stdin:\n"
            "    line = line.strip()\n"
            "    if not line: continue\n"
            "    try:\n"
            "        p, y = map(float, line.split())\n"
            "        c.RotateHead(p, y)\n"
            "        print(json.dumps({'ok': True}), flush=True)\n"
            "    except Exception as e:\n"
            "        print(json.dumps({'ok': False, 'error': str(e)}), flush=True)\n"
        )
        env = os.environ.copy()
        udp_xml = "/opt/booster/BoosterRos2/fastdds_profile_udp_only.xml"
        if os.path.exists(udp_xml):
            env["FASTRTPS_DEFAULT_PROFILES_FILE"] = udp_xml
        proc = subprocess.Popen(
            [sys.executable, "-u", "-c", worker_code],
            stdin=subprocess.PIPE,
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            text=True,
            env=env,
            bufsize=1,
        )
        deadline = time.monotonic() + 5.0
        ready_ok = False
        last_line = ""
        while time.monotonic() < deadline and proc.stdout is not None:
            line = proc.stdout.readline()
            if not line:
                if proc.poll() is not None:
                    break
                continue
            last_line = line.strip()
            if last_line.startswith("{"):
                try:
                    info = json.loads(last_line)
                    ready_ok = bool(info.get("ready"))
                    break
                except Exception:
                    pass
        if not ready_ok:
            proc.kill()
            raise RuntimeError(f"Head SDK worker init failed: {last_line or 'timeout'}")
        self._loco_client = proc
        return proc

    def close_head_worker(self) -> None:
        with self._sdk_lock:
            if self._loco_client is not None and self._loco_client.poll() is None:
                self._loco_client.terminate()
                try:
                    self._loco_client.wait(timeout=1.5)
                except Exception:
                    self._loco_client.kill()
            self._loco_client = None

    def control_head(
        self,
        yaw: Optional[float] = None,
        pitch: Optional[float] = None,
        dyaw: float = 0.0,
        dpitch: float = 0.0,
    ) -> Dict[str, Any]:
        with self.lock:
            base = self.head_target or self.head_rad or [0.0, 0.0]
            ty = base[0] + dyaw if yaw is None else yaw
            tp = base[1] + dpitch if pitch is None else pitch
            ty = max(HEAD_YAW_MIN, min(HEAD_YAW_MAX, float(ty)))
            tp = max(HEAD_PITCH_MIN, min(HEAD_PITCH_MAX, float(tp)))

        with self._sdk_lock:
            try:
                proc = self._ensure_head_worker()
                assert proc.stdin is not None and proc.stdout is not None
                proc.stdin.write(f"{tp:.4f} {ty:.4f}\n")
                proc.stdin.flush()
                while True:
                    line = proc.stdout.readline()
                    if not line:
                        raise RuntimeError("Head SDK worker exited unexpectedly")
                    s = line.strip()
                    if s.startswith("{"):
                        resp = json.loads(s)
                        break
                if not resp.get("ok"):
                    raise RuntimeError(resp.get("error", "RotateHead failed"))
                with self.lock:
                    self.head_target = [ty, tp]
                return {"ok": True, "target_yaw": ty, "target_pitch": tp}
            except Exception as exc:
                if self._loco_client is not None and self._loco_client.poll() is not None:
                    self._loco_client = None
                msg = str(exc)
                if "400" in msg:
                    msg = "机器人当前未在 Prepare/Walk 模式（如处于 Damping 阻尼态），请先按 LT+Start 站立后再控头"
                return {"ok": False, "error": msg, "target_yaw": ty, "target_pitch": tp}

    def get_full_jpeg(self) -> Optional[bytes]:
        with self.lock:
            if self.latest_full_jpg is not None:
                return self.latest_full_jpg
            if self.latest_bgr is None:
                return None
            bgr = self.latest_bgr.copy()
        ok, enc = cv2.imencode(".jpg", bgr, [int(cv2.IMWRITE_JPEG_QUALITY), 95])
        if not ok:
            return None
        data = enc.tobytes()
        with self.lock:
            self.latest_full_jpg = data
        return data

    def set_auto(self, enabled: bool, interval: Optional[float] = None) -> Dict[str, Any]:
        with self.lock:
            self.auto_enabled = enabled
            if interval is not None and interval >= 0.2:
                self.auto_interval = interval
            if enabled:
                self.last_auto_ts = 0.0
            return {"auto_enabled": self.auto_enabled, "interval": self.auto_interval}

    def save_snapshot(self, reason: str = "manual") -> Dict[str, Any]:
        now = time.monotonic()
        with self.lock:
            if self.latest_bgr is None:
                return {"ok": False, "error": "尚未收到图像帧"}
            bgr = self.latest_bgr.copy()
            idx = self.saved
            self.saved += 1
            dets = (
                list(self.latest_dets)
                if (self.latest_dets and (now - self.latest_det_ts) < 0.8)
                else []
            )
            meta = {
                "idx": idx,
                "t_us": time.time_ns() // 1000,
                "reason": reason,
                "width": int(bgr.shape[1]),
                "height": int(bgr.shape[0]),
                "odom": self.odom,
                "imu_deg": self.imu_deg,
                "head_rad": self.head_rad,
                "detections": dets,
            }

        ext = "png" if self.args.png else "jpg"
        fname = f"frame_{idx:06d}.{ext}"
        fpath = self.img_dir / fname
        if self.args.png:
            cv2.imwrite(str(fpath), bgr, [int(cv2.IMWRITE_PNG_COMPRESSION), 1])
        else:
            cv2.imwrite(str(fpath), bgr, [int(cv2.IMWRITE_JPEG_QUALITY), 95])
        meta["file"] = fname
        with open(self.meta_path, "a", encoding="utf-8") as mf:
            mf.write(json.dumps(meta, ensure_ascii=False) + "\n")

        with self.lock:
            self.last_saved_name = fname
        print(f"[{reason}] saved #{idx:04d} ({bgr.shape[1]}x{bgr.shape[0]}) -> {fpath}", flush=True)
        return {"ok": True, "file": fname, "saved": idx + 1}


def make_handler(node: K1CamMonitorNode):
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, format: str, *args: Any) -> None:
            return

        def _send_json(self, obj: Dict[str, Any], code: int = 200) -> None:
            raw = json.dumps(obj, ensure_ascii=False).encode("utf-8")
            self.send_response(code)
            self.send_header("Content-Type", "application/json; charset=utf-8")
            self.send_header("Content-Length", str(len(raw)))
            self.end_headers()
            self.wfile.write(raw)

        def do_GET(self) -> None:
            parsed = urlparse(self.path)
            if parsed.path in ("/", "/index.html"):
                raw = INDEX_HTML.encode("utf-8")
                self.send_response(200)
                self.send_header("Content-Type", "text/html; charset=utf-8")
                self.send_header("Content-Length", str(len(raw)))
                self.end_headers()
                self.wfile.write(raw)
                return
            if parsed.path == "/status.json":
                self._send_json(node.get_status())
                return
            if parsed.path == "/snap.jpg":
                data = node.get_full_jpeg()
                if data is None:
                    self.send_error(503, "No frame yet")
                    return
                self.send_response(200)
                self.send_header("Content-Type", "image/jpeg")
                self.send_header("Content-Length", str(len(data)))
                self.end_headers()
                self.wfile.write(data)
                return
            if parsed.path == "/stream.mjpg":
                self.send_response(200)
                self.send_header("Age", "0")
                self.send_header("Cache-Control", "no-cache, private")
                self.send_header("Pragma", "no-cache")
                self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
                self.end_headers()
                last_seq = -1
                try:
                    while True:
                        with node.frame_cond:
                            node.frame_cond.wait_for(lambda: node.frame_seq != last_seq, timeout=1.0)
                            if node.frame_seq == last_seq or node.latest_preview_jpg is None:
                                continue
                            last_seq = node.frame_seq
                            jpg = node.latest_preview_jpg
                        self.wfile.write(
                            b"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: "
                            + str(len(jpg)).encode("ascii")
                            + b"\r\n\r\n"
                            + jpg
                            + b"\r\n"
                        )
                        self.wfile.flush()
                except (BrokenPipeError, ConnectionResetError):
                    return
            self.send_error(404)

        def do_POST(self) -> None:
            parsed = urlparse(self.path)
            if parsed.path == "/api/snap":
                self._send_json(node.save_snapshot(reason="web"))
                return
            if parsed.path == "/api/auto":
                qs = parse_qs(parsed.query)
                en = qs.get("enable", ["0"])[0] in ("1", "true", "True")
                iv = qs.get("interval", [None])[0]
                res = node.set_auto(en, float(iv) if iv is not None else None)
                self._send_json(res)
                return
            if parsed.path == "/api/det":
                qs = parse_qs(parsed.query)
                en = qs.get("enable", ["1"])[0] in ("1", "true", "True")
                self._send_json(node.set_det(en))
                return
            if parsed.path == "/api/head":
                qs = parse_qs(parsed.query)
                yaw = float(qs["yaw"][0]) if "yaw" in qs else None
                pitch = float(qs["pitch"][0]) if "pitch" in qs else None
                dyaw = float(qs["dyaw"][0]) if "dyaw" in qs else 0.0
                dpitch = float(qs["dpitch"][0]) if "dpitch" in qs else 0.0
                res = node.control_head(yaw=yaw, pitch=pitch, dyaw=dyaw, dpitch=dpitch)
                self._send_json(res)
                return
            self.send_error(404)

    return Handler


def key_loop(node: K1CamMonitorNode, stop_evt: threading.Event) -> None:
    if not sys.stdin.isatty():
        return
    fd = sys.stdin.fileno()
    old = termios.tcgetattr(fd)
    print("\n键盘操作：[Enter/空格] 拍 1 张 | [a] 开关连拍 | [q] 退出\n", flush=True)
    try:
        tty.setcbreak(fd)
        while not stop_evt.is_set():
            ch = sys.stdin.read(1)
            if ch in (" ", "\n", "\r"):
                node.save_snapshot(reason="key")
            elif ch in ("a", "A"):
                st = node.set_auto(not node.auto_enabled)
                print(f"\n[auto] enabled={st['auto_enabled']} interval={st['interval']}s", flush=True)
            elif ch in ("q", "Q"):
                stop_evt.set()
                break
    finally:
        termios.tcsetattr(fd, termios.TCSADRAIN, old)


def main() -> int:
    ap = argparse.ArgumentParser(description="K1 live camera monitor & photo capture server")
    ap.add_argument("--topic", default="/boostercamera/head/rgb", help="ROS2 camera topic")
    ap.add_argument("--compressed", action="store_true", help="Subscribe to sensor_msgs/CompressedImage")
    ap.add_argument("--qos", choices=("reliable", "sensor_data"), default="reliable")
    ap.add_argument("--out", default="~/k1_capture", help="Root output directory on K1")
    ap.add_argument("--tag", default=datetime.now().strftime("%Y%m%d_k1_batch1"), help="Batch name")
    ap.add_argument("--png", action="store_true", help="Save lossless PNG instead of quality-95 JPG")
    ap.add_argument("--auto", action="store_true", help="Start auto interval capture immediately")
    ap.add_argument("--interval", type=float, default=1.2, help="Auto capture interval [s]")
    ap.add_argument("--host", default="0.0.0.0", help="HTTP bind address")
    ap.add_argument("--port", type=int, default=8790, help="HTTP port")
    ap.add_argument("--preview-width", type=int, default=640, help="MJPEG preview width (0=full)")
    ap.add_argument("--preview-quality", type=int, default=75, help="MJPEG preview JPEG quality")
    ap.add_argument("--no-telemetry", action="store_true", help="Disable /odometer_state & /low_state")
    ap.add_argument("--no-head-ctrl", action="store_true", help="Disable B1LocoClient head control")
    ap.add_argument("--soccer-det-topic", default="/booster_soccer/detection", help="Soccer Detections topic")
    ap.add_argument("--general-det-topic", default="/yolo_detection_server/detection_results", help="General DetectionMsgs topic")
    ap.add_argument("--no-det", action="store_true", help="Disable detection box overlay")
    args = ap.parse_args()

    rclpy.init()
    node = K1CamMonitorNode(args)
    stop_evt = threading.Event()

    def _on_sig(signum: int, frame: Any) -> None:
        stop_evt.set()

    signal.signal(signal.SIGINT, _on_sig)
    signal.signal(signal.SIGTERM, _on_sig)

    httpd = ThreadingHTTPServer((args.host, args.port), make_handler(node))
    http_thread = threading.Thread(target=httpd.serve_forever, daemon=True)
    http_thread.start()
    print(f"HTTP live monitor running at http://{args.host}:{args.port} (saving to {node.img_dir})", flush=True)

    key_thread = threading.Thread(target=key_loop, args=(node, stop_evt), daemon=True)
    key_thread.start()

    try:
        while rclpy.ok() and not stop_evt.is_set():
            rclpy.spin_once(node, timeout_sec=0.05)
    finally:
        stop_evt.set()
        node.close_head_worker()
        httpd.shutdown()
        httpd.server_close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
