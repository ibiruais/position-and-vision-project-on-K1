#!/usr/bin/env python3
"""实时叠加：订阅仿真相机，用 ONNX 检框并画到图像上。

运行在 67qsi-k1 容器内（需要 ROS2 和 /root/workspace/pylibs 里的 onnxruntime）。

支持两种预处理与后处理模式：
  top_aligned  与固件 YoloV8DetectorORT 一致：2x2 移位平均贴顶 640x360 + 下方补 0，
               球与非球分开 NMS(0.25, 0.4)（方案 A 默认）
  letterbox    居中灰边 (114) letterbox（兼容旧 s1_720v2）

绿色框 = 仿真几何真值（/soccer/sim/vision/detections，按时间戳对齐校验）
彩色框 = 我们的 ONNX 模型
"""
import argparse
import json
import threading
import time
from collections import Counter
from pathlib import Path

import cv2
import numpy as np
import onnxruntime as ort
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage
from vision_msgs.msg import Detection2DArray

DEFAULT_MODEL = '/root/workspace/s1_720v3_best.onnx'
OUT_JPG = Path('/root/workspace/live.jpg')
OUT_JSON = Path('/root/workspace/live.json')
CLASSES = ['Ball', 'Goalpost', 'Person', 'L_cross', 'T_cross',
           'X_cross', 'Penalty_point', 'Opponent', 'BR_marker']
COLORS = [(255, 60, 60), (255, 210, 0), (80, 140, 255), (0, 255, 255),
          (255, 0, 255), (255, 140, 0), (255, 255, 255), (80, 255, 80),
          (255, 120, 200)]
IMGSZ = 640


def preprocess_letterbox(img):
    h, w = img.shape[:2]
    scale = min(IMGSZ / w, IMGSZ / h)
    nw, nh = int(round(w * scale)), int(round(h * scale))
    resized = cv2.resize(img, (nw, nh), interpolation=cv2.INTER_LINEAR)
    canvas = np.full((IMGSZ, IMGSZ, 3), 114, np.uint8)
    pad_x, pad_y = (IMGSZ - nw) // 2, (IMGSZ - nh) // 2
    canvas[pad_y:pad_y + nh, pad_x:pad_x + nw] = resized
    rgb = cv2.cvtColor(canvas, cv2.COLOR_BGR2RGB).astype(np.float32) / 255.0
    return rgb.transpose(2, 0, 1)[None], scale, pad_x, pad_y


def preprocess_top_aligned(img):
    """复刻 ort/impl.cpp 的 2x2 移位平均 + 贴顶 + 下方补零 + RGB。"""
    h, w = img.shape[:2]
    if w != 1280 or h > 800:
        return preprocess_letterbox(img)
    uh = h // 2 * 2
    src = img[:uh, :1280]
    blk = (
        (src[0::2, 0::2] >> 2)
        + (src[0::2, 1::2] >> 2)
        + (src[1::2, 0::2] >> 2)
        + (src[1::2, 1::2] >> 2)
    ).astype(np.uint8)
    canvas = np.zeros((IMGSZ, IMGSZ, 3), np.uint8)
    canvas[:uh // 2, :640] = blk
    rgb = cv2.cvtColor(canvas, cv2.COLOR_BGR2RGB).astype(np.float32) / 255.0
    return rgb.transpose(2, 0, 1)[None], 0.5, 0, 0


def postprocess_firmware(out, w, h, scale, px, py, conf_th=0.20, nms_conf=0.25, nms_iou=0.40):
    rows = np.asarray(out, np.float32)[0].T
    ball_boxes, ball_scores = [], []
    other_boxes, other_scores, other_ids = [], [], []
    for r in rows:
        x, y, bw, bh = float(r[0]), float(r[1]), float(r[2]), float(r[3])
        x1 = int((x - 0.5 * bw - px) / scale)
        y1 = int((y - 0.5 * bh - py) / scale)
        rw = int(bw / scale)
        rh = int(bh / scale)
        if x1 < 0 or x1 > w - 1 or y1 < 0 or y1 > h - 1:
            continue
        x2 = min(w - 1, x1 + rw)
        y2 = min(h - 1, y1 + rh)
        rw, rh = x2 - x1, y2 - y1
        if rw < 3 or rh < 3:
            continue
        ball_sc = float(r[4])
        if ball_sc > conf_th:
            ball_boxes.append([x1, y1, rw, rh])
            ball_scores.append(ball_sc)
        non_ball = r[5:]
        cid = int(np.argmax(non_ball)) + 1
        sc = float(non_ball[cid - 1])
        if sc > conf_th:
            other_boxes.append([x1, y1, rw, rh])
            other_scores.append(sc)
            other_ids.append(cid)

    model = []
    if other_boxes:
        keep = cv2.dnn.NMSBoxes(other_boxes, other_scores, nms_conf, nms_iou)
        if keep is not None:
            for k in np.array(keep).reshape(-1):
                i = int(k)
                model.append((other_ids[i], other_scores[i], other_boxes[i]))
    if ball_boxes:
        keep = cv2.dnn.NMSBoxes(ball_boxes, ball_scores, nms_conf, nms_iou)
        if keep is not None:
            for k in np.array(keep).reshape(-1):
                i = int(k)
                model.append((0, ball_scores[i], ball_boxes[i]))
    return model


class Overlay(Node):
    def __init__(self, model_path: str, mode: str, stamp_tol: float):
        super().__init__('live_overlay')
        self.mode = mode
        self.stamp_tol = stamp_tol
        self.sess = ort.InferenceSession(model_path, providers=['CPUExecutionProvider'])
        self.input_name = self.sess.get_inputs()[0].name
        self.latest_gt = (0.0, [])
        self.lock = threading.Lock()
        self.frames = 0
        self.last_t = time.time()
        self.fps = 0.0

        self.create_subscription(CompressedImage, '/rgbd_camera/rgb/image_compressed',
                                 self.on_image, qos_profile_sensor_data)
        self.pub = self.create_publisher(CompressedImage, '/vision/annotated/compressed',
                                         qos_profile_sensor_data)
        self.create_subscription(Detection2DArray, '/soccer/sim/vision/detections',
                                 self.on_gt, qos_profile_sensor_data)
        print(f'live overlay ready model={model_path} mode={mode}', flush=True)

    def on_gt(self, msg):
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        dets = []
        for d in msg.detections:
            if not d.results:
                continue
            name = d.results[0].hypothesis.class_id
            if name not in CLASSES:
                continue
            cx, cy = d.bbox.center.position.x, d.bbox.center.position.y
            bw, bh = d.bbox.size_x, d.bbox.size_y
            dets.append((name, cx, cy, bw, bh))
        with self.lock:
            self.latest_gt = (stamp, dets)

    def on_image(self, msg):
        img = cv2.imdecode(np.frombuffer(bytes(msg.data), np.uint8), cv2.IMREAD_COLOR)
        if img is None:
            return
        h, w = img.shape[:2]
        if self.mode == 'top_aligned':
            tensor, scale, px, py = preprocess_top_aligned(img)
        else:
            tensor, scale, px, py = preprocess_letterbox(img)
        out = self.sess.run(None, {self.input_name: tensor})[0]
        model = postprocess_firmware(out, w, h, scale, px, py)

        counts = Counter(CLASSES[c] for c, _, _ in model)
        vis = img.copy()
        img_stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        with self.lock:
            gt_stamp, gt = self.latest_gt
        gt_synced = abs(img_stamp - gt_stamp) <= self.stamp_tol
        if gt_synced:
            for name, cx, cy, bw, bh in gt:
                x1, y1 = int(cx - bw / 2), int(cy - bh / 2)
                cv2.rectangle(vis, (x1, y1), (x1 + int(bw), y1 + int(bh)), (0, 255, 0), 2)
        for c, sc, (x, y, bw, bh) in model:
            col = COLORS[c]
            cv2.rectangle(vis, (x, y), (x + bw, y + bh), col, 3)
            txt = f'{CLASSES[c]} {sc:.2f}'
            cv2.putText(vis, txt, (x + 2, max(18, y - 6)),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 0), 4, cv2.LINE_AA)
            cv2.putText(vis, txt, (x + 2, max(18, y - 6)),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.7, col, 2, cv2.LINE_AA)

        self.frames += 1
        now = time.time()
        if now - self.last_t >= 1.0:
            self.fps = self.frames / (now - self.last_t)
            self.frames = 0
            self.last_t = now
        gt_tag = 'green=GT' if gt_synced else 'GT=async'
        cv2.putText(vis, f'FPS {self.fps:.1f}  {self.mode}  {gt_tag}', (10, 28),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.8, (255, 255, 255), 2, cv2.LINE_AA)
        ok, jpg = cv2.imencode('.jpg', vis, [cv2.IMWRITE_JPEG_QUALITY, 88])
        if ok:
            tmp = OUT_JPG.with_suffix('.tmp')
            tmp.write_bytes(jpg.tobytes())
            tmp.replace(OUT_JPG)
            OUT_JSON.write_text(json.dumps({
                'fps': round(self.fps, 1),
                'mode': self.mode,
                'gt_synced': gt_synced,
                'counts': dict(counts),
                'gt': len(gt) if gt_synced else -1,
            }))
            out_msg = CompressedImage()
            out_msg.header = msg.header
            out_msg.format = 'jpeg'
            out_msg.data = jpg.tobytes()
            self.pub.publish(out_msg)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--model', default=DEFAULT_MODEL)
    ap.add_argument('--mode', choices=('top_aligned', 'letterbox'), default='top_aligned')
    ap.add_argument('--stamp-tol', type=float, default=0.25)
    args = ap.parse_args()
    rclpy.init()
    node = Overlay(args.model, args.mode, args.stamp_tol)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
