#!/usr/bin/env python3
"""Booster Studio 仿真数据导出器（v3：支持 --neg-only 纯负样本、去重间隔与尺寸校验）。

从 ROS2 侧配对取图与几何真值：
  /rgbd_camera/rgb/image_compressed   CompressedImage  1280x720 JPEG
  /soccer/sim/vision/detections       Detection2DArray 6 类几何真值

用法（容器内）:
  python3 sim_yolo_exporter.py --out /root/workspace/yolo_dataset --max 800 --min-gap 0.7 --ready-file /root/workspace/capture_ready --tag my_batch
  python3 sim_yolo_exporter.py --out /root/workspace/yolo_dataset --max 400 --negatives 400 --neg-only --neg-gap 0.7 --ready-file /root/workspace/capture_ready --tag my_neg
"""
import argparse
import json
import struct
import threading
from datetime import datetime
from pathlib import Path

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage
from vision_msgs.msg import Detection2DArray

CLASSES = ['Ball', 'Goalpost', 'Person', 'L_cross', 'T_cross',
           'X_cross', 'Penalty_point', 'Opponent', 'BR_marker']
CLASS_MAP = {name: i for i, name in enumerate(CLASSES)}


def jpeg_size(data: bytes):
    """从 JPEG 的 SOF 段读宽高，避免依赖 cv2/PIL。"""
    i = 2
    n = len(data)
    while i + 9 < n:
        if data[i] != 0xFF:
            i += 1
            continue
        marker = data[i + 1]
        if marker in (0xC0, 0xC1, 0xC2, 0xC3, 0xC5, 0xC6, 0xC7,
                      0xC9, 0xCA, 0xCB, 0xCD, 0xCE, 0xCF):
            h, w = struct.unpack('>HH', data[i + 5:i + 9])
            return w, h
        if marker in (0xD8, 0xD9) or 0xD0 <= marker <= 0xD7:
            i += 2
            continue
        seglen = struct.unpack('>H', data[i + 2:i + 4])[0]
        i += 2 + seglen
    return None


class Exporter(Node):
    def __init__(self, out_dir: Path, max_frames: int, min_gap: float, stamp_tol: float,
                 negatives: int = 0, neg_gap: float = 0.3, ready_file: str = '',
                 neg_only: bool = False, expect_w: int = 0, expect_h: int = 0):
        super().__init__('sim_yolo_exporter')
        self.out_dir = out_dir
        self.images = out_dir / 'images'
        self.labels = out_dir / 'labels'
        self.images.mkdir(parents=True, exist_ok=True)
        self.labels.mkdir(parents=True, exist_ok=True)
        self.max_frames = max_frames
        self.min_gap = min_gap
        self.stamp_tol = stamp_tol
        self.count = 0
        self.negatives = negatives
        self.neg_gap = neg_gap
        self.ready_file = ready_file
        self.neg_only = neg_only
        self.expect_w = expect_w
        self.expect_h = expect_h
        self.neg_saved = 0
        self.last_neg = 0.0
        self.skipped_no_det = 0
        self.skipped_bad_size = 0
        self.logged_size = False
        self.lock = threading.Lock()
        self.latest = None          # (stamp_sec, detections list)
        self.last_saved = 0.0
        self.done = threading.Event()
        self.counts = {name: 0 for name in CLASSES}

        self.create_subscription(CompressedImage, '/rgbd_camera/rgb/image_compressed',
                                 self.on_image, qos_profile_sensor_data)
        self.create_subscription(Detection2DArray, '/soccer/sim/vision/detections',
                                 self.on_detections, qos_profile_sensor_data)
        (self.labels / 'classes.txt').write_text('\n'.join(CLASSES))
        import yaml
        cfg = {'path': str(out_dir), 'train': 'images', 'val': 'images',
               'nc': 9, 'names': {i: n for i, n in enumerate(CLASSES)}}
        (out_dir / 'data.yaml').write_text(yaml.safe_dump(cfg, sort_keys=False))
        print(f'exporter ready, out={out_dir}, max={max_frames}, neg_only={neg_only}', flush=True)

    def on_detections(self, msg: Detection2DArray):
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        dets = []
        for d in msg.detections:
            if not d.results:
                continue
            hyp = d.results[0].hypothesis
            name = hyp.class_id
            if name not in CLASS_MAP:
                continue
            dets.append({
                'name': name,
                'score': float(hyp.score),
                'cx': float(d.bbox.center.position.x),
                'cy': float(d.bbox.center.position.y),
                'w': float(d.bbox.size_x),
                'h': float(d.bbox.size_y),
            })
        with self.lock:
            self.latest = (stamp, dets)

    def on_image(self, msg: CompressedImage):
        if self.done.is_set() or self.count >= self.max_frames:
            return
        if self.ready_file:
            try:
                if Path(self.ready_file).read_text().strip() != '1':
                    return
            except OSError:
                return
        size = jpeg_size(bytes(msg.data))
        if size is None:
            w, h = 320, 240
        else:
            w, h = size
        if not self.logged_size:
            self.logged_size = True
            print(f'first image size={w}x{h}', flush=True)
        if self.expect_w > 0 and self.expect_h > 0 and (w, h) != (self.expect_w, self.expect_h):
            self.skipped_bad_size += 1
            return

        now = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        with self.lock:
            latest = self.latest
        if latest is None or abs(latest[0] - now) > self.stamp_tol:
            self.skipped_no_det += 1
            return
        dets = latest[1]
        if not dets:
            self.save_negative(msg, now)
            return
        if self.neg_only:
            self.skipped_no_det += 1
            return
        if now - self.last_saved < self.min_gap:
            return

        name = f'frame_{self.count:06d}'
        (self.images / f'{name}.jpg').write_bytes(bytes(msg.data))
        lines = []
        for d in dets:
            bw = min(1.0, max(0.0, d['w'] / w))
            bh = min(1.0, max(0.0, d['h'] / h))
            cx = min(1.0, max(0.0, d['cx'] / w))
            cy = min(1.0, max(0.0, d['cy'] / h))
            if bw < 0.003 or bh < 0.003:
                continue
            lines.append(f"{CLASS_MAP[d['name']]} {cx:.6f} {cy:.6f} {bw:.6f} {bh:.6f}")
            self.counts[d['name']] += 1
        if not lines:
            (self.images / f'{name}.jpg').unlink(missing_ok=True)
            self.skipped_no_det += 1
            return
        (self.labels / f'{name}.txt').write_text('\n'.join(lines))
        self.count += 1
        self.last_saved = now
        if self.count % 10 == 0:
            print(f"saved={self.count} last_det={len(lines)} skipped={self.skipped_no_det}", flush=True)
        if self.count >= self.max_frames:
            self.finish()

    def save_negative(self, msg, now: float):
        if self.neg_saved >= self.negatives:
            self.skipped_no_det += 1
            return
        if now - self.last_neg < self.neg_gap:
            return
        name = f'frame_{self.count:06d}'
        (self.images / f'{name}.jpg').write_bytes(bytes(msg.data))
        (self.labels / f'{name}.txt').write_text('')
        self.neg_saved += 1
        self.count += 1
        self.last_neg = now
        if self.count % 10 == 0:
            print(f"saved={self.count} negatives={self.neg_saved} skipped={self.skipped_no_det}", flush=True)
        if self.count >= self.max_frames:
            self.finish()

    def finish(self):
        if self.done.is_set():
            return
        self.done.set()
        summary = {
            'frames': self.count,
            'negatives': self.neg_saved,
            'skipped': self.skipped_no_det,
            'skipped_bad_size': self.skipped_bad_size,
            'class_counts': self.counts,
            'finished_at': datetime.now().isoformat(timespec='seconds'),
        }
        (self.out_dir / 'summary.json').write_text(json.dumps(summary, indent=2, ensure_ascii=False))
        print('DONE ' + json.dumps(summary, ensure_ascii=False), flush=True)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--out', default='/root/workspace/yolo_dataset')
    ap.add_argument('--max', type=int, default=200)
    ap.add_argument('--min-gap', type=float, default=0.0,
                    help='两张保存图之间至少间隔的 sim 秒数，0 表示不限')
    ap.add_argument('--stamp-tol', type=float, default=0.25)
    ap.add_argument('--negatives', type=int, default=0,
                    help='最多保存多少张无检测框的负样本')
    ap.add_argument('--neg-gap', type=float, default=0.3)
    ap.add_argument('--neg-only', action='store_true',
                    help='只保存无检测框的负样本，忽略有框帧')
    ap.add_argument('--ready-file', default='')
    ap.add_argument('--expect-width', type=int, default=0)
    ap.add_argument('--expect-height', type=int, default=0)
    ap.add_argument('--tag', default=None)
    args = ap.parse_args()

    root = Path(args.out) / (args.tag or datetime.now().strftime('%Y%m%d_%H%M%S'))
    rclpy.init()
    node = Exporter(root, args.max, args.min_gap, args.stamp_tol,
                    args.negatives, args.neg_gap, args.ready_file,
                    args.neg_only, args.expect_width, args.expect_height)
    try:
        while rclpy.ok() and not node.done.is_set():
            rclpy.spin_once(node, timeout_sec=0.2)
    except KeyboardInterrupt:
        pass
    finally:
        node.finish()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
