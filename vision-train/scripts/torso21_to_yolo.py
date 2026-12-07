#!/usr/bin/env python3
"""把 TORSO-21 的 annotations.yaml 转成 YOLO 检测标签。

只映射有真实框的类别：
  ball     -> 0 Ball
  goalpost -> 1 Goalpost
  robot    -> 7 Opponent

L/T/X 交点在 TORSO 里是单个像素点，没有尺度信息。硬造框会把真实数据的
框大小和仿真里 0.15 m 半径的投影框搅在一起，所以这一版先不转；交点靠
仿真和自采 K1 补。

用法:
  torso21_to_yolo.py --annotations annotations.yaml --images-dir images \
      --labels-dir labels [--list used.txt]
"""
import argparse
from collections import Counter
from pathlib import Path

import yaml

try:
    from yaml import CSafeLoader as Loader
except ImportError:  # pragma: no cover
    from yaml import SafeLoader as Loader

MAP = {'ball': 0, 'goalpost': 1, 'robot': 7}
CLASSES = ['Ball', 'Goalpost', 'Person', 'L_cross', 'T_cross',
           'X_cross', 'Penalty_point', 'Opponent', 'BR_marker']


def bbox_of(ann):
    pts = ann.get('vector') or []
    if ann['type'] == 'goalpost':
        if len(pts) < 3:
            return None
        xs = [p[0] for p in pts]
        ys = [p[1] for p in pts]
    else:
        if len(pts) < 2:
            return None
        xs = [pts[0][0], pts[1][0]]
        ys = [pts[0][1], pts[1][1]]
    return min(xs), min(ys), max(xs), max(ys)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--annotations', type=Path, required=True)
    ap.add_argument('--images-dir', type=Path, required=True)
    ap.add_argument('--labels-dir', type=Path, required=True)
    ap.add_argument('--list', type=Path, default=None)
    ap.add_argument('--min-px', type=float, default=3.0)
    args = ap.parse_args()

    data = yaml.load(args.annotations.read_text(), Loader=Loader)
    images = data['images']
    args.labels_dir.mkdir(parents=True, exist_ok=True)

    counts = Counter()
    used = []
    boxes = 0
    skipped = 0
    missing = 0
    for name, info in images.items():
        w, h = float(info['width']), float(info['height'])
        lines = []
        for ann in info.get('annotations', []):
            if not ann.get('in_image'):
                continue
            cls = MAP.get(ann['type'])
            if cls is None:
                continue
            bb = bbox_of(ann)
            if bb is None:
                continue
            x1, y1, x2, y2 = bb
            x1 = max(0.0, min(x1, w))
            x2 = max(0.0, min(x2, w))
            y1 = max(0.0, min(y1, h))
            y2 = max(0.0, min(y2, h))
            bw, bh = x2 - x1, y2 - y1
            if bw < args.min_px or bh < args.min_px:
                skipped += 1
                continue
            lines.append(f'{cls} {(x1 + x2) / 2 / w:.6f} {(y1 + y2) / 2 / h:.6f} '
                         f'{bw / w:.6f} {bh / h:.6f}')
            counts[CLASSES[cls]] += 1
            boxes += 1
        if not lines:
            continue
        stem = Path(name).stem
        (args.labels_dir / f'{stem}.txt').write_text('\n'.join(lines))
        img = args.images_dir / name
        if img.is_file():
            used.append(str(img.resolve()))
        else:
            missing += 1

    if args.list:
        args.list.write_text('\n'.join(used) + ('\n' if used else ''))
    print(f'images with labels: {len(used)}  boxes: {boxes}  skipped tiny: {skipped}  missing images: {missing}')
    for name in CLASSES:
        if counts.get(name):
            print(f'  {name:14s} {counts[name]}')


if __name__ == '__main__':
    main()
