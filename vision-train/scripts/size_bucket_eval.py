#!/usr/bin/env python3
"""按目标像素大小分桶，统计检测召回/精度和 L/T 混淆。

用法（容器内）:
  python3 scripts/size_bucket_eval.py --model runs/s1_sim_v1/weights/best.pt \
      --data data/sim_v1/data.yaml --split val
"""
import argparse
from collections import Counter, defaultdict
from pathlib import Path

import numpy as np
import yaml
from ultralytics import YOLO

CLASSES = ['Ball', 'Goalpost', 'Person', 'L_cross', 'T_cross',
           'X_cross', 'Penalty_point', 'Opponent', 'BR_marker']
BINS = [(0, 4), (4, 8), (8, 16), (16, 32), (32, 10 ** 9)]
BIN_NAMES = ['<4px', '4-8px', '8-16px', '16-32px', '>32px']


def bin_of(size):
    for i, (lo, hi) in enumerate(BINS):
        if lo <= size < hi:
            return i
    return len(BINS) - 1


def load_gt(image_path: Path):
    parts = list(image_path.parts)
    idx = len(parts) - 1 - parts[::-1].index('images')
    parts[idx] = 'labels'
    lp = Path(*parts).with_suffix('.txt')
    boxes = []
    if lp.is_file():
        for line in lp.read_text().splitlines():
            p = line.split()
            if len(p) != 5:
                continue
            c = int(p[0])
            cx, cy, w, h = (float(v) for v in p[1:])
            boxes.append([c, cx, cy, w, h])
    return boxes


def to_xyxy(boxes, w, h):
    out = []
    for c, cx, cy, bw, bh in boxes:
        out.append([c, (cx - bw / 2) * w, (cy - bh / 2) * h,
                    (cx + bw / 2) * w, (cy + bh / 2) * h])
    return np.array(out, dtype=np.float32) if out else np.zeros((0, 5), np.float32)


def iou_matrix(a, b):
    if len(a) == 0 or len(b) == 0:
        return np.zeros((len(a), len(b)), np.float32)
    x1 = np.maximum(a[:, None, 0], b[None, :, 0])
    y1 = np.maximum(a[:, None, 1], b[None, :, 1])
    x2 = np.minimum(a[:, None, 2], b[None, :, 2])
    y2 = np.minimum(a[:, None, 3], b[None, :, 3])
    inter = np.clip(x2 - x1, 0, None) * np.clip(y2 - y1, 0, None)
    aa = (a[:, 2] - a[:, 0]) * (a[:, 3] - a[:, 1])
    bb = (b[:, 2] - b[:, 0]) * (b[:, 3] - b[:, 1])
    return inter / np.maximum(aa[:, None] + bb[None, :] - inter, 1e-9)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--model', required=True)
    ap.add_argument('--data', type=Path, required=True)
    ap.add_argument('--split', default='val')
    ap.add_argument('--conf', type=float, default=0.001)
    ap.add_argument('--match-conf', type=float, default=0.25)
    ap.add_argument('--iou', type=float, default=0.5)
    args = ap.parse_args()

    d = yaml.safe_load(args.data.read_text())
    val_list = Path(d[args.split])
    paths = [Path(p) for p in val_list.read_text().splitlines() if p.strip()]
    print(f'images {len(paths)}')

    model = YOLO(args.model)
    gt_counts = Counter()
    gt_bin = Counter()
    matched = Counter()
    pred_bin = Counter()
    pred_matched = Counter()
    confusion = defaultdict(Counter)  # gt class -> pred class for matched
    conf_pairs = []

    chunk_size = 64
    for start in range(0, len(paths), chunk_size):
        chunk = paths[start:start + chunk_size]
        results = model.predict([str(p) for p in chunk], imgsz=640, conf=args.conf,
                                iou=0.7, device=0, batch=8, verbose=False, stream=True)
        for path, res in zip(chunk, results):
            h, w = res.orig_shape[:2]
            gt = to_xyxy(load_gt(path), w, h)
            pb = res.boxes
            pred = np.concatenate([pb.xyxy.cpu().numpy(),
                                   pb.conf.cpu().numpy()[:, None],
                                   pb.cls.cpu().numpy()[:, None]], axis=1) if len(pb) else np.zeros((0, 6), np.float32)
    
            for g in gt:
                size = max(g[3] - g[1], g[4] - g[2])
                gt_counts[int(g[0])] += 1
                gt_bin[(int(g[0]), bin_of(size))] += 1
    
            matched_pred = set()
            for g in gt:
                size = max(g[3] - g[1], g[4] - g[2])
                cand = [i for i in range(len(pred)) if i not in matched_pred
                        and int(pred[i, 5]) == int(g[0]) and pred[i, 4] >= args.match_conf]
                if not cand:
                    continue
                ious = [float(iou_matrix(g[None, 1:], pred[i, None, :4])[0, 0]) for i in cand]
                j = int(np.argmax(ious))
                if ious[j] >= args.iou:
                    matched_pred.add(cand[j])
                    matched[(int(g[0]), bin_of(size))] += 1
                    confusion[int(g[0])][int(pred[cand[j], 5])] += 1
                    conf_pairs.append((int(g[0]), bin_of(size), float(pred[cand[j], 4])))
    
            for i in range(len(pred)):
                if pred[i, 4] < args.match_conf:
                    continue
                size = max(pred[i, 2] - pred[i, 0], pred[i, 3] - pred[i, 1])
                pred_bin[bin_of(size)] += 1
                if i in matched_pred:
                    pred_matched[bin_of(size)] += 1
    

    print('\nGT 数量 / 召回率（conf>=%.2f, IoU>=%.2f）' % (args.match_conf, args.iou))
    header = 'class'.ljust(14) + ''.join(n.rjust(10) for n in BIN_NAMES)
    print(header)
    for c, name in enumerate(CLASSES):
        if gt_counts[c] == 0:
            continue
        row = name.ljust(14)
        for b in range(len(BINS)):
            n = gt_bin[(c, b)]
            m = matched[(c, b)]
            row += (f'{m/n:.3f}' if n else '-').rjust(10)
        print(row + f'   (n={gt_counts[c]})')

    print('\n每类 GT 的尺寸分布（占比）')
    print(header)
    for c, name in enumerate(CLASSES):
        if gt_counts[c] == 0:
            continue
        row = name.ljust(14)
        for b in range(len(BINS)):
            n = gt_bin[(c, b)]
            row += (f'{n/gt_counts[c]:.2f}' if gt_counts[c] else '-').rjust(10)
        print(row + f'   (n={gt_counts[c]})')

    print('\n按预测框大小的精度（conf>=%.2f）' % args.match_conf)
    for b in range(len(BINS)):
        p = pred_bin[b]
        tp = pred_matched[b]
        print(f'{BIN_NAMES[b]:>8}: preds={p:6d}  matched={tp:6d}  precision={tp/p if p else 0:.3f}')

    print('\nL/T 匹配后的预测类别分布')
    for c in (3, 4):
        print(f'{CLASSES[c]}: {dict(confusion[c])}')


if __name__ == '__main__':
    main()
