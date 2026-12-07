#!/usr/bin/env python3
"""统计 YOLO 检测数据集：类别直方图、图像数、标签合法性。

用法:
  dataset_stats.py /path/to/dataset [--json out.json]
"""
import argparse
import json
from collections import Counter
from pathlib import Path

CLASSES = ['Ball', 'Goalpost', 'Person', 'L_cross', 'T_cross',
           'X_cross', 'Penalty_point', 'Opponent', 'BR_marker']


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('dataset', type=Path)
    ap.add_argument('--json', type=Path, default=None)
    args = ap.parse_args()
    root = args.dataset.resolve()
    images = root / 'images'
    labels = root / 'labels'
    if not images.is_dir() or not labels.is_dir():
        raise SystemExit(f'need images/ and labels/ under {root}')

    img_files = {p.stem for p in images.glob('*.jpg')} | {p.stem for p in images.glob('*.png')}
    lbl_files = {p.stem for p in labels.glob('*.txt') if p.name != 'classes.txt'}
    box_counts = Counter()
    img_counts = Counter()
    bad = []
    empty = 0
    tiny = 0
    for stem in sorted(lbl_files):
        lp = labels / f'{stem}.txt'
        lines = [ln.split() for ln in lp.read_text().splitlines() if ln.strip()]
        if not lines:
            empty += 1
            continue
        seen = set()
        for parts in lines:
            if len(parts) != 5:
                bad.append((stem, 'fields', ' '.join(parts)))
                continue
            try:
                cid = int(parts[0])
                cx, cy, w, h = (float(v) for v in parts[1:])
            except ValueError:
                bad.append((stem, 'parse', ' '.join(parts)))
                continue
            if not (0 <= cid < 9):
                bad.append((stem, 'class', ' '.join(parts)))
                continue
            if not (0.0 <= cx <= 1 and 0.0 <= cy <= 1 and 0.0 < w <= 1 and 0.0 < h <= 1):
                bad.append((stem, 'range', ' '.join(parts)))
                continue
            if w * 320 < 3 or h * 240 < 3:
                tiny += 1
            box_counts[CLASSES[cid]] += 1
            seen.add(CLASSES[cid])
        for name in seen:
            img_counts[name] += 1

    img_only = img_files - lbl_files
    lbl_only = lbl_files - img_files
    stats = {
        'dataset': str(root),
        'images': len(img_files),
        'label_files': len(lbl_files),
        'empty_labels': empty,
        'missing_labels': len(img_only),
        'missing_images': len(lbl_only),
        'boxes': sum(box_counts.values()),
        'per_class_boxes': dict(box_counts),
        'per_class_images': dict(img_counts),
        'tiny_boxes': tiny,
        'bad_lines': bad[:20],
        'bad_line_count': len(bad),
    }
    print(f"images={stats['images']} labels={stats['label_files']} boxes={stats['boxes']} "
          f"empty={empty} missing_labels={len(img_only)} missing_images={len(lbl_only)} "
          f"tiny={tiny} bad={len(bad)}")
    print(f"{'class':16s}{'boxes':>8s}{'images':>8s}")
    for i, name in enumerate(CLASSES):
        print(f'{name:16s}{box_counts.get(name, 0):8d}{img_counts.get(name, 0):8d}')
    if args.json:
        args.json.write_text(json.dumps(stats, indent=2, ensure_ascii=False))
        print(f'wrote {args.json}')


if __name__ == '__main__':
    main()
