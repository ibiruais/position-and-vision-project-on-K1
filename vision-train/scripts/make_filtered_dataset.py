#!/usr/bin/env python3
"""按像素大小过滤 YOLO 标签，生成一份可训练的数据集（图片用软链接）。

过滤规则：max(w*320, h*240) < MIN_PX 的框丢掉。
一张图如果所有框都被丢掉，仍保留空 label，作为负样本。

验证集默认仍用原始 data/sim_v1/val.txt（标签不过滤），这样指标和 S1 可比。

用法:
  python3 scripts/make_filtered_dataset.py --src data/sim_v1 --out data/sim_v1_f8 --min-px 8
"""
import argparse
import os
from pathlib import Path

CLASSES = ['Ball', 'Goalpost', 'Person', 'L_cross', 'T_cross',
           'X_cross', 'Penalty_point', 'Opponent', 'BR_marker']
W, H = 320, 240


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--src', type=Path, required=True)
    ap.add_argument('--out', type=Path, required=True)
    ap.add_argument('--min-px', type=float, default=8.0)
    args = ap.parse_args()

    src = args.src.resolve()
    out = args.out.resolve()
    img_dir = out / 'images' / 'train'
    lbl_dir = out / 'labels' / 'train'
    img_dir.mkdir(parents=True, exist_ok=True)
    lbl_dir.mkdir(parents=True, exist_ok=True)

    train = [Path(p) for p in (src / 'train.txt').read_text().splitlines() if p.strip()]
    kept_boxes = dropped_boxes = empty_images = 0
    train_txt = []
    for p in train:
        batch = p.parent.parent.name
        name = f'{batch}__{p.stem}'
        link = img_dir / f'{name}.jpg'
        if not link.exists():
            os.symlink(p, link)
        lp = Path(*[('labels' if part == 'images' else part) for part in p.parts]).with_suffix('.txt')
        lines = []
        if lp.is_file():
            for line in lp.read_text().splitlines():
                parts = line.split()
                if len(parts) != 5:
                    continue
                _, cx, cy, w, h = parts
                if max(float(w) * W, float(h) * H) < args.min_px:
                    dropped_boxes += 1
                    continue
                lines.append(' '.join(parts))
                kept_boxes += 1
        if not lines:
            empty_images += 1
        (lbl_dir / f'{name}.txt').write_text('\n'.join(lines))
        train_txt.append(str(link))

    (out / 'train.txt').write_text('\n'.join(train_txt) + '\n')
    data = [
        f'path: {out}',
        f'train: {out / "train.txt"}',
        f'val: {src / "val.txt"}',
        'nc: 9',
        'names:',
    ] + [f'  {i}: {n}' for i, n in enumerate(CLASSES)]
    (out / 'data.yaml').write_text('\n'.join(data) + '\n')
    print(f'train images {len(train_txt)}  kept {kept_boxes}  dropped {dropped_boxes}  '
          f'empty/negative {empty_images}')


if __name__ == '__main__':
    main()
