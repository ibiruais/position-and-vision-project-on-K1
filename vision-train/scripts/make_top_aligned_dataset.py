#!/usr/bin/env python3
"""将 1280x720 YOLO 数据集转换为与固件 PreProcess 一致的 640x640 贴顶黑边数据集（方案 A）。

严格复刻 sim/Firmware-Salvador/vision/booster_vision/ort/impl.cpp 的 PreProcess：
  1. 1280x720 -> 2x2 移位平均 (p1>>2)+(p2>>2)+(p3>>2)+(p4>>2) -> 640x360
  2. 贴在 640x640 画布顶部 (y=0..360)，下方 280 行 (y=360..640) 补纯黑 0
  3. 输出无损 PNG，避免二次 JPEG 压缩破坏纯黑区与移位平均像素值
  4. 归一化标注坐标映射：cx'=cx, w'=w, cy'=cy*(360/640)=cy*0.5625, h'=h*0.5625

用法:
  python3 scripts/make_top_aligned_dataset.py --src data/sim_720p_v2 --out data/sim_720p_v2_top_val --val-only
  python3 scripts/make_top_aligned_dataset.py --src data/sim_720p_v3 --out data/sim_720p_v3_top
"""
import argparse
from pathlib import Path

import numpy as np
from PIL import Image

CLASSES = [
    'Ball', 'Goalpost', 'Person', 'L_cross', 'T_cross',
    'X_cross', 'Penalty_point', 'Opponent', 'BR_marker',
]
SRC_W, SRC_H = 1280, 720
DST_W, DST_H = 640, 640
CONTENT_H = SRC_H // 2  # 360
SCALE_Y = CONTENT_H / float(DST_H)  # 0.5625


def resolve_label(img_path: Path) -> Path:
    parts = list(img_path.parts)
    if 'images' not in parts:
        raise ValueError(f'image path missing images/: {img_path}')
    idx = len(parts) - 1 - parts[::-1].index('images')
    parts[idx] = 'labels'
    return Path(*parts).with_suffix('.txt')


def top_align_image(src_img: Image.Image) -> Image.Image:
    rgb = np.asarray(src_img.convert('RGB'), dtype=np.uint8)
    h, w = rgb.shape[:2]
    if (w, h) != (SRC_W, SRC_H):
        raise ValueError(f'expected {SRC_W}x{SRC_H}, got {w}x{h}')
    blk = (
        (rgb[0::2, 0::2] >> 2)
        + (rgb[0::2, 1::2] >> 2)
        + (rgb[1::2, 0::2] >> 2)
        + (rgb[1::2, 1::2] >> 2)
    ).astype(np.uint8)
    canvas = np.zeros((DST_H, DST_W, 3), dtype=np.uint8)
    canvas[:CONTENT_H, :DST_W, :] = blk
    return Image.fromarray(canvas, mode='RGB')


def convert_split(list_file: Path, split: str, out_root: Path) -> list[str]:
    img_dir = out_root / 'images' / split
    lbl_dir = out_root / 'labels' / split
    img_dir.mkdir(parents=True, exist_ok=True)
    lbl_dir.mkdir(parents=True, exist_ok=True)

    paths = [Path(ln.strip()) for ln in list_file.read_text().splitlines() if ln.strip()]
    out_paths: list[str] = []
    for i, src_path in enumerate(paths):
        batch = src_path.parent.parent.name
        stem = f'{batch}__{src_path.stem}'
        out_img = img_dir / f'{stem}.png'
        out_lbl = lbl_dir / f'{stem}.txt'

        with Image.open(src_path) as im:
            top_align_image(im).save(out_img, format='PNG', compress_level=1)

        src_lbl = resolve_label(src_path)
        lines: list[str] = []
        if src_lbl.is_file():
            for ln in src_lbl.read_text().splitlines():
                parts = ln.strip().split()
                if len(parts) != 5:
                    continue
                cid = int(parts[0])
                cx, cy, bw, bh = (float(v) for v in parts[1:])
                cy_new = min(1.0, max(0.0, cy * SCALE_Y))
                bh_new = min(1.0, max(0.0, bh * SCALE_Y))
                if bw <= 0.0 or bh_new <= 0.0:
                    continue
                lines.append(f'{cid} {cx:.6f} {cy_new:.6f} {bw:.6f} {bh_new:.6f}')
        out_lbl.write_text('\n'.join(lines) + ('\n' if lines else ''))
        out_paths.append(str(out_img.resolve()))
        if (i + 1) % 200 == 0 or i + 1 == len(paths):
            print(f'[{split}] {i + 1}/{len(paths)}', flush=True)
    return out_paths


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument('--src', type=Path, required=True, help='source dataset dir with train.txt/val.txt')
    ap.add_argument('--out', type=Path, required=True, help='output top-aligned dataset dir')
    ap.add_argument('--val-only', action='store_true', help='only convert val.txt')
    args = ap.parse_args()

    src = args.src.resolve()
    out = args.out.resolve()
    out.mkdir(parents=True, exist_ok=True)

    val_paths = convert_split(src / 'val.txt', 'val', out)
    (out / 'val.txt').write_text('\n'.join(val_paths) + '\n')

    if args.val_only:
        train_txt = out / 'val.txt'
    else:
        train_paths = convert_split(src / 'train.txt', 'train', out)
        (out / 'train.txt').write_text('\n'.join(train_paths) + '\n')
        train_txt = out / 'train.txt'

    yaml_lines = [
        f'path: {out}',
        f'train: {train_txt}',
        f'val: {out / "val.txt"}',
        'nc: 9',
        'names:',
    ] + [f'  {i}: {n}' for i, n in enumerate(CLASSES)]
    (out / 'data.yaml').write_text('\n'.join(yaml_lines) + '\n')
    print(f'done -> {out}')


if __name__ == '__main__':
    main()
