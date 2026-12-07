#!/usr/bin/env python3
"""把仿真验证集转成固件几何：640 宽、2 倍放大、取顶部 400 行、下方补黑。

对应固件 1280x800 -> 640x400 贴顶的行为。320x240 的仿真图先按 2 倍放大到
640x480，再取顶部 400 行，剩余 240 行补 0。归一化坐标只改 y 和 h：
  x' = x, w' = w, y' = y * 480/640 = y * 0.75, h' = h * 0.75

用法:
  make_padded_val.py --src data/sim_v1/val.txt --out data/sim_v1_padded
"""
import argparse
from pathlib import Path

from PIL import Image

W, H = 640, 640
CONTENT_H = 400
SCALE = 2  # 320x240 -> 640x480


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--src', type=Path, required=True, help='val.txt')
    ap.add_argument('--out', type=Path, required=True)
    ap.add_argument('--tag', default='padded')
    args = ap.parse_args()

    img_dir = args.out / 'images'
    lbl_dir = args.out / 'labels'
    img_dir.mkdir(parents=True, exist_ok=True)
    lbl_dir.mkdir(parents=True, exist_ok=True)

    paths = [ln.strip() for ln in args.src.read_text().splitlines() if ln.strip()]
    for i, p in enumerate(paths):
        img = Image.open(p).convert('RGB')
        up = img.resize((img.width * SCALE, img.height * SCALE), Image.BILINEAR)
        canvas = Image.new('RGB', (W, H), (0, 0, 0))
        canvas.paste(up.crop((0, 0, W, CONTENT_H)), (0, 0))
        name = f'{args.tag}_{i:06d}'
        canvas.save(img_dir / f'{name}.jpg', quality=95)

        parts = list(Path(p).parts)
        idx = len(parts) - 1 - parts[::-1].index('images')
        parts[idx] = 'labels'
        lp = Path(*parts).with_suffix('.txt')
        lines = []
        if lp.is_file():
            for line in lp.read_text().splitlines():
                if not line.strip():
                    continue
                c, x, y, w, h = line.split()
                lines.append(f'{c} {x} {float(y) * 0.75:.6f} {w} {float(h) * 0.75:.6f}')
        (lbl_dir / f'{name}.txt').write_text('\n'.join(lines))

    with (args.out / 'val.txt').open('w') as f:
        for i in range(len(paths)):
            f.write(str((img_dir / f'{args.tag}_{i:06d}.jpg').resolve()) + '\n')
    (args.out / 'data.yaml').write_text(
        f'path: {args.out.resolve()}\n'
        f'train: {args.out.resolve() / "val.txt"}\n'
        f'val: {args.out.resolve() / "val.txt"}\n'
        'nc: 9\nnames:\n' + ''.join(
            f'  {i}: {n}\n' for i, n in enumerate(
                ['Ball', 'Goalpost', 'Person', 'L_cross', 'T_cross', 'X_cross',
                 'Penalty_point', 'Opponent', 'BR_marker'])))
    print(f'wrote {len(paths)} padded images to {args.out}')


if __name__ == '__main__':
    main()
