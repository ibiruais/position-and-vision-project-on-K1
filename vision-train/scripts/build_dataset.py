#!/usr/bin/env python3
"""把多个仿真批次和 TORSO-21 拼成一份 YOLO 数据集清单。

不做文件复制：train.txt / val.txt 里是图片的绝对路径，Ultralytics 会把
路径里的 /images/ 换成 /labels/ 找标签。

仿真按批次内时间顺序切：前 (1-val-frac) 训练、后 val-frac 验证，避免相邻
帧同时落进两边。TORSO 用官方 train/test 划分（test 做真实验证集）。

用法:
  build_dataset.py --name sim_v1 \
    --sim data/sim/20261111_ball6000a --sim data/sim/20261111_ball6000b \
    --torso-train-list work/torso/train.txt --torso-val-list work/torso/test.txt
"""
import argparse
from collections import Counter
from pathlib import Path

CLASSES = ['Ball', 'Goalpost', 'Person', 'L_cross', 'T_cross',
           'X_cross', 'Penalty_point', 'Opponent', 'BR_marker']


def label_path(image: Path) -> Path:
    parts = list(image.parts)
    if 'images' not in parts:
        raise ValueError(f'image path has no images/ component: {image}')
    idx = len(parts) - 1 - parts[::-1].index('images')
    parts[idx] = 'labels'
    return Path(*parts).with_suffix('.txt')


def count_labels(paths, counts):
    for p in paths:
        lp = label_path(Path(p))
        if not lp.is_file():
            continue
        for line in lp.read_text().splitlines():
            if line.strip():
                counts[CLASSES[int(line.split()[0])]] += 1


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--name', required=True)
    ap.add_argument('--sim', action='append', default=[])
    ap.add_argument('--sim-train', action='append', default=[],
                    help='整批加入训练集，不切验证')
    ap.add_argument('--sim-val', action='append', default=[],
                    help='整批加入验证集，不进训练')
    ap.add_argument('--torso-train-list', type=Path, default=None)
    ap.add_argument('--torso-val-list', type=Path, default=None)
    ap.add_argument('--torso-list', type=Path, default=None,
                    help='一张清单，按 --torso-val-frac 随机切')
    ap.add_argument('--torso-val-frac', type=float, default=0.1)
    ap.add_argument('--seed', type=int, default=0)
    ap.add_argument('--val-frac', type=float, default=0.2)
    ap.add_argument('--out-root', type=Path, default=Path('data'))
    args = ap.parse_args()

    out = (args.out_root / args.name).resolve()
    out.mkdir(parents=True, exist_ok=True)
    train, val = [], []

    for sim in args.sim:
        d = Path(sim).resolve()
        imgs = sorted(list((d / 'images').glob('*.jpg')) + list((d / 'images').glob('*.png')))
        if not imgs:
            raise SystemExit(f'no images in {d}')
        n_val = max(1, int(len(imgs) * args.val_frac))
        split = len(imgs) - n_val
        train += [str(p) for p in imgs[:split]]
        val += [str(p) for p in imgs[split:]]
        print(f'{d.name}: {len(imgs)} images -> train {split}, val {n_val}')

    for sim in args.sim_train:
        d = Path(sim).resolve()
        imgs = sorted(list((d / 'images').glob('*.jpg')) + list((d / 'images').glob('*.png')))
        if not imgs:
            raise SystemExit(f'no images in {d}')
        train += [str(p) for p in imgs]
        print(f'{d.name}: {len(imgs)} images -> train all')

    for sim in args.sim_val:
        d = Path(sim).resolve()
        imgs = sorted(list((d / 'images').glob('*.jpg')) + list((d / 'images').glob('*.png')))
        if not imgs:
            raise SystemExit(f'no images in {d}')
        val += [str(p) for p in imgs]
        print(f'{d.name}: {len(imgs)} images -> val all')

    for lst, target, tag in ((args.torso_train_list, train, 'torso train'),
                             (args.torso_val_list, val, 'torso val')):
        if lst is None:
            continue
        paths = [ln.strip() for ln in lst.read_text().splitlines() if ln.strip()]
        target += paths
        print(f'{tag}: {len(paths)} images')

    if args.torso_list is not None:
        import random
        paths = [ln.strip() for ln in args.torso_list.read_text().splitlines() if ln.strip()]
        random.Random(args.seed).shuffle(paths)
        n_val = max(1, int(len(paths) * args.torso_val_frac))
        val += paths[:n_val]
        train += paths[n_val:]
        print(f'torso (random split): {len(paths)} images -> train {len(paths) - n_val}, val {n_val}')

    if not train or not val:
        raise SystemExit('both train and val must be non-empty')

    (out / 'train.txt').write_text('\n'.join(train) + '\n')
    (out / 'val.txt').write_text('\n'.join(val) + '\n')
    yaml = [
        f'path: {out}',
        f'train: {out / "train.txt"}',
        f'val: {out / "val.txt"}',
        'nc: 9',
        'names:',
    ] + [f'  {i}: {n}' for i, n in enumerate(CLASSES)]
    (out / 'data.yaml').write_text('\n'.join(yaml) + '\n')

    ct, cv = Counter(), Counter()
    count_labels(train, ct)
    count_labels(val, cv)
    print(f'\n{out}')
    print(f'{"class":16s}{"train":>9s}{"val":>9s}')
    for name in CLASSES:
        print(f'{name:16s}{ct.get(name, 0):9d}{cv.get(name, 0):9d}')
    print(f'{"total boxes":16s}{sum(ct.values()):9d}{sum(cv.values()):9d}')
    print(f'{"images":16s}{len(train):9d}{len(val):9d}')


if __name__ == '__main__':
    main()
