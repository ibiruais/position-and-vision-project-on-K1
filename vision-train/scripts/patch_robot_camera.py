#!/usr/bin/env python3
"""把 K1 机器人资产的相机分辨率改成真机 ZED2 的 1280x720。

改两层：
  1. assets/robot_k1.basset 里的 K1.xml <camera resolution="...">
  2. scenes/football_pitch_K1.bscene manifest 里依赖资产的 sha256

Studio 启动时可能还原内置资产；原文件备份在 vision-train/work/backup/。

用法:
  python3 scripts/patch_robot_camera.py --width 1280 --height 720
"""
import argparse
import hashlib
import io
import json
import re
import shutil
import zipfile
import os
from pathlib import Path

from make_custom_720_scene import find_simulator_library

DEFAULT_LIB = find_simulator_library()
ASSET = DEFAULT_LIB / 'assets/robot_k1.basset'
SCENE = DEFAULT_LIB / 'scenes/football_pitch_K1.bscene'
BACKUP = Path(__file__).resolve().parents[1] / 'work/backup'


def sha256_bytes(data: bytes) -> str:
    return hashlib.sha256(data).hexdigest()


def modify_nested_model(model_zip: bytes, width: int, height: int) -> bytes:
    src = zipfile.ZipFile(io.BytesIO(model_zip))
    out = io.BytesIO()
    with zipfile.ZipFile(out, 'w', zipfile.ZIP_DEFLATED) as dst:
        for info in src.infolist():
            data = src.read(info.filename)
            if info.filename == 'K1.xml':
                text = data.decode('utf-8')
                new, n = re.subn(r'resolution="\d+ \d+"',
                                 f'resolution="{width} {height}"', text)
                if n != 1:
                    raise SystemExit(f'expected 1 camera resolution, got {n}')
                print(f'  K1.xml camera -> {width}x{height}')
                data = new.encode('utf-8')
            dst.writestr(info, data)
    return out.getvalue()


def rewrite_zip(path: Path, replacements: dict[str, bytes]):
    tmp = path.with_suffix(path.suffix + '.tmp')
    with zipfile.ZipFile(path) as src, zipfile.ZipFile(tmp, 'w', zipfile.ZIP_DEFLATED) as dst:
        for info in src.infolist():
            data = replacements.get(info.filename, src.read(info.filename))
            dst.writestr(info, data)
    tmp.replace(path)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--width', type=int, default=1280)
    ap.add_argument('--height', type=int, default=720)
    args = ap.parse_args()

    BACKUP.mkdir(parents=True, exist_ok=True)
    for p in (ASSET, SCENE):
        b = BACKUP / (p.name + '.orig')
        if not b.exists():
            shutil.copy2(p, b)
            print(f'backup: {b}')
        else:
            print(f'backup exists: {b}')

    with zipfile.ZipFile(ASSET) as z:
        asset_entries = {i.filename: z.read(i.filename) for i in z.infolist()}
    asset_entries['model.mjspec.zip'] = modify_nested_model(
        asset_entries['model.mjspec.zip'], args.width, args.height)
    rewrite_zip(ASSET, asset_entries)
    new_sha = hashlib.sha256(ASSET.read_bytes()).hexdigest()
    print(f'new asset sha256: {new_sha}')

    with zipfile.ZipFile(SCENE) as z:
        scene_entries = {i.filename: z.read(i.filename) for i in z.infolist()}
    manifest = json.loads(scene_entries['manifest.json'])
    for dep in manifest.get('dependencies', []):
        if dep.get('preferred_key') == 'robot_k1':
            dep['sha256'] = new_sha
            print('scene dependency sha updated')
    scene_entries['manifest.json'] = json.dumps(
        manifest, ensure_ascii=False, indent=2).encode('utf-8')
    rewrite_zip(SCENE, scene_entries)
    print('done')


if __name__ == '__main__':
    main()
