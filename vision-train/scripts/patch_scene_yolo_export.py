#!/usr/bin/env python3
"""在 .bscene（zip）内的 extensions.json 里打开 detection_extension 的 YOLO 导出。

用法:
  patch_scene_yolo_export.py <scene.bscene> [--dir /root/workspace/yolo_dataset] [--disable]

改动只涉及 extensions.json 中 detection_extension 的三个参数，其余条目原样保留。
改之前把原文件备份到 --backup-dir（默认同目录下的 ../../vision-train/work/backup）。
"""
import argparse
import json
import shutil
import sys
import zipfile
from pathlib import Path


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("scene", type=Path)
    ap.add_argument("--dir", default="/root/workspace/yolo_dataset")
    ap.add_argument("--skip-interval", default="6")
    ap.add_argument("--disable", action="store_true")
    ap.add_argument("--backup-dir", type=Path,
                    default=Path("/home/ibiruai/HYWK-K1-冠军代码/vision-train/work/backup"))
    args = ap.parse_args()

    scene = args.scene.resolve()
    if not scene.is_file():
        print(f"scene not found: {scene}", file=sys.stderr)
        return 1

    with zipfile.ZipFile(scene) as zf:
        names = zf.namelist()
        meta = json.loads(zf.read("extensions.json"))

    changed = False
    for item in meta:
        if item.get("point") == "extension_process" and item.get("name") == "detection_extension":
            params = item.setdefault("params", {})
            params["yolo_export_enabled"] = "false" if args.disable else "true"
            params["yolo_export_dir"] = args.dir
            params["yolo_export_skip_interval"] = str(args.skip_interval)
            changed = True
            print("detection_extension params ->",
                  json.dumps({k: params[k] for k in
                              ("yolo_export_enabled", "yolo_export_dir", "yolo_export_skip_interval")}))
    if not changed:
        print("detection_extension not found", file=sys.stderr)
        return 2

    args.backup_dir.mkdir(parents=True, exist_ok=True)
    backup = args.backup_dir / (scene.name + ".orig")
    if not backup.exists():
        shutil.copy2(scene, backup)
        print(f"backup: {backup}")
    else:
        print(f"backup already exists: {backup}")

    tmp = scene.with_suffix(scene.suffix + ".tmp")
    with zipfile.ZipFile(scene) as src, zipfile.ZipFile(tmp, "w", zipfile.ZIP_DEFLATED) as dst:
        for info in src.infolist():
            data = src.read(info.filename)
            if info.filename == "extensions.json":
                data = json.dumps(meta, ensure_ascii=False, indent=2).encode("utf-8")
            dst.writestr(info, data)
    tmp.replace(scene)
    print(f"patched: {scene} ({scene.stat().st_size} bytes)")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
