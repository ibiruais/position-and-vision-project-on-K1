#!/usr/bin/env python3
"""创建 1280x720 的自定义 K1 资产和场景（跨机器通用）。

产物（位于 Booster Studio 的 simulator-library 下）：
  assets/robot_k1_720.basset
  scenes/football_pitch_K1_720.bscene

用法：
  python3 make_custom_720_scene.py
  python3 make_custom_720_scene.py --library "/path/to/simulator-library"
  python3 make_custom_720_scene.py --source-scene default_pitch_K1 --scene-id default_pitch_K1_720 --scene-name "Default 720p"
"""
import argparse
import hashlib
import io
import json
import os
import re
import zipfile
from pathlib import Path

ASSET_ID = "robot_k1_720"
DEFAULT_SOURCE_SCENE = "football_pitch_K1"
DEFAULT_SCENE_ID = "football_pitch_K1_720"
DEFAULT_SCENE_NAME = "Soccer Field 720p"
FALLBACK_BUILTIN_REV = "2026.08.2"


def find_simulator_library(explicit: str | None = None) -> Path:
    """按常见系统路径自动定位 Booster Studio 的 simulator-library 目录。"""
    if explicit:
        return Path(explicit).expanduser()
    env_lib = os.environ.get("BOOSTER_SIM_LIBRARY")
    if env_lib:
        return Path(env_lib).expanduser()

    home = Path.home()
    xdg = os.environ.get("XDG_CONFIG_HOME")
    candidates: list[Path] = []
    if xdg:
        candidates.append(Path(xdg).expanduser() / "Booster Studio/simulator-library")
    candidates.extend([
        home / ".config/Booster Studio/simulator-library",
        home / "Library/Application Support/Booster Studio/simulator-library",
    ])
    candidates.extend(sorted(home.glob(".var/app/*/config/Booster Studio/simulator-library")))
    candidates.extend(sorted(home.glob("snap/booster-studio/*/Booster Studio/simulator-library")))

    for path in candidates:
        if (path / "assets").is_dir() and (path / "scenes").is_dir():
            return path
    return candidates[0]


def _patch_xml_resolution(model_zip: bytes, width: int, height: int) -> bytes:
    inner = zipfile.ZipFile(io.BytesIO(model_zip))
    buf = io.BytesIO()
    patched = False
    with zipfile.ZipFile(buf, "w", zipfile.ZIP_DEFLATED) as out:
        for info in inner.infolist():
            data = inner.read(info.filename)
            if info.filename == "K1.xml" or info.filename.endswith("/K1.xml"):
                text, n = re.subn(
                    r'resolution="\d+ \d+"',
                    f'resolution="{width} {height}"',
                    data.decode("utf-8"),
                )
                if n != 1:
                    raise SystemExit(f"{info.filename} 里期望找到 1 处 camera resolution，实际找到 {n} 处")
                data = text.encode("utf-8")
                patched = True
            out.writestr(info, data)
    if not patched:
        raise SystemExit("model.mjspec.zip 里未找到 K1.xml")
    return buf.getvalue()


def make_asset(src: Path, dst: Path, width: int = 1280, height: int = 720) -> tuple[str, str]:
    with zipfile.ZipFile(src) as z:
        entries = {i.filename: z.read(i.filename) for i in z.infolist()}

    manifest = json.loads(entries["manifest.json"])
    builtin_rev = manifest.get("builtin_revision") or FALLBACK_BUILTIN_REV
    manifest.update({
        "id": ASSET_ID,
        "name": "K1 720p",
        "origin": "user",
        "deletable": True,
        "builtin_id": f"builtin-asset-{ASSET_ID}",
        "builtin_revision": builtin_rev,
    })
    entries["manifest.json"] = json.dumps(manifest, ensure_ascii=False, indent=2).encode("utf-8")
    entries["model.mjspec.zip"] = _patch_xml_resolution(entries["model.mjspec.zip"], width, height)

    tmp = dst.with_suffix(".tmp")
    with zipfile.ZipFile(tmp, "w", zipfile.ZIP_DEFLATED) as out:
        for name, data in entries.items():
            out.writestr(name, data)
    tmp.replace(dst)
    return hashlib.sha256(dst.read_bytes()).hexdigest(), builtin_rev


def make_scene(
    src: Path,
    dst: Path,
    asset_sha: str,
    builtin_rev: str,
    scene_id: str,
    scene_name: str,
) -> str:
    with zipfile.ZipFile(src) as z:
        entries = {i.filename: z.read(i.filename) for i in z.infolist()}

    manifest = json.loads(entries["manifest.json"])
    manifest.update({
        "id": scene_id,
        "name": scene_name,
        "origin": "user",
        "deletable": True,
        "is_default": False,
        "display_order": 100,
    })
    manifest.pop("builtin_id", None)
    manifest.pop("builtin_revision", None)

    for dep in manifest.get("dependencies", []):
        if dep.get("preferred_key") in ("robot_k1", ASSET_ID):
            dep["preferred_key"] = ASSET_ID
            dep["sha256"] = asset_sha
            dep["builtin_id"] = f"builtin-asset-{ASSET_ID}"
            dep["builtin_revision"] = builtin_rev

    for ri in manifest.get("robot_instances", []):
        if ri.get("asset_key") in ("robot_k1", ASSET_ID):
            ri["asset_key"] = ASSET_ID

    # 用户场景不能声称 builtin 身份，但场景里的 robot dependency 仍需要
    # builtin_id/builtin_revision 作为“canonical robot dependency fields”。
    entries["manifest.json"] = json.dumps(manifest, ensure_ascii=False, indent=2).encode("utf-8")

    tmp = dst.with_suffix(".tmp")
    with zipfile.ZipFile(tmp, "w", zipfile.ZIP_DEFLATED) as out:
        for name, data in entries.items():
            out.writestr(name, data)
    tmp.replace(dst)
    return hashlib.sha256(dst.read_bytes()).hexdigest()


def main():
    ap = argparse.ArgumentParser(description="生成 1280x720 自定义 K1 资产与场景")
    ap.add_argument("--library", default=None, help="Booster Studio simulator-library 路径")
    ap.add_argument("--source-scene", default=DEFAULT_SOURCE_SCENE, help="源场景 ID（默认 football_pitch_K1）")
    ap.add_argument("--scene-id", default=DEFAULT_SCENE_ID, help="生成的场景 ID（默认 football_pitch_K1_720）")
    ap.add_argument("--scene-name", default=DEFAULT_SCENE_NAME, help="Studio 中显示的场景名称")
    args = ap.parse_args()

    lib = find_simulator_library(args.library)
    assets, scenes = lib / "assets", lib / "scenes"
    asset_src = assets / "robot_k1.basset"
    scene_src = scenes / f"{args.source_scene}.bscene"
    for p in (asset_src, scene_src):
        if not p.is_file():
            raise SystemExit(
                f"缺少内置文件: {p}\n"
                "请先在本机打开一次 Booster Studio 并进入仿真/创建虚拟机器人以初始化 simulator-library，"
                "或通过 --library 指定目录。"
            )

    asset_dst = assets / f"{ASSET_ID}.basset"
    scene_dst = scenes / f"{args.scene_id}.bscene"
    asset_sha, builtin_rev = make_asset(asset_src, asset_dst)
    scene_sha = make_scene(scene_src, scene_dst, asset_sha, builtin_rev, args.scene_id, args.scene_name)

    print(f"library: {lib}")
    print(f"asset:   {asset_dst} (builtin_revision={builtin_rev})")
    print(f"  sha256: {asset_sha}")
    print(f"scene:   {scene_dst}")
    print(f"  sha256: {scene_sha}")
    print()
    print("如需一键同步虚拟机器人容器，可运行：")
    print("  bash vision-train/scripts/enable_camera_720p.sh")


if __name__ == "__main__":
    main()
