#!/usr/bin/env python3
"""Host PC live viewer & remote shutter for K1 camera monitor (k1_cam_live_capture.py).

Automatically avoids the local NumPy 2.x vs system OpenCV 4.5 ABI mismatch by
re-launching with PYTHONNOUSERSITE=1 when needed.
"""

from __future__ import annotations

import argparse
import json
import os
import sys
import time
import urllib.request
from pathlib import Path

if os.environ.get("PYTHONNOUSERSITE") != "1":
    try:
        import numpy as _np  # type: ignore

        if int(_np.__version__.split(".")[0]) >= 2:
            env = os.environ.copy()
            env["PYTHONNOUSERSITE"] = "1"
            os.execvpe(sys.executable, [sys.executable] + sys.argv, env)
    except Exception:
        pass

import cv2  # type: ignore
import numpy as np  # type: ignore


def fetch_json(url: str, timeout: float = 1.5) -> dict:
    with urllib.request.urlopen(url, timeout=timeout) as resp:
        return json.loads(resp.read().decode("utf-8"))


def post_json(url: str, timeout: float = 2.0) -> dict:
    req = urllib.request.Request(url, data=b"", method="POST")
    with urllib.request.urlopen(req, timeout=timeout) as resp:
        return json.loads(resp.read().decode("utf-8"))


def iter_mjpeg_frames(stream_url: str):
    with urllib.request.urlopen(stream_url, timeout=5.0) as resp:
        buf = bytearray()
        while True:
            chunk = resp.read1(4096) if hasattr(resp, "read1") else resp.read(1024)
            if not chunk:
                break
            buf.extend(chunk)
            start = buf.find(b"\xff\xd8")
            end = buf.find(b"\xff\xd9", start + 2) if start != -1 else -1
            if start != -1 and end != -1:
                jpg = bytes(buf[start : end + 2])
                del buf[: end + 2]
                arr = np.frombuffer(jpg, dtype=np.uint8)
                frame = cv2.imdecode(arr, cv2.IMREAD_COLOR)
                if frame is not None:
                    yield frame


def main() -> int:
    ap = argparse.ArgumentParser(description="PC live viewer for K1 camera stream")
    ap.add_argument("--url", default="http://127.0.0.1:8790", help="K1 monitor base URL")
    ap.add_argument("--local-save", default=None, help="Optional PC dir to also mirror full-res snapped JPGs")
    args = ap.parse_args()

    base = args.url.rstrip("/")
    local_dir = Path(args.local_save).expanduser() if args.local_save else None
    if local_dir is not None:
        local_dir.mkdir(parents=True, exist_ok=True)

    status = {}
    last_status_t = 0.0
    banner_msg = "Space:Snap | Arrows/IJKL:Head | r:Reset | a:Auto | q:Quit"

    print(f"Connecting to {base}/stream.mjpg ...")
    while True:
        try:
            for frame in iter_mjpeg_frames(f"{base}/stream.mjpg"):
                now = time.monotonic()
                if now - last_status_t >= 0.5:
                    try:
                        status = fetch_json(f"{base}/status.json", timeout=0.6)
                    except Exception:
                        pass
                    last_status_t = now

                vis = frame.copy()
                res_s = f"{status.get('width', '?')}x{status.get('height', '?')}"
                fps_s = f"{status.get('fps', 0.0):.1f}Hz"
                saved_s = f"saved={status.get('saved', 0)}"
                head = status.get("head_rad")
                head_s = f"head=({head[0]:.2f},{head[1]:.2f})" if head else "head=N/A"
                hud1 = f"{res_s} | {fps_s} | {saved_s} | {head_s}"
                cv2.rectangle(vis, (0, 0), (vis.shape[1], 52), (20, 20, 20), -1)
                cv2.putText(vis, hud1, (10, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.52, (140, 240, 170), 1, cv2.LINE_AA)
                cv2.putText(vis, banner_msg, (10, 42), cv2.FONT_HERSHEY_SIMPLEX, 0.48, (230, 230, 230), 1, cv2.LINE_AA)

                cv2.imshow("K1 Live Monitor", vis)
                kex = cv2.waitKeyEx(1)
                if kex == -1:
                    continue
                key = kex & 0xFF
                if key in (ord("q"), 27):
                    cv2.destroyAllWindows()
                    return 0
                if key in (ord(" "), ord("s")):
                    res = post_json(f"{base}/api/snap")
                    if res.get("ok"):
                        fname = res["file"]
                        banner_msg = f"K1 saved: {fname}"
                        if local_dir is not None:
                            with urllib.request.urlopen(f"{base}/snap.jpg", timeout=2.0) as sr:
                                (local_dir / Path(fname).with_suffix(".jpg").name).write_bytes(sr.read())
                            banner_msg += f" (+PC {local_dir.name})"
                    else:
                        banner_msg = f"Snap error: {res.get('error')}"
                elif key == ord("a"):
                    cur = bool(status.get("auto_enabled", False))
                    res = post_json(f"{base}/api/auto?enable={0 if cur else 1}")
                    banner_msg = f"Auto capture: {res.get('auto_enabled')}"
                elif kex in (82, 65362, ord("i")):  # Up / i
                    res = post_json(f"{base}/api/head?dyaw=0&dpitch=-0.08")
                    banner_msg = f"Head -> yaw={res.get('target_yaw', 0):.2f} pitch={res.get('target_pitch', 0):.2f}" if res.get("ok") else f"Head err: {res.get('error')}"
                elif kex in (84, 65364, ord("k")):  # Down / k
                    res = post_json(f"{base}/api/head?dyaw=0&dpitch=0.08")
                    banner_msg = f"Head -> yaw={res.get('target_yaw', 0):.2f} pitch={res.get('target_pitch', 0):.2f}" if res.get("ok") else f"Head err: {res.get('error')}"
                elif kex in (81, 65361, ord("j")):  # Left / j
                    res = post_json(f"{base}/api/head?dyaw=0.08&dpitch=0")
                    banner_msg = f"Head -> yaw={res.get('target_yaw', 0):.2f} pitch={res.get('target_pitch', 0):.2f}" if res.get("ok") else f"Head err: {res.get('error')}"
                elif kex in (83, 65363, ord("l")):  # Right / l
                    res = post_json(f"{base}/api/head?dyaw=-0.08&dpitch=0")
                    banner_msg = f"Head -> yaw={res.get('target_yaw', 0):.2f} pitch={res.get('target_pitch', 0):.2f}" if res.get("ok") else f"Head err: {res.get('error')}"
                elif key in (ord("r"), ord("0")):
                    res = post_json(f"{base}/api/head?yaw=0&pitch=0")
                    banner_msg = "Head reset (0, 0)" if res.get("ok") else f"Head err: {res.get('error')}"
        except KeyboardInterrupt:
            break
        except Exception as exc:
            print(f"[WAIT] Stream unavailable ({exc}), retrying in 1s...")
            time.sleep(1.0)
    cv2.destroyAllWindows()
    return 0


if __name__ == "__main__":
    sys.exit(main())
