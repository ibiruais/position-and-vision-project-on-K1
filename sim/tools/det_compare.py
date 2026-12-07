#!/usr/bin/env python3
"""Compare ort_det_check output against the firmware_equiv.py reference.

Both sides run s1_720v2_best.onnx on the same 1280x720 images:

  * C++ side: `ort_det_check` (YoloV8DetectorORT::PreProcess/PostProcess);
  * Python side: vision-train/scripts/firmware_equiv.py with the channel order
    flipped to RGB (the ORT backend feeds RGB).

Acceptance (docs/07 P4): every image has the same class multiset and every
matched detection has IoU > 0.9.

    ~/venvs/hywk-yolo/bin/python sim/tools/det_compare.py \
        --onnx vision-train/exports/s1_720v2_best.onnx \
        --images vision-train/data/sim_720p_v2/val/images \
        --det-json /tmp/det_check.jsonl --limit 200
"""

from __future__ import annotations

import argparse
import json
import sys
from collections import Counter
from pathlib import Path

import cv2
import numpy as np

REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO / "vision-train" / "scripts"))

import firmware_equiv as fe  # noqa: E402


def iou(a, b) -> float:
    ax1, ay1, ax2, ay2 = a
    bx1, by1, bx2, by2 = b
    ix1, iy1 = max(ax1, bx1), max(ay1, by1)
    ix2, iy2 = min(ax2, bx2), min(ay2, by2)
    iw, ih = max(0.0, ix2 - ix1), max(0.0, iy2 - iy1)
    inter = iw * ih
    union = (ax2 - ax1) * (ay2 - ay1) + (bx2 - bx1) * (by2 - by1) - inter
    return inter / union if union > 0 else 0.0


def match(ref, cand, threshold=0.9):
    """Greedy one-to-one matching inside the same class."""
    used = set()
    pairs = []
    unmatched_ref = []
    for r in ref:
        best, best_iou = None, 0.0
        for j, c in enumerate(cand):
            if j in used or c["class_id"] != r["class_id"]:
                continue
            v = iou(r["xyxy"], c["xyxy"])
            if v > best_iou:
                best, best_iou = j, v
        if best is not None and best_iou >= threshold:
            used.add(best)
            pairs.append(best_iou)
        else:
            unmatched_ref.append(r)
    return pairs, unmatched_ref


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--onnx", required=True)
    ap.add_argument("--images", required=True)
    ap.add_argument("--det-json", required=True)
    ap.add_argument("--limit", type=int, default=200)
    ap.add_argument("--mode", default="realsense")
    args = ap.parse_args()

    import onnxruntime as ort

    session = ort.InferenceSession(args.onnx, providers=["CPUExecutionProvider"])
    input_name = session.get_inputs()[0].name

    cpp = {}
    with open(args.det_json) as f:
        for line in f:
            line = line.strip()
            if not line:
                continue
            rec = json.loads(line)
            cpp[rec["file"]] = rec["detections"]

    images = sorted(p for p in Path(args.images).iterdir()
                    if p.suffix.lower() in (".jpg", ".jpeg", ".png"))[:args.limit]

    total_det = 0
    class_mismatch = []
    low_iou = []
    missing = []
    ious = []

    for path in images:
        bgr = cv2.imread(str(path), cv2.IMREAD_COLOR)
        if bgr is None:
            continue
        bgra = cv2.cvtColor(bgr, cv2.COLOR_BGR2BGRA)
        tensor, meta = fe.preprocess(bgra, mode=args.mode)
        tensor = tensor[:, ::-1]  # BGR -> RGB, matching DETECTOR_INPUT_RGB
        out = session.run(None, {input_name: np.ascontiguousarray(tensor)})[0]
        py = fe.postprocess(out, meta, bgr.shape[1], bgr.shape[0])
        py = [{"class_id": d["class_id"],
               "xyxy": d["xyxy"]} for d in py]

        if path.name not in cpp:
            missing.append(path.name)
            continue
        cc = [{"class_id": d["class_id"],
               "xyxy": [d["x"], d["y"], d["x"] + d["w"], d["y"] + d["h"]]}
              for d in cpp[path.name]]
        total_det += len(cc)

        if Counter(d["class_id"] for d in cc) != Counter(d["class_id"] for d in py):
            class_mismatch.append((path.name, len(cc), len(py)))
        pairs, unmatched = match(py, cc)
        ious.extend(pairs)
        if unmatched or len(cc) != len(py):
            low_iou.append((path.name, len(py), len(cc), len(pairs)))

    print(f"images compared      : {len(images) - len(missing)}")
    print(f"images missing in C++: {len(missing)}")
    print(f"detections (C++)     : {total_det}")
    print(f"class multiset diffs : {len(class_mismatch)}")
    print(f"detection set diffs  : {len(low_iou)}")
    if ious:
        print(f"IoU matched pairs    : {len(ious)}, min {min(ious):.4f}, "
              f"mean {float(np.mean(ious)):.4f}")
    for name, a, b in class_mismatch[:5]:
        print(f"  class diff {name}: cpp={a} py={b}")
    for name, a, b, c in low_iou[:5]:
        print(f"  det diff   {name}: py={a} cpp={b} matched={c}")

    ok = not missing and not class_mismatch and not low_iou and (not ious or min(ious) >= 0.9)
    print("RESULT:", "PASS" if ok else "FAIL")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
