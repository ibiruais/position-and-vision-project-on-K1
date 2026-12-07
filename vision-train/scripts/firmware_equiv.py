#!/usr/bin/env python3
"""固件 PreProcess / PostProcess 的 Python 等价实现。

来源：deploy/Firmware-Salvador/vision/booster_vision/trt_6.2/impl.cpp

  PreProcess  : 1280x800 BGRA -> 2x2 平均 -> 640x400 贴顶，下方补 0，
                平面顺序是 B、G、R（固件送进网络的是 BGR）
  Booster 相机: 544x448，取第 48..447 行，左右各补 48 列
  PostProcess : 输出 [1,13,8400]，类别 0 是球、1..8 取最大分；
                0.2 过滤，球和非球各自 NMS（0.25 / 0.4）；框小于 3x3 丢弃

用法:
  firmware_equiv.py --onnx model.onnx --image frame.jpg --mode sim
"""
import argparse
import json
from dataclasses import dataclass

import cv2
import numpy as np

MEAN = 1.0 / 255.0


@dataclass
class PreprocessMeta:
    src_w: int
    src_h: int
    factor_x: float
    factor_y: float
    off_x: int = 0
    off_y: int = 0
    content_h: int = 400


def preprocess(img_bgra: np.ndarray, mode: str = 'realsense') -> tuple[np.ndarray, PreprocessMeta]:
    """返回 (1,3,640,640) float32 和坐标反算参数。"""
    h, w = img_bgra.shape[:2]
    canvas = np.zeros((640, 640, 3), np.float32)  # B,G,R
    if mode in ('realsense', 'zed2'):
        if w != 1280 or h > 800:
            raise ValueError(f'{mode} expects width 1280 and height <= 800, got {w}x{h}')
        usable_h = min(h, 800) // 2 * 2
        usable_w = 1280
        src = img_bgra[:usable_h, :usable_w]
        # 与 C++ 一致：(v >> 2) 求和，不是先求和再除 4
        blk = (src[0::2, 0::2] >> 2) + (src[0::2, 1::2] >> 2) + \
              (src[1::2, 0::2] >> 2) + (src[1::2, 1::2] >> 2)
        rows = usable_h // 2
        canvas[:rows, :, 0] = blk[..., 0] * MEAN
        canvas[:rows, :, 1] = blk[..., 1] * MEAN
        canvas[:rows, :, 2] = blk[..., 2] * MEAN
        meta = PreprocessMeta(w, h, w / 640.0, 800.0 / 400.0)

    elif mode == 'booster':
        if (w, h) != (544, 448):
            raise ValueError(f'booster expects 544x448, got {w}x{h}')
        crop = img_bgra[48:448]
        canvas[:400, 48:592, 0] = crop[..., 0] * MEAN
        canvas[:400, 48:592, 1] = crop[..., 1] * MEAN
        canvas[:400, 48:592, 2] = crop[..., 2] * MEAN
        meta = PreprocessMeta(w, h, 1.0, 1.0, off_x=-48, off_y=48)

    elif mode == 'sim':
        # 仿真的 320x240：2 倍放大到 640x480，取顶部 400 行，剩下补黑
        up = cv2.resize(img_bgra, (640, 480), interpolation=cv2.INTER_LINEAR)
        canvas[:400] = up[:400, :, :3].astype(np.float32) * MEAN
        meta = PreprocessMeta(w, h, 0.5, 0.5)

    else:
        raise ValueError(f'unknown mode {mode}')

    return canvas.transpose(2, 0, 1)[None], meta


def _nms(boxes, scores):
    if not boxes:
        return []
    idx = cv2.dnn.NMSBoxes(boxes, scores, 0.25, 0.4)
    if idx is None:
        return []
    return np.array(idx).reshape(-1).tolist()


def postprocess(output: np.ndarray, meta: PreprocessMeta, img_w: int, img_h: int):
    """output: (1,13,8400) 或 (13,8400) float32。返回 dict 列表。"""
    out = np.asarray(output, dtype=np.float32)
    if out.ndim == 3:
        out = out[0]
    if out.shape[0] != 13 and out.shape[1] == 13:
        out = out.T
    if out.shape[0] != 13:
        raise ValueError(f'expected [13,8400], got {out.shape}')
    rows = out.T  # (8400,13)
    boxes, scores, classes = [], [], []
    ball_boxes, ball_scores = [], []

    for row in rows:
        x, y, w, h = float(row[0]), float(row[1]), float(row[2]), float(row[3])
        left = int((x - 0.5 * w) * meta.factor_x) + meta.off_x
        top = int((y - 0.5 * h) * meta.factor_y) + meta.off_y
        width = int(w * meta.factor_x)
        height = int(h * meta.factor_y)
        if left < 0 or left > img_w - 1 or top < 0 or top > img_h - 1:
            continue
        right = min(img_w - 1, left + width)
        bottom = min(img_h - 1, top + height)
        width = right - left
        height = bottom - top
        if width < 3 or height < 3:
            continue

        non_ball = row[5:]
        cid = int(np.argmax(non_ball)) + 1
        if float(non_ball[cid - 1]) > 0.2:
            boxes.append([left, top, width, height])
            scores.append(float(non_ball[cid - 1]))
            classes.append(cid)
        ball_score = float(row[4])
        if ball_score > 0.2:
            ball_boxes.append([left, top, width, height])
            ball_scores.append(ball_score)

    result = []
    for i in _nms(boxes, scores):
        x, y, w, h = boxes[i]
        result.append({'class_id': classes[i], 'score': scores[i],
                       'xyxy': [x, y, x + w, y + h]})
    for i in _nms(ball_boxes, ball_scores):
        x, y, w, h = ball_boxes[i]
        result.append({'class_id': 0, 'score': ball_scores[i],
                       'xyxy': [x, y, x + w, y + h]})
    return result


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--onnx', required=True)
    ap.add_argument('--image', required=True)
    ap.add_argument('--mode', default='sim', choices=('sim', 'realsense', 'booster', 'zed2'))
    args = ap.parse_args()

    import onnxruntime as ort
    img = cv2.imread(args.image, cv2.IMREAD_UNCHANGED)
    if img is None:
        raise SystemExit(f'cannot read {args.image}')
    if img.ndim == 3 and img.shape[2] == 3:
        img = cv2.cvtColor(img, cv2.COLOR_BGR2BGRA)
    tensor, meta = preprocess(img, args.mode)
    sess = ort.InferenceSession(args.onnx, providers=['CPUExecutionProvider'])
    out = sess.run(None, {sess.get_inputs()[0].name: tensor})[0]
    dets = postprocess(out, meta, img.shape[1], img.shape[0])
    print(json.dumps(dets, ensure_ascii=False, indent=2))


if __name__ == '__main__':
    main()
