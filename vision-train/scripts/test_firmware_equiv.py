#!/usr/bin/env python3
"""firmware_equiv 的合成数据自检，不依赖模型和 onnxruntime。"""
import numpy as np

from firmware_equiv import postprocess, preprocess


def empty_output():
    return np.zeros((1, 13, 8400), np.float32)


def set_box(out, anchor, x, y, w, h, cls=None, score=0.0, ball=0.0):
    out[0, 0, anchor] = x
    out[0, 1, anchor] = y
    out[0, 2, anchor] = w
    out[0, 3, anchor] = h
    out[0, 4, anchor] = ball
    if cls is not None:
        out[0, 5 + cls - 1, anchor] = score


def main():
    # sim：320x240 -> 2 倍，factor 0.5
    tensor, meta = preprocess(np.zeros((240, 320, 4), np.uint8), 'sim')
    assert tensor.shape == (1, 3, 640, 640), tensor.shape
    assert (tensor[0, :, 400:, :] == 0).all(), 'bottom must stay black'
    assert meta.factor_x == 0.5 and meta.factor_y == 0.5

    out = empty_output()
    set_box(out, 0, 100, 80, 20, 10, cls=3, score=0.8)
    set_box(out, 1, 320, 200, 40, 40, ball=0.9)
    dets = postprocess(out, meta, 320, 240)
    by_cls = {d['class_id']: d for d in dets}
    assert 3 in by_cls and 0 in by_cls, dets
    assert by_cls[3]['xyxy'] == [45, 37, 55, 42], by_cls[3]
    assert by_cls[0]['xyxy'] == [150, 90, 170, 110], by_cls[0]

    # 0.22 能过 0.2 的过滤，但过不了 NMSBoxes 的 0.25
    out2 = empty_output()
    set_box(out2, 0, 100, 100, 20, 20, cls=3, score=0.22)
    assert postprocess(out2, meta, 320, 240) == []

    # 小于 3x3 的框丢弃
    out3 = empty_output()
    set_box(out3, 0, 100, 100, 4, 4, cls=3, score=0.9)
    assert postprocess(out3, meta, 320, 240) == []

    # 同一个 anchor 同时过球和 L 的阈值时，两类的框都会保留
    out4 = empty_output()
    set_box(out4, 0, 320, 200, 40, 40, cls=3, score=0.7, ball=0.7)
    assert len(postprocess(out4, meta, 320, 240)) == 2

    # booster：544x448，offset x-48 / y+48
    tb, mb = preprocess(np.zeros((448, 544, 4), np.uint8), 'booster')
    assert tb.shape == (1, 3, 640, 640)
    assert (tb[0, :, :, :48] == 0).all() and (tb[0, :, :, 592:] == 0).all()
    out5 = empty_output()
    set_box(out5, 0, 320, 200, 40, 40, ball=0.9)
    d5 = postprocess(out5, mb, 544, 448)[0]
    assert d5['xyxy'] == [252, 228, 292, 268], d5

    # realsense：1280x800 -> factor 2
    tr, mr = preprocess(np.zeros((800, 1280, 4), np.uint8), 'realsense')
    assert tr.shape == (1, 3, 640, 640)
    out6 = empty_output()
    set_box(out6, 0, 320, 200, 40, 40, ball=0.9)
    d6 = postprocess(out6, mr, 1280, 800)[0]
    assert d6['xyxy'] == [600, 360, 680, 440], d6

    # 通道顺序：纯蓝 (B=255) 的 BGRA 图，plane 0 应该是 1.0
    bgra = np.zeros((800, 1280, 4), np.uint8)
    bgra[..., 0] = 255
    tr, _ = preprocess(bgra, 'realsense')
    assert abs(tr[0, 0, 0, 0] - 252 / 255) < 1e-6
    assert tr[0, 2, 0, 0] == 0
    print('firmware_equiv self-test: OK')


if __name__ == '__main__':
    main()
