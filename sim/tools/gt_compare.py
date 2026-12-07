#!/usr/bin/env python3
"""Compare the firmware's closed-loop trace against MuJoCo ground truth.

Inputs:
  * logs/trace.jsonl  (HYWK_TRACE from fw_salvador: robot + ball per frame)
  * logs/truth.jsonl  (sim/tools/record_truth.py: MuJoCo physics state)

Metrics (docs/07 section 5, P6):
  * self-localization error  < 0.5 m
  * ball position error      < 0.3 m  (only frames where the firmware saw a ball)
  * ball recall: fraction of truth frames where a ball detection existed when
    the ball was within 3 m of the robot

    python3 sim/tools/gt_compare.py \
        --trace ~/.VirtualRobots/67qsi/workspace/hywk/logs/trace.jsonl \
        --truth ~/.VirtualRobots/67qsi/workspace/hywk/logs/truth.jsonl
"""

from __future__ import annotations

import argparse
import bisect
import json
import math
import sys


def load(path, key):
    rows = []
    with open(path, encoding="utf-8") as f:
        for line in f:
            line = line.strip()
            if not line:
                continue
            try:
                # Older traces printed C's lowercase "nan"; newer ones use
                # JSON null.  Accept both.
                rec = json.loads(line.replace(":nan", ":NaN").replace(",nan", ",NaN"))
            except json.JSONDecodeError:
                continue
            if key in rec:
                rows.append(rec)
    rows.sort(key=lambda r: r["t_us"])
    return rows


def nearest(rows, times, t_us, max_dt_us=150_000):
    i = bisect.bisect_left(times, t_us)
    best = None
    for j in (i - 1, i):
        if 0 <= j < len(rows):
            dt = abs(rows[j]["t_us"] - t_us)
            if best is None or dt < best[0]:
                best = (dt, rows[j])
    if best and best[0] <= max_dt_us:
        return best[1]
    return None


def dist(a, b):
    return math.hypot(a[0] - b[0], a[1] - b[1])


def percentile(values, q):
    if not values:
        return float("nan")
    s = sorted(values)
    idx = min(len(s) - 1, max(0, int(round((len(s) - 1) * q))))
    return s[idx]


def main(argv=None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--trace", required=True)
    ap.add_argument("--truth", required=True)
    ap.add_argument("--self-limit", type=float, default=0.5)
    ap.add_argument("--ball-limit", type=float, default=0.3)
    ap.add_argument("--align", action="store_true",
                    help="also report the residual after the best rigid 2D transform "
                         "(the sim's kickoff side puts its field frame 180 deg from the "
                         "firmware's own-half convention)")
    args = ap.parse_args(argv)

    trace = load(args.trace, "robot")
    truth = load(args.truth, "robot")
    if not trace or not truth:
        print("empty trace or truth file")
        return 1
    truth_t = [r["t_us"] for r in truth]

    self_err, ball_err, ball_seen, ball_near, truth_near = [], [], 0, 0, 0
    ball_accurate = 0

    for rec in trace:
        gt = nearest(truth, truth_t, rec["t_us"])
        if gt is None:
            continue
        robot = rec.get("robot") or []
        if len(robot) == 3 and (abs(robot[0]) + abs(robot[1])) > 0:
            self_err.append(dist(robot, gt["robot"]))

        ball = rec.get("ball") or []
        has_ball = len(ball) == 2 and ball[0] is not None and ball[1] is not None \
            and not (math.isnan(ball[0]) or math.isnan(ball[1]))
        near = dist(gt["robot"], gt["ball"]) < 3.0
        if near:
            truth_near += 1
        if has_ball:
            ball_seen += 1
            if near:
                ball_near += 1
                err = dist(ball, gt["ball"])
                ball_err.append(err)
                if err < args.ball_limit:
                    ball_accurate += 1

    print(f"trace frames          : {len(trace)}")
    print(f"matched with truth    : {len(self_err)}")
    if self_err:
        print(f"self error [m]        : mean {sum(self_err)/len(self_err):.3f}  "
              f"p90 {percentile(self_err, 0.9):.3f}  max {max(self_err):.3f}")
    print(f"frames with a ball    : {ball_seen}")
    print(f"frames ball <3 m      : {truth_near}")
    if ball_err:
        print(f"ball error [m]        : mean {sum(ball_err)/len(ball_err):.3f}  "
              f"p90 {percentile(ball_err, 0.9):.3f}  max {max(ball_err):.3f}")
        print(f"ball present (<3 m)    : {ball_near}/{truth_near} = "
              f"{ball_near/max(truth_near,1):.3f}")
        print(f"ball accurate (<3 m, <{args.ball_limit} m): {ball_accurate}/{truth_near} = "
              f"{ball_accurate/max(truth_near,1):.3f}")
    if args.align and len(self_err) >= 10:
        # Best rigid transform (rotation + translation, no scale) firmware -> truth.
        import math as _m
        pairs_a, pairs_b = [], []
        for rec in trace:
            gt = nearest(truth, truth_t, rec["t_us"])
            if gt is None:
                continue
            robot = rec.get("robot") or []
            if len(robot) == 3 and (abs(robot[0]) + abs(robot[1])) > 0:
                pairs_a.append((robot[0], robot[1]))
                pairs_b.append(tuple(gt["robot"]))
        n = len(pairs_a)
        ax = sum(p[0] for p in pairs_a) / n
        ay = sum(p[1] for p in pairs_a) / n
        bx = sum(p[0] for p in pairs_b) / n
        by = sum(p[1] for p in pairs_b) / n
        dot = cross = 0.0
        for (x, y), (u, v) in zip(pairs_a, pairs_b):
            x0, y0, u0, v0 = x - ax, y - ay, u - bx, v - by
            dot += x0 * u0 + y0 * v0
            cross += x0 * v0 - y0 * u0
        theta = _m.atan2(cross, dot)
        c, s_ = _m.cos(theta), _m.sin(theta)
        tx = bx - (c * ax - s_ * ay)
        ty = by - (s_ * ax + c * ay)
        resid = []
        for (x, y), (u, v) in zip(pairs_a, pairs_b):
            px = c * x - s_ * y + tx
            py = s_ * x + c * y + ty
            resid.append(_m.hypot(px - u, py - v))
        print(f"aligned rigid transform: rot {_m.degrees(theta):+.1f} deg "
              f"t=({tx:+.2f},{ty:+.2f})")
        print(f"aligned self error [m]: mean {sum(resid)/len(resid):.3f}  "
              f"p90 {percentile(resid, 0.9):.3f}  max {max(resid):.3f}")

    ok_self = bool(self_err) and percentile(self_err, 0.9) < args.self_limit
    ok_ball = bool(ball_err) and percentile(ball_err, 0.9) < args.ball_limit
    # Yaw error is not reported yet: the two frames differ by the kickoff-side
    # rotation (see --align), so a raw yaw difference is meaningless.
    print(f"SELF: {'PASS' if ok_self else 'FAIL'} (p90 < {args.self_limit} m)")
    print(f"BALL: {'PASS' if ok_ball else 'FAIL'} (p90 < {args.ball_limit} m)")
    return 0 if ok_self and ok_ball else 1


if __name__ == "__main__":
    sys.exit(main())
