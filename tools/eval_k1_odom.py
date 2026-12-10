#!/usr/bin/env python3
"""Evaluate Booster K1 legged odometry error on the 5-stage route:

  Stage 1: Walk forward 4.0 m  -> (4.0,  0.0,   0 deg)
  Stage 2: Turn right 90 deg   -> (4.0,  0.0, -90 deg)
  Stage 3: Walk forward 3.0 m  -> (4.0, -3.0, -90 deg)
  Stage 4: Turn right 90 deg   -> (4.0, -3.0, -180 deg)
  Stage 5: Walk in circles and return to stop point (default: (4.0, -3.0, -180 deg))

Input CSV columns (required):
  t_us, sdk_x, sdk_y, sdk_theta, imu_yaw
Optional columns:
  gyro_z

Both trajectories are reconstructed and compared:
  - Traj A (Pure SDK): rt/odometer_state (x, y, theta) relative to start.
  - Traj B (Firmware main path): getRelativePosition(rt/odometer_state) with
    jump gate (default 0.20 m) + LowState IMU yaw_diff fusion.
"""

from __future__ import annotations

import argparse
import csv
import json
import math
import sys
from dataclasses import dataclass
from typing import Dict, List, Optional, Tuple


DEFAULT_TARGETS = {
    "stage1": {"x": 4.0, "y": 0.0, "yaw_deg": 0.0, "dist": 4.0, "dyaw_deg": 0.0},
    "stage2": {"x": 4.0, "y": 0.0, "yaw_deg": -90.0, "dist": 0.0, "dyaw_deg": -90.0},
    "stage3": {"x": 4.0, "y": -3.0, "yaw_deg": -90.0, "dist": 3.0, "dyaw_deg": 0.0},
    "stage4": {"x": 4.0, "y": -3.0, "yaw_deg": -180.0, "dist": 0.0, "dyaw_deg": -90.0},
    # Default assumes circle closes back at P4 with 1 full CW turn (-360 deg).
    "stage5": {"x": 4.0, "y": -3.0, "yaw_deg": -180.0, "dist": None, "dyaw_deg": -360.0},
}


def wrap_pi(angle: float) -> float:
    """Wrap angle in radians to (-pi, pi]."""
    res = (angle + math.pi) % (2.0 * math.pi) - math.pi
    return math.pi if res == -math.pi else res


def rel_pos(x1: float, y1: float, th1: float, x2: float, y2: float, th2: float) -> Tuple[float, float, float]:
    """Match htwk::getRelativePosition() in sensor_pub_sub.cpp."""
    dx = x2 - x1
    dy = y2 - y1
    rx = dx * math.cos(th1) + dy * math.sin(th1)
    ry = -dx * math.sin(th1) + dy * math.cos(th1)
    rth = wrap_pi(th2 - th1)
    return rx, ry, rth


@dataclass
class Sample:
    t_us: int
    sdk_x: float
    sdk_y: float
    sdk_theta: float
    imu_yaw: float
    gyro_z: Optional[float] = None


@dataclass
class PosePoint:
    t_us: int
    x: float
    y: float
    yaw: float
    unwrapped_yaw: float
    cum_dist: float


def load_csv(path: str) -> List[Sample]:
    samples: List[Sample] = []
    with open(path, newline="", encoding="utf-8") as f:
        reader = csv.DictReader(f)
        for row in reader:
            gz = row.get("gyro_z")
            samples.append(
                Sample(
                    t_us=int(float(row["t_us"])),
                    sdk_x=float(row["sdk_x"]),
                    sdk_y=float(row["sdk_y"]),
                    sdk_theta=float(row["sdk_theta"]),
                    imu_yaw=float(row["imu_yaw"]),
                    gyro_z=float(gz) if gz not in (None, "") else None,
                )
            )
    samples.sort(key=lambda s: s.t_us)
    if len(samples) < 2:
        raise ValueError(f"Need at least 2 samples in {path}, got {len(samples)}")
    return samples


def reconstruct_trajectories(
    samples: List[Sample],
    scale_x: float = 1.0,
    scale_y: float = 1.0,
    jump_gate: float = 0.20,
) -> Tuple[List[PosePoint], List[PosePoint], int, List[float], List[float]]:
    """Reconstruct Traj A (pure SDK) and Traj B (SDK rel + IMU yaw_diff)."""
    s0 = samples[0]
    traj_a: List[PosePoint] = [PosePoint(s0.t_us, 0.0, 0.0, 0.0, 0.0, 0.0)]
    traj_b: List[PosePoint] = [PosePoint(s0.t_us, 0.0, 0.0, 0.0, 0.0, 0.0)]

    step_speeds: List[float] = [0.0]
    step_yaw_rates: List[float] = [0.0]

    unwrapped_a = 0.0
    cum_a = 0.0

    bx, by, byaw, unwrapped_b, cum_b = 0.0, 0.0, 0.0, 0.0, 0.0
    jump_count = 0

    for prev, curr in zip(samples[:-1], samples[1:]):
        dt = max((curr.t_us - prev.t_us) * 1e-6, 1e-4)

        # Traj A: transform raw SDK pose into start frame
        ax, ay, ath = rel_pos(s0.sdk_x, s0.sdk_y, s0.sdk_theta, curr.sdk_x, curr.sdk_y, curr.sdk_theta)
        dth_a = wrap_pi(curr.sdk_theta - prev.sdk_theta)
        unwrapped_a += dth_a
        step_a = math.hypot(ax - traj_a[-1].x, ay - traj_a[-1].y)
        cum_a += step_a
        traj_a.append(PosePoint(curr.t_us, ax, ay, ath, unwrapped_a, cum_a))

        # Traj B: body-frame increment + jump gate + IMU yaw_diff
        rx, ry, _ = rel_pos(prev.sdk_x, prev.sdk_y, prev.sdk_theta, curr.sdk_x, curr.sdk_y, curr.sdk_theta)
        step_raw = math.hypot(rx, ry)
        dyaw_imu = wrap_pi(curr.imu_yaw - prev.imu_yaw)

        if step_raw > jump_gate:
            jump_count += 1
            step_speeds.append(0.0)
            step_yaw_rates.append(abs(dyaw_imu) / dt)
            traj_b.append(PosePoint(curr.t_us, bx, by, byaw, unwrapped_b, cum_b))
            continue

        sx = rx * scale_x
        sy = ry * scale_y
        bx += sx * math.cos(byaw) - sy * math.sin(byaw)
        by += sx * math.sin(byaw) + sy * math.cos(byaw)
        byaw = wrap_pi(byaw + dyaw_imu)
        unwrapped_b += dyaw_imu
        step_b = math.hypot(sx, sy)
        cum_b += step_b
        traj_b.append(PosePoint(curr.t_us, bx, by, byaw, unwrapped_b, cum_b))

        step_speeds.append(step_b / dt)
        yaw_rate = abs(curr.gyro_z) if curr.gyro_z is not None else abs(dyaw_imu) / dt
        step_yaw_rates.append(yaw_rate)

    return traj_a, traj_b, jump_count, step_speeds, step_yaw_rates


def detect_pause_plateaus(
    traj: List[PosePoint],
    speeds: List[float],
    yaw_rates: List[float],
    v_thresh: float = 0.04,
    w_thresh: float = 0.08,
    min_pause_s: float = 1.0,
) -> List[Tuple[int, int]]:
    """Detect contiguous stationary index ranges [start_idx, end_idx]."""
    n = len(traj)
    # Smooth over ~0.3 s window to avoid single-step jitter splitting pauses
    win = max(1, min(15, n // 50))
    is_still = [False] * n
    for i in range(n):
        lo = max(0, i - win)
        hi = min(n, i + win + 1)
        avg_v = sum(speeds[lo:hi]) / (hi - lo)
        avg_w = sum(yaw_rates[lo:hi]) / (hi - lo)
        is_still[i] = (avg_v < v_thresh) and (avg_w < w_thresh)

    plateaus: List[Tuple[int, int]] = []
    start = None
    for i, still in enumerate(is_still):
        if still and start is None:
            start = i
        elif not still and start is not None:
            dur = (traj[i - 1].t_us - traj[start].t_us) * 1e-6
            if dur >= min_pause_s:
                plateaus.append((start, i - 1))
            start = None
    if start is not None:
        dur = (traj[-1].t_us - traj[start].t_us) * 1e-6
        if dur >= min_pause_s:
            plateaus.append((start, n - 1))
    return plateaus


def average_pose(traj: List[PosePoint], idx_range: Tuple[int, int]) -> PosePoint:
    lo, hi = idx_range
    pts = traj[lo : hi + 1]
    k = len(pts)
    return PosePoint(
        t_us=pts[k // 2].t_us,
        x=sum(p.x for p in pts) / k,
        y=sum(p.y for p in pts) / k,
        yaw=math.atan2(sum(math.sin(p.yaw) for p in pts), sum(math.cos(p.yaw) for p in pts)),
        unwrapped_yaw=sum(p.unwrapped_yaw for p in pts) / k,
        cum_dist=sum(p.cum_dist for p in pts) / k,
    )


def summarize_stage(
    name: str,
    p_start: PosePoint,
    p_end: PosePoint,
    gt_prev: Dict[str, Optional[float]],
    gt_curr: Dict[str, Optional[float]],
) -> Dict[str, float]:
    """Compute per-stage and cumulative metrics for one stage."""
    seg_dx_world = p_end.x - p_start.x
    seg_dy_world = p_end.y - p_start.y
    # Express segment displacement in p_start's local heading frame
    seg_fwd = seg_dx_world * math.cos(p_start.yaw) + seg_dy_world * math.sin(p_start.yaw)
    seg_lat = -seg_dx_world * math.sin(p_start.yaw) + seg_dy_world * math.cos(p_start.yaw)
    seg_chord = math.hypot(seg_dx_world, seg_dy_world)
    seg_path = p_end.cum_dist - p_start.cum_dist
    seg_dyaw_deg = math.degrees(p_end.unwrapped_yaw - p_start.unwrapped_yaw)

    gt_dx = gt_curr["x"] - gt_prev["x"]
    gt_dy = gt_curr["y"] - gt_prev["y"]
    gt_chord = math.hypot(gt_dx, gt_dy)

    pos_err = math.hypot(p_end.x - gt_curr["x"], p_end.y - gt_curr["y"])
    yaw_err_deg = math.degrees(wrap_pi(p_end.yaw - math.radians(gt_curr["yaw_deg"])))

    res: Dict[str, float] = {
        "dur_s": (p_end.t_us - p_start.t_us) * 1e-6,
        "end_x": p_end.x,
        "end_y": p_end.y,
        "end_yaw_deg": math.degrees(p_end.yaw),
        "seg_fwd": seg_fwd,
        "seg_lat": seg_lat,
        "seg_chord": seg_chord,
        "seg_path": seg_path,
        "seg_dyaw_deg": seg_dyaw_deg,
        "gt_chord": gt_chord,
        "cum_pos_err": pos_err,
        "cum_yaw_err_deg": yaw_err_deg,
    }
    if gt_curr.get("dist") is not None and gt_curr["dist"] > 0.1:
        res["dist_err"] = seg_chord - gt_curr["dist"]
        res["scale_est"] = gt_curr["dist"] / max(seg_chord, 1e-6)
    if gt_curr.get("dyaw_deg") is not None:
        res["dyaw_err_deg"] = seg_dyaw_deg - gt_curr["dyaw_deg"]
    return res


def load_targets(gt_json: Optional[str]) -> Dict[str, Dict[str, Optional[float]]]:
    targets = {k: dict(v) for k, v in DEFAULT_TARGETS.items()}
    if gt_json:
        with open(gt_json, encoding="utf-8") as f:
            user_gt = json.load(f)
        for k, v in user_gt.items():
            if k in targets:
                targets[k].update(v)
        # Recompute chord dist for straight stages if x/y changed without explicit dist
        if "stage1" in user_gt and "dist" not in user_gt["stage1"]:
            targets["stage1"]["dist"] = math.hypot(targets["stage1"]["x"], targets["stage1"]["y"])
        if "stage3" in user_gt and "dist" not in user_gt["stage3"]:
            targets["stage3"]["dist"] = math.hypot(
                targets["stage3"]["x"] - targets["stage2"]["x"],
                targets["stage3"]["y"] - targets["stage2"]["y"],
            )
    return targets


def find_stop_boundaries(
    traj: List[PosePoint],
    speeds: List[float],
    yaw_rates: List[float],
    split_times_s: Optional[List[float]],
    v_thresh: float,
    w_thresh: float,
    min_pause_s: float,
) -> List[Tuple[int, int]]:
    """Return 6 stationary ranges [S0, S1, S2, S3, S4, S5] bounding Stages 1..5."""
    if split_times_s is not None:
        if len(split_times_s) != 6:
            raise ValueError("--split-times-s must provide exactly 6 timestamps (in seconds from t0)")
        t0 = traj[0].t_us
        ranges = []
        for ts in split_times_s:
            target_us = t0 + int(ts * 1e6)
            idx = min(range(len(traj)), key=lambda i: abs(traj[i].t_us - target_us))
            lo = max(0, idx - 5)
            hi = min(len(traj) - 1, idx + 5)
            ranges.append((lo, hi))
        return ranges

    plateaus = detect_pause_plateaus(traj, speeds, yaw_rates, v_thresh, w_thresh, min_pause_s)
    if len(plateaus) != 6:
        raise RuntimeError(
            f"Auto pause detection found {len(plateaus)} plateaus (expected 6 for Start + 5 stage stops). "
            f"Detected times [s]: {[(round((traj[a].t_us - traj[0].t_us)*1e-6, 2), round((traj[b].t_us - traj[0].t_us)*1e-6, 2)) for a, b in plateaus]}. "
            f"Tune --v-thresh / --w-thresh / --min-pause-s or pass --split-times-s t0,t1,t2,t3,t4,t5."
        )
    return plateaus


def evaluate_one_trajectory(
    label: str,
    traj: List[PosePoint],
    stops: List[Tuple[int, int]],
    targets: Dict[str, Dict[str, Optional[float]]],
) -> Dict[str, object]:
    stop_poses = [average_pose(traj, s) for s in stops]
    gt_p0 = {"x": 0.0, "y": 0.0, "yaw_deg": 0.0}

    stage_keys = ["stage1", "stage2", "stage3", "stage4", "stage5"]
    stage_names = [
        "Stage 1 (Walk +4m)",
        "Stage 2 (Turn -90deg)",
        "Stage 3 (Walk +3m)",
        "Stage 4 (Turn -90deg)",
        "Stage 5 (Circle)",
    ]

    results = []
    prev_gt = gt_p0
    for idx, (key, sname) in enumerate(zip(stage_keys, stage_names)):
        curr_gt = targets[key]
        metrics = summarize_stage(sname, stop_poses[idx], stop_poses[idx + 1], prev_gt, curr_gt)
        results.append((sname, metrics))
        prev_gt = curr_gt

    total_path = stop_poses[-1].cum_dist - stop_poses[0].cum_dist
    end_metrics = results[-1][1]
    rte_pct = (end_metrics["cum_pos_err"] / max(total_path, 1e-6)) * 100.0

    # Combined straight-line scale factor from Stage 1 (4m) and Stage 3 (3m)
    s1 = results[0][1]
    s3 = results[2][1]
    gt_straight = (targets["stage1"]["dist"] or 0.0) + (targets["stage3"]["dist"] or 0.0)
    odo_straight = s1["seg_chord"] + s3["seg_chord"]
    rec_scale_x = gt_straight / max(odo_straight, 1e-6)

    print(f"\n=== {label} ===")
    for sname, m in results:
        extra = []
        if "dist_err" in m:
            extra.append(f"seg_chord={m['seg_chord']:.3f}m (err={m['dist_err']:+.3f}m, scale={m['scale_est']:.4f})")
        else:
            extra.append(f"seg_path={m['seg_path']:.3f}m, chord={m['seg_chord']:.3f}m")
        if "dyaw_err_deg" in m:
            extra.append(f"seg_dyaw={m['seg_dyaw_deg']:+.2f}deg (err={m['dyaw_err_deg']:+.2f}deg)")
        extra.append(f"lat_drift={m['seg_lat']:+.3f}m")
        extra.append(f"cum_err=({m['cum_pos_err']:.3f}m, {m['cum_yaw_err_deg']:+.2f}deg)")
        print(f"  {sname:<22} | dur={m['dur_s']:5.1f}s | " + " | ".join(extra))

    print(
        f"  [SUMMARY] total_path={total_path:.3f}m | end=({end_metrics['end_x']:.3f}, {end_metrics['end_y']:.3f}, "
        f"{end_metrics['end_yaw_deg']:.2f}deg) | final_pos_err={end_metrics['cum_pos_err']:.3f}m "
        f"({rte_pct:.2f}%) | final_yaw_err={end_metrics['cum_yaw_err_deg']:+.2f}deg | "
        f"recommended odom_scale_x={rec_scale_x:.4f}"
    )

    return {
        "label": label,
        "total_path_m": round(total_path, 4),
        "final_pos_err_m": round(end_metrics["cum_pos_err"], 4),
        "rte_pct": round(rte_pct, 3),
        "final_yaw_err_deg": round(end_metrics["cum_yaw_err_deg"], 3),
        "recommended_odom_scale_x": round(rec_scale_x, 4),
        "stages": {name: m for name, m in results},
    }


def maybe_plot(traj_a: List[PosePoint], traj_b: List[PosePoint], out_png: str) -> None:
    try:
        import matplotlib.pyplot as plt  # type: ignore
    except ImportError:
        print(f"[WARN] matplotlib not installed, skipping plot {out_png}", file=sys.stderr)
        return

    plt.figure(figsize=(7, 6))
    plt.plot([p.x for p in traj_a], [p.y for p in traj_a], label="Traj A (Pure SDK)", linestyle="--")
    plt.plot([p.x for p in traj_b], [p.y for p in traj_b], label="Traj B (SDK + IMU)")
    gt_x = [0.0, 4.0, 4.0]
    gt_y = [0.0, 0.0, -3.0]
    plt.plot(gt_x, gt_y, "ko-", label="GT Waypoints (P0->P1/P2->P3/P4)")
    plt.axis("equal")
    plt.grid(True, alpha=0.3)
    plt.xlabel("X [m]")
    plt.ylabel("Y [m]")
    plt.title("K1 Odometry Route Evaluation")
    plt.legend()
    plt.tight_layout()
    plt.savefig(out_png, dpi=150)
    print(f"Saved trajectory plot to {out_png}")


def main(argv: Optional[List[str]] = None) -> int:
    ap = argparse.ArgumentParser(description="Evaluate K1 5-stage legged odometry CSV log.")
    ap.add_argument("--csv", required=True, help="Input CSV with t_us,sdk_x,sdk_y,sdk_theta,imu_yaw[,gyro_z]")
    ap.add_argument("--gt-json", default=None, help="Optional JSON overriding per-stage measured ground truth")
    ap.add_argument("--scale-x", type=float, default=1.0, help="Pre-applied odom_scale_x for Traj B")
    ap.add_argument("--scale-y", type=float, default=1.0, help="Pre-applied odom_scale_y for Traj B")
    ap.add_argument("--jump-gate", type=float, default=0.20, help="Single-step SDK jump rejection gate [m]")
    ap.add_argument("--v-thresh", type=float, default=0.04, help="Stationary linear speed threshold [m/s]")
    ap.add_argument("--w-thresh", type=float, default=0.08, help="Stationary angular speed threshold [rad/s]")
    ap.add_argument("--min-pause-s", type=float, default=1.0, help="Minimum pause duration [s] between stages")
    ap.add_argument("--split-times-s", default=None, help="Manual 6 stop timestamps in seconds: t0,t1,t2,t3,t4,t5")
    ap.add_argument("--out-json", default=None, help="Optional JSON summary output path")
    ap.add_argument("--plot", default=None, help="Optional PNG plot output path")
    args = ap.parse_args(argv)

    samples = load_csv(args.csv)
    traj_a, traj_b, jumps, speeds, yaw_rates = reconstruct_trajectories(
        samples, scale_x=args.scale_x, scale_y=args.scale_y, jump_gate=args.jump_gate
    )
    split_times = [float(x) for x in args.split_times_s.split(",")] if args.split_times_s else None
    stops = find_stop_boundaries(
        traj_b, speeds, yaw_rates, split_times, args.v_thresh, args.w_thresh, args.min_pause_s
    )
    targets = load_targets(args.gt_json)

    print(f"Loaded {len(samples)} samples | duration={(samples[-1].t_us - samples[0].t_us)*1e-6:.2f}s | SDK jumps(>{args.jump_gate}m)={jumps}")
    summary_a = evaluate_one_trajectory("Traj A: Pure SDK (rt/odometer_state)", traj_a, stops, targets)
    summary_b = evaluate_one_trajectory("Traj B: Firmware Fusion (SDK rel + IMU yaw_diff)", traj_b, stops, targets)

    if args.out_json:
        with open(args.out_json, "w", encoding="utf-8") as f:
            json.dump({"jumps": jumps, "traj_a": summary_a, "traj_b": summary_b}, f, indent=2)
        print(f"Saved JSON report to {args.out_json}")

    if args.plot:
        maybe_plot(traj_a, traj_b, args.plot)
    return 0


if __name__ == "__main__":
    sys.exit(main())
