#!/usr/bin/env python3
"""仿真采集巡游（v3：离散姿态步进防连拍 + 脚下球/角点/多样化负样本）。

模式：
  ball       走到球周围 1.5–4.5 m，多俯仰/偏航角看球
  feet_ball  走到球周围 0.25–1.10 m，低头（0.35–0.84 rad）看脚前/脚边大球
  corners    走向禁区 T/L、中圈 X、点球点、近景完整门柱（1.2–3.2 m）
  field      场内随机走位看地面标线
  mixed      加权混合（feet_ball 35%, corners 30%, ball 20%, field 15%）
  neg_mixed  多样化负样本（外围白墙、天空、低头空看草皮/脚面/纯直线）

每个离散头部姿态流程：
  1. 机器人停稳，写 capture_ready=0
  2. set_head_angle(pitch, yaw)，等待 settle_sec（默认 1.0 s）让渲染与真值同步
  3. 写 capture_ready=1 并保持 pulse_sec（默认 0.5 s），配合导出器 --min-gap 0.7 只存 1 帧
  4. 写 capture_ready=0，切换下一个姿态或步行去下一点
"""
import argparse
import math
import os
import random
import time

from boosteros.robots.booster import BoosterRobot

POSE = '/root/workspace/hywk-studio-pose.txt'
READY = '/root/workspace/capture_ready'
MAX_V = 0.30
MAX_W = 0.45
CAM_HEIGHT = 0.50
BALL_Z = 0.11
FIELD_X = 6.2
FIELD_Y = 4.0

# 14x9 m AdultSize 场地关键特征点（用于 corners 专项采图）
CORNER_LANDMARKS = [
    # T_cross（边线/中线/禁区/球门区 T 口）
    ('T_cross', 0.0, 4.5), ('T_cross', 0.0, -4.5),
    ('T_cross', 7.0, 3.0), ('T_cross', 7.0, -3.0),
    ('T_cross', -7.0, 3.0), ('T_cross', -7.0, -3.0),
    ('T_cross', 7.0, 2.0), ('T_cross', 7.0, -2.0),
    ('T_cross', -7.0, 2.0), ('T_cross', -7.0, -2.0),
    # X_cross（中圈与中线交点）
    ('X_cross', 0.0, 1.5), ('X_cross', 0.0, -1.5),
    # L_cross（禁区/球门区/场地四角）
    ('L_cross', 4.0, 3.0), ('L_cross', 4.0, -3.0),
    ('L_cross', -4.0, 3.0), ('L_cross', -4.0, -3.0),
    ('L_cross', 6.0, 2.0), ('L_cross', 6.0, -2.0),
    ('L_cross', -6.0, 2.0), ('L_cross', -6.0, -2.0),
    # Penalty_point
    ('Penalty_point', 4.9, 0.0), ('Penalty_point', -4.9, 0.0),
    # Goalpost（近景完整立柱）
    ('Goalpost', 7.0, 1.3), ('Goalpost', 7.0, -1.3),
    ('Goalpost', -7.0, 1.3), ('Goalpost', -7.0, -1.3),
]


def read_pose():
    with open(POSE, encoding='ascii') as f:
        bx, by, rx, ry, yaw = f.read().split()
    return float(bx), float(by), float(rx), float(ry), float(yaw)


def clamp(v, lo, hi):
    return max(lo, min(hi, v))


def set_ready(val: str):
    with open(READY, 'w') as f:
        f.write(val)


def choose_target(mode, bx, by):
    if mode == 'sky':
        return random.uniform(-4.5, 4.5), random.uniform(-3.0, 3.0), 'sky', (0.0, 0.0)
    if mode == 'empty':
        return random.uniform(-4.5, 4.5), random.uniform(-3.0, 3.0), 'empty', (0.0, 0.0)
    if mode == 'wall':
        side = random.choice(('top', 'bottom', 'left', 'right'))
        if side == 'top':
            return random.uniform(-5.5, 5.5), 3.9, 'wall', (random.uniform(-5.5, 5.5), 6.0)
        if side == 'bottom':
            return random.uniform(-5.5, 5.5), -3.9, 'wall', (random.uniform(-5.5, 5.5), -6.0)
        if side == 'left':
            return -6.0, random.uniform(1.8, 3.6) * random.choice((-1, 1)), 'wall', (-8.0, 0.0)
        return 6.0, random.uniform(1.8, 3.6) * random.choice((-1, 1)), 'wall', (8.0, 0.0)
    if mode == 'neg_mixed':
        sub = random.choices(('wall', 'empty', 'sky'), weights=(0.45, 0.40, 0.15))[0]
        return choose_target(sub, bx, by)
    if mode == 'feet_ball':
        ang = random.uniform(-math.pi, math.pi)
        rad = random.uniform(0.26, 0.65) if random.random() < 0.65 else random.uniform(0.65, 1.10)
        tx = clamp(bx + rad * math.cos(ang), -FIELD_X, FIELD_X)
        ty = clamp(by + rad * math.sin(ang), -FIELD_Y, FIELD_Y)
        return tx, ty, 'feet_ball', (bx, by)
    if mode == 'ball':
        ang = random.uniform(-math.pi, math.pi)
        rad = random.uniform(1.5, 4.5)
        tx = clamp(bx + rad * math.cos(ang), -FIELD_X, FIELD_X)
        ty = clamp(by + rad * math.sin(ang), -FIELD_Y, FIELD_Y)
        return tx, ty, 'ball', (bx, by)
    if mode == 'corners':
        lm_kind, lx, ly = random.choice(CORNER_LANDMARKS)
        if lm_kind == 'Goalpost':
            rad = random.uniform(1.4, 3.2)
        elif lm_kind == 'X_cross':
            rad = random.uniform(0.9, 2.6)
        else:
            rad = random.uniform(1.0, 2.8)
        for _ in range(20):
            ang = random.uniform(-math.pi, math.pi)
            tx = lx + rad * math.cos(ang)
            ty = ly + rad * math.sin(ang)
            if -FIELD_X <= tx <= FIELD_X and -FIELD_Y <= ty <= FIELD_Y:
                return tx, ty, f'corner:{lm_kind}', (lx, ly)
        return clamp(lx * 0.75, -FIELD_X, FIELD_X), clamp(ly * 0.75, -FIELD_Y, FIELD_Y), f'corner:{lm_kind}', (lx, ly)
    if mode == 'field':
        for _ in range(30):
            x = random.uniform(-FIELD_X, FIELD_X)
            y = random.uniform(-FIELD_Y, FIELD_Y)
            if math.hypot(x - bx, y - by) > 1.0:
                return x, y, 'field', (0.0, 0.0)
        return 0.0, 0.0, 'field', (0.0, 0.0)
    side = random.choice((-1, 1))
    return side * random.uniform(4.2, 5.8), random.uniform(-2.2, 2.2), 'goal', (side * 7.0, 0.0)


def build_scan_poses(kind: str, bx: float, by: float, rx: float, ry: float, aim_pt: tuple[float, float], n_poses: int):
    poses = []
    if kind == 'feet_ball':
        d_ball = math.hypot(bx - rx, by - ry)
        base_p = math.atan2(CAM_HEIGHT - BALL_Z, max(0.22, d_ball))
        for i in range(n_poses):
            # 覆盖正看脚下球、略低头将球压向底边、以及偏航扫视
            dp = random.uniform(-0.08, 0.22) if i > 0 else random.uniform(-0.04, 0.10)
            p = clamp(base_p + dp, 0.32, 0.83)
            y = random.uniform(-0.55, 0.55) if i > 0 else random.uniform(-0.20, 0.20)
            poses.append((p, y))
    elif kind == 'ball':
        d_ball = math.hypot(bx - rx, by - ry)
        base_p = math.atan2(CAM_HEIGHT - BALL_Z, max(0.8, d_ball))
        for _ in range(n_poses):
            p = clamp(base_p + random.uniform(-0.14, 0.14), -0.05, 0.75)
            y = random.uniform(-0.40, 0.40)
            poses.append((p, y))
    elif kind.startswith('corner:'):
        lm_kind = kind.split(':', 1)[1]
        d_lm = math.hypot(aim_pt[0] - rx, aim_pt[1] - ry)
        if lm_kind == 'Goalpost':
            for _ in range(n_poses):
                poses.append((random.uniform(-0.16, 0.22), random.uniform(-0.35, 0.35)))
        else:
            base_p = math.atan2(CAM_HEIGHT, max(0.5, d_lm))
            for _ in range(n_poses):
                p = clamp(base_p + random.uniform(-0.12, 0.16), 0.05, 0.78)
                y = random.uniform(-0.42, 0.42)
                poses.append((p, y))
    elif kind == 'wall':
        for _ in range(n_poses):
            poses.append((random.uniform(-0.26, 0.12), random.uniform(-0.55, 0.55)))
    elif kind == 'sky':
        for _ in range(n_poses):
            poses.append((random.uniform(-0.34, -0.18), random.uniform(-0.75, 0.75)))
    elif kind == 'empty':
        for _ in range(n_poses):
            poses.append((random.uniform(0.60, 0.83), random.uniform(-0.65, 0.65)))
    elif kind == 'goal':
        for _ in range(n_poses):
            poses.append((random.uniform(-0.14, 0.24), random.uniform(-0.40, 0.40)))
    else:  # field
        for _ in range(n_poses):
            poses.append((random.uniform(0.22, 0.72), random.uniform(-0.60, 0.60)))
    return poses


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--mode', choices=('ball', 'feet_ball', 'corners', 'field', 'goal',
                                       'sky', 'empty', 'wall', 'neg_mixed', 'mixed'),
                    default='mixed')
    ap.add_argument('--duration', type=float, default=600.0)
    ap.add_argument('--poses-per-stop', type=int, default=3)
    ap.add_argument('--settle-sec', type=float, default=1.0)
    ap.add_argument('--pulse-sec', type=float, default=0.5)
    ap.add_argument('--stop-file', default='/root/workspace/collect.stop')
    ap.add_argument('--seed', type=int, default=None)
    args = ap.parse_args()
    random.seed(args.seed)

    robot = BoosterRobot()
    robot.set_mode('walk')
    robot.set_head_angle(0.2, 0.0)
    set_ready('0')
    print(f'tour v3 start mode={args.mode} poses_per_stop={args.poses_per_stop}', flush=True)

    t0 = time.time()
    target = None
    kind = None
    aim_pt = (0.0, 0.0)
    phase = 'walk'
    phase_t0 = t0
    scan_poses = []
    scan_idx = 0
    scan_stage = 'settle'  # settle -> pulse
    last_log = 0.0

    while time.time() - t0 < args.duration and not os.path.exists(args.stop_file):
        try:
            bx, by, rx, ry, yaw = read_pose()
        except (OSError, ValueError):
            time.sleep(0.2)
            continue
        now = time.time()

        if phase == 'walk':
            set_ready('0')
            if target is None:
                mode = args.mode
                if mode == 'mixed':
                    mode = random.choices(
                        ('feet_ball', 'corners', 'ball', 'field'),
                        weights=(0.35, 0.30, 0.20, 0.15),
                    )[0]
                tx, ty, kind, aim_pt = choose_target(mode, bx, by)
                target = (tx, ty)
                phase_t0 = now
            dx, dy = target[0] - rx, target[1] - ry
            dist = math.hypot(dx, dy)
            d_ball = math.hypot(bx - rx, by - ry)

            # feet_ball 模式下如果已很近球，直接停步对准，避免把球踢飞
            if (kind == 'feet_ball' and d_ball < 0.32) or dist < 0.20 or now - phase_t0 > 18.0:
                robot.set_velocity(0.0, 0.0, 0.0)
                if kind == 'sky':
                    scan_poses = build_scan_poses(kind, bx, by, rx, ry, aim_pt, args.poses_per_stop)
                    scan_idx = 0
                    scan_stage = 'settle'
                    phase = 'scan'
                else:
                    phase = 'aim'
                phase_t0 = now
            else:
                heading = math.atan2(dy, dx)
                # 走向目标时避免迎面撞球
                if kind != 'feet_ball' and d_ball < 0.55:
                    ball_ang = math.atan2(by - ry, bx - rx)
                    diff = math.atan2(math.sin(heading - ball_ang), math.cos(heading - ball_ang))
                    if abs(diff) < 0.6:
                        heading += 0.8 if diff >= 0 else -0.8
                yaw_err = math.atan2(math.sin(heading - yaw), math.cos(heading - yaw))
                fx, fy = math.cos(yaw), math.sin(yaw)
                speed = 0.20 if (kind == 'feet_ball' and d_ball < 0.8) else MAX_V
                vx = speed * (dx * fx + dy * fy) / dist
                vy = speed * (dx * -math.sin(yaw) + dy * math.cos(yaw)) / dist
                robot.set_velocity(vx, vy, clamp(yaw_err, -MAX_W, MAX_W))

        elif phase == 'aim':
            set_ready('0')
            if kind in ('ball', 'feet_ball'):
                ax, ay = bx, by
                yaw_bias = random.uniform(-0.30, 0.30) if kind == 'feet_ball' else 0.0
            elif kind == 'field':
                ax, ay = 0.0, 0.0
                yaw_bias = random.uniform(-1.5, 1.5)
            elif kind == 'empty':
                # 朝向远离球的方向看空草地
                ax = rx + (rx - bx)
                ay = ry + (ry - by)
                yaw_bias = 0.0
            else:
                ax, ay = aim_pt
                yaw_bias = 0.0
            heading = math.atan2(ay - ry, ax - rx) + yaw_bias
            yaw_err = math.atan2(math.sin(heading - yaw), math.cos(heading - yaw))
            if abs(yaw_err) < 0.12 or now - phase_t0 > 6.0:
                robot.set_velocity(0.0, 0.0, 0.0)
                scan_poses = build_scan_poses(kind, bx, by, rx, ry, aim_pt, args.poses_per_stop)
                scan_idx = 0
                scan_stage = 'settle'
                phase = 'scan'
                phase_t0 = now
                p0, y0 = scan_poses[0]
                robot.set_head_angle(p0, y0)
            else:
                robot.set_velocity(0.0, 0.0, clamp(yaw_err, -MAX_W, MAX_W))

        else:  # scan: 离散姿态，每次稳定 settle_sec 后开 pulse_sec 窗口存 1 帧
            robot.set_velocity(0.0, 0.0, 0.0)
            elapsed = now - phase_t0
            if scan_stage == 'settle':
                set_ready('0')
                if elapsed >= args.settle_sec:
                    # empty 负样本要求球离机器人足够远，避免边缘截断球漏成假负样本
                    if kind == 'empty' and math.hypot(bx - rx, by - ry) < 2.2:
                        scan_idx += 1
                        if scan_idx >= len(scan_poses):
                            phase = 'walk'
                            target = None
                            robot.set_head_angle(0.2, 0.0)
                        else:
                            p_next, y_next = scan_poses[scan_idx]
                            robot.set_head_angle(p_next, y_next)
                            phase_t0 = now
                    else:
                        set_ready('1')
                        scan_stage = 'pulse'
                        phase_t0 = now
            else:  # pulse
                set_ready('1')
                if elapsed >= args.pulse_sec:
                    set_ready('0')
                    scan_idx += 1
                    if scan_idx >= len(scan_poses):
                        phase = 'walk'
                        target = None
                        robot.set_head_angle(0.2, 0.0)
                    else:
                        scan_stage = 'settle'
                        phase_t0 = now
                        p_next, y_next = scan_poses[scan_idx]
                        robot.set_head_angle(p_next, y_next)

        if now - last_log > 2.0:
            print(f'{phase}/{kind} ball=({bx:.2f},{by:.2f}) robot=({rx:.2f},{ry:.2f}) '
                  f'yaw={yaw:.2f} pose={scan_idx}/{len(scan_poses)}', flush=True)
            last_log = now
        time.sleep(0.05)

    set_ready('0')
    robot.set_velocity(0.0, 0.0, 0.0)
    print('tour v3 done', flush=True)


if __name__ == '__main__':
    main()
