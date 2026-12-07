#!/usr/bin/env python3
"""Send the HTWK strategy walk target into the Booster Studio simulation.

Reads a target file written by robot_process 0 and the live pose file, then
calls the local simulator SDK. This process is meant to run inside the
virtual-robot container, where the SDK talks to booster-motion in sim mode.
"""

import math
import time

from boosteros.robots.booster import BoosterRobot

MAX_SPEED = 0.25
MAX_YAW_RATE = 0.4
STOP_DISTANCE = 0.4
# RobocupStrategy 使用 22 m x 14 m 场地，球门在 x=±11。
# Studio 的 football_pitch_K1 球门在 x=±7。只缩放策略输出的目标。
FIELD_SCALE = 7.0 / 11.0


def read_pose(path):
    with open(path, encoding="ascii") as handle:
        bx, by, rx, ry, yaw = handle.read().split()
    return float(bx), float(by), float(rx), float(ry), float(yaw)


def read_target(path):
    with open(path, encoding="ascii") as handle:
        text = handle.read().strip()
    if not text or text == "none":
        return None
    tx, ty, ta = text.split()
    tx = max(-6.3, min(6.3, float(tx) * FIELD_SCALE))
    ty = max(-4.5, min(4.5, float(ty) * FIELD_SCALE))
    return tx, ty, float(ta)


def robot_velocity(rx, ry, yaw, tx, ty):
    dx = tx - rx
    dy = ty - ry
    distance = math.hypot(dx, dy)
    if distance < STOP_DISTANCE:
        return 0.0, 0.0, 0.0, distance
    # World yaw: 0 faces +x. Convert the world direction into the robot frame.
    forward_x = math.cos(yaw)
    forward_y = math.sin(yaw)
    left_x = -math.sin(yaw)
    left_y = math.cos(yaw)
    vx = MAX_SPEED * (dx * forward_x + dy * forward_y) / distance
    vy = MAX_SPEED * (dx * left_x + dy * left_y) / distance
    heading = math.atan2(dy, dx)
    yaw_error = math.atan2(math.sin(heading - yaw), math.cos(heading - yaw))
    vyaw = max(-MAX_YAW_RATE, min(MAX_YAW_RATE, yaw_error))
    return vx, vy, vyaw, distance


def main():
    pose_path = "/root/workspace/hywk-studio-pose.txt"
    target_path = "/root/workspace/hywk-walk-target.txt"
    robot = BoosterRobot()
    mode = robot.get_mode()
    print("sim mode", mode, flush=True)
    if mode != "walk":
        robot.set_mode("walk")
        print("sim mode set to walk", flush=True)
    last_log = 0.0
    while True:
        try:
            _bx, _by, rx, ry, yaw = read_pose(pose_path)
            target = read_target(target_path)
        except (OSError, ValueError):
            time.sleep(0.1)
            continue
        if target is None:
            robot.set_velocity(0.0, 0.0, 0.0)
            time.sleep(0.1)
            continue
        vx, vy, vyaw, distance = robot_velocity(rx, ry, yaw, target[0], target[1])
        robot.set_velocity(vx, vy, vyaw)
        now = time.time()
        if now - last_log > 1.0:
            print(
                f"walk target=({target[0]:.2f},{target[1]:.2f}) "
                f"from=({rx:.2f},{ry:.2f}) dist={distance:.2f} "
                f"cmd=({vx:.2f},{vy:.2f},{vyaw:.2f})",
                flush=True,
            )
            last_log = now
        time.sleep(0.1)


if __name__ == "__main__":
    main()
