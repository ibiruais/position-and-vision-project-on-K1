#!/usr/bin/env python3
"""容器内：读 /root/workspace/teleop_cmd.txt，转成 set_velocity。宿主机网页写这个文件。"""
import time
from pathlib import Path

from boosteros.robots.booster import BoosterRobot

CMD = Path('/root/workspace/teleop_cmd.txt')


def main():
    robot = BoosterRobot()
    robot.set_mode('walk')
    last = 0.0
    while True:
        vx = vy = wz = 0.0
        try:
            parts = CMD.read_text().split()
            if len(parts) >= 4 and time.time() - float(parts[0]) < 0.6:
                vx, vy, wz = (float(x) for x in parts[1:4])
        except (OSError, ValueError):
            pass
        robot.set_velocity(vx, vy, wz)
        if time.time() - last > 2.0:
            print(f'cmd {vx:.2f} {vy:.2f} {wz:.2f}', flush=True)
            last = time.time()
        time.sleep(0.05)


if __name__ == '__main__':
    main()
