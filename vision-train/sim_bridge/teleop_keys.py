#!/usr/bin/env python3
"""容器内键盘遥控：W/S 前后，A/D 左右，Q/E 转向，空格停，X 退出。

用法（宿主机）:
  docker exec -it 67qsi-k1 bash -lc 'source /opt/ros/humble/setup.bash && \
    source /opt/booster/BoosterRos2/install/setup.bash && \
    export PYTHONPATH=/opt/booster/python3/site-packages:$PYTHONPATH && \
    python3 /root/workspace/teleop_keys.py'
"""
import select
import sys
import termios
import tty

from boosteros.robots.booster import BoosterRobot

V = 0.25
W = 0.4


def main():
    robot = BoosterRobot()
    robot.set_mode('walk')
    robot.set_velocity(0, 0, 0)
    fd = sys.stdin.fileno()
    old = termios.tcgetattr(fd)
    print('W/S 前后  A/D 左右  Q/E 转向  空格停  X 退出', flush=True)
    try:
        tty.setcbreak(fd)
        while True:
            r, _, _ = select.select([sys.stdin], [], [], 0.1)
            if not r:
                continue
            key = sys.stdin.read(1).lower()
            if key == 'x':
                break
            if key == 'w':
                robot.set_velocity(V, 0, 0)
            elif key == 's':
                robot.set_velocity(-V, 0, 0)
            elif key == 'a':
                robot.set_velocity(0, V, 0)
            elif key == 'd':
                robot.set_velocity(0, -V, 0)
            elif key == 'q':
                robot.set_velocity(0, 0, W)
            elif key == 'e':
                robot.set_velocity(0, 0, -W)
            elif key == ' ':
                robot.set_velocity(0, 0, 0)
    finally:
        robot.set_velocity(0, 0, 0)
        termios.tcsetattr(fd, termios.TCSADRAIN, old)
        print('stop', flush=True)


if __name__ == '__main__':
    main()
