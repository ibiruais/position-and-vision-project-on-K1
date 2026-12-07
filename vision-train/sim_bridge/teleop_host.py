#!/usr/bin/env python3
"""宿主机键盘遥控：写 teleop_cmd.txt，容器里的 teleop_file.py 负责发速度。

用法（在 Booster Studio 的集成终端里）:
  python3 /home/ibiruai/HYWK-K1-冠军代码/vision-train/sim_bridge/teleop_host.py
按键: W/S 前后, A/D 左右, Q/E 转向, 空格停, X 退出。
"""
import select
import sys
import termios
import time
import tty
from pathlib import Path

CMD = Path('/home/ibiruai/.VirtualRobots/67qsi/workspace/teleop_cmd.txt')
MAP = {
    'w': (0.25, 0, 0),
    's': (-0.25, 0, 0),
    'a': (0, 0.2, 0),
    'd': (0, -0.2, 0),
    'q': (0, 0, 0.4),
    'e': (0, 0, -0.4),
    ' ': (0, 0, 0),
}


def write(vx=0.0, vy=0.0, wz=0.0):
    CMD.write_text(f'{time.time():.3f} {vx} {vy} {wz}\n')


def main():
    fd = sys.stdin.fileno()
    old = termios.tcgetattr(fd)
    print('W/S 前后  A/D 左右  Q/E 转向  空格停  X 退出', flush=True)
    last_key = 0.0
    try:
        tty.setcbreak(fd)
        write()
        while True:
            r, _, _ = select.select([sys.stdin], [], [], 0.05)
            now = time.time()
            if r:
                key = sys.stdin.read(1).lower()
                if key == 'x':
                    break
                if key in MAP:
                    write(*MAP[key])
                    last_key = now
            elif now - last_key > 0.25:
                write()
                last_key = now
    finally:
        write()
        termios.tcsetattr(fd, termios.TCSADRAIN, old)
        print('stop', flush=True)


if __name__ == '__main__':
    main()
