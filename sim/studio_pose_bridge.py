#!/usr/bin/env python3
"""Write the live Booster Studio K1 pose for the HTWK strategy debugger.

The file is five numbers: ball_x ball_y robot_x robot_y robot_yaw.
MuJoCo free-joint order in football_pitch_K1 is ball root, then robot1 root.
Yaw is about the vertical axis, in radians.
"""

import asyncio
import math
import os
import struct
import sys

import msgpack
import websockets


def yaw_from_wxyz(w, x, y, z):
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


async def main():
    out_path = sys.argv[1] if len(sys.argv) > 1 else "/root/workspace/hywk-studio-pose.txt"
    uri = sys.argv[2] if len(sys.argv) > 2 else "ws://127.0.0.1:8788"
    async with websockets.connect(uri, max_size=None) as ws:
        await ws.send("subscribe:physics_state")
        while True:
            msg = await ws.recv()
            if not isinstance(msg, (bytes, bytearray)) or len(msg) < 8:
                continue
            msg_type, payload_len = struct.unpack("!II", msg[:8])
            if msg_type != 1:
                continue
            state = msgpack.unpackb(msg[8 : 8 + payload_len], raw=False)
            qpos = state["qpos"]
            yaw = yaw_from_wxyz(qpos[10], qpos[11], qpos[12], qpos[13])
            text = f"{qpos[0]:.5f} {qpos[1]:.5f} {qpos[7]:.5f} {qpos[8]:.5f} {yaw:.5f}\n"
            tmp_path = f"{out_path}.tmp"
            with open(tmp_path, "w", encoding="ascii") as handle:
                handle.write(text)
            os.replace(tmp_path, out_path)


if __name__ == "__main__":
    asyncio.run(main())
