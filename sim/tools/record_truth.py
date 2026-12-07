#!/usr/bin/env python3
"""Record MuJoCo ground truth for the closed-loop acceptance (docs/07 P6).

Subscribes to Booster Studio's physics websocket (same protocol as
hywk_studio_pose_bridge.py) and writes one JSON object per message:

    {"t_us": <wall clock, epoch us>, "robot": [x, y], "ball": [x, y]}

MuJoCo free-joint order in football_pitch_K1: ball root at qpos[0..1],
robot1 root at qpos[7..8].  The coordinates are the same frame as
/soccer/sim/localization/robot_pose (verified to agree within a few cm).

Run inside 67qsi-k1:

    /usr/local/booster_robot/booster_robocup_sim/.venv/bin/python \
        sim/tools/record_truth.py --out /root/workspace/hywk/logs/truth.jsonl
"""

from __future__ import annotations

import argparse
import asyncio
import json
import struct
import sys
import time

import msgpack
import websockets


async def record(uri: str, out_path: str) -> None:
    with open(out_path, "a", encoding="utf-8") as out:
        async with websockets.connect(uri, max_size=None) as ws:
            await ws.send("subscribe:physics_state")
            while True:
                msg = await ws.recv()
                if not isinstance(msg, (bytes, bytearray)) or len(msg) < 8:
                    continue
                msg_type, payload_len = struct.unpack("!II", msg[:8])
                if msg_type != 1:
                    continue
                state = msgpack.unpackb(msg[8:8 + payload_len], raw=False)
                qpos = state["qpos"]
                record_ts = time.time_ns() // 1000
                out.write(json.dumps({
                    "t_us": record_ts,
                    "robot": [round(float(qpos[7]), 4), round(float(qpos[8]), 4)],
                    "ball": [round(float(qpos[0]), 4), round(float(qpos[1]), 4)],
                }) + "\n")
                out.flush()


def main(argv=None) -> int:
    p = argparse.ArgumentParser()
    p.add_argument("--out", default="/root/workspace/hywk/logs/truth.jsonl")
    p.add_argument("--uri", default="ws://127.0.0.1:8788")
    args = p.parse_args(argv)
    try:
        asyncio.run(record(args.uri, args.out))
    except KeyboardInterrupt:
        pass
    return 0


if __name__ == "__main__":
    sys.exit(main())
