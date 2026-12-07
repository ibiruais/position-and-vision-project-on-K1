#!/usr/bin/env python3
"""Bridge Booster Studio's RGB camera into POSIX shared memory for fw_salvador.

The host-side ``booster-camera-renderer`` publishes JPEG frames inside the
Studio container on ``/rgbd_camera/rgb/image_compressed``.  fw_salvador (built
with CAMERA_MODEL=studio_sim) reads raw BGRA frames from
``/HYWK_Sim_rgb_shm`` and waits on ``/HYWK_Sim_rgb_sem``.

Shared memory layout (see camera/studio_sim/studio_sim_camera.h):

    offset 0   struct ShmHeader {
                   uint64_t timestamp_sec;
                   uint64_t timestamp_nanosec;
                   uint32_t width;
                   uint32_t height;
                   uint32_t step;          # bytes per row of BGRA
                   uint32_t encoding_len;  # length of the encoding string
                   uint32_t depth_width;
                   uint32_t depth_height;
                   uint32_t depth_step;    # 0 when no fresh depth frame
                   uint32_t reserved;
               }                           # 48 bytes
    offset 48  encoding string ("bgra\\0"), encoding_len bytes
    ...        BGRA pixels, step * height bytes
    ...        depth pixels (uint16 millimetres), depth_step * depth_height bytes

Run inside the 67qsi-k1 container:

    source /opt/ros/humble/setup.bash
    python3 sim_bridge/hywk_cam_shm_bridge.py --fps-log 5
"""

from __future__ import annotations

import argparse
import ctypes
import ctypes.util
import os
import struct
import sys
import time

import numpy as np

try:
    import cv2
except ImportError:  # pragma: no cover - container has opencv-python
    cv2 = None

import rclpy
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CompressedImage, Image, JointState

SHM_NAME = "HYWK_Sim_rgb_shm"
SEM_NAME = "/HYWK_Sim_rgb_sem"
HEADER = struct.Struct("<QQIIIIIIII")
ENCODING = b"bgra\x00"
DEFAULT_WIDTH = 1280
DEFAULT_HEIGHT = 720


class PosixSem:
    """Tiny ctypes wrapper around sem_open/sem_post (no posix_ipc needed)."""

    def __init__(self, name: str, create: bool = True, initial: int = 0):
        libc_name = ctypes.util.find_library("c") or "libc.so.6"
        self._libc = ctypes.CDLL(libc_name, use_errno=True)
        self._libc.sem_open.restype = ctypes.c_void_p
        self._libc.sem_open.argtypes = [ctypes.c_char_p, ctypes.c_int, ctypes.c_uint,
                                        ctypes.c_uint]
        self._libc.sem_post.argtypes = [ctypes.c_void_p]
        self._libc.sem_post.restype = ctypes.c_int

        flags = os.O_CREAT if create else 0
        self._sem = self._libc.sem_open(name.encode(), flags, 0o666, initial)
        if self._sem in (None, ctypes.c_void_p(-1).value):
            err = ctypes.get_errno()
            raise OSError(err, f"sem_open({name}) failed: {os.strerror(err)}")

    def post(self) -> None:
        if self._libc.sem_post(ctypes.c_void_p(self._sem)) != 0:
            err = ctypes.get_errno()
            raise OSError(err, f"sem_post failed: {os.strerror(err)}")


class CameraShmBridge(Node):
    def __init__(self, args: argparse.Namespace):
        super().__init__("hywk_cam_shm_bridge")
        self.args = args
        self.width = args.width
        self.height = args.height
        self.step = self.width * 4
        # Depth (mono16 millimetres) travels in the same shared-memory frame
        # right after the BGRA pixels.
        self.depth_step = self.width * 2
        self.depth_size = self.depth_step * self.height
        self.header_len = HEADER.size + len(ENCODING)
        self.buffer_size = self.header_len + self.step * self.height + self.depth_size
        self.depth_data = None
        self.depth_valid = False
        self.depth_time = 0.0
        self.depth_stamp_ns = 0
        self.depth_sync_ns = int(args.depth_sync_ms * 1_000_000)
        self.jnt_stamp_ns = 0
        self.jnt_wall_ns = 0

        from multiprocessing import shared_memory

        self.shm = shared_memory.SharedMemory(name=SHM_NAME, create=True,
                                              size=self.buffer_size)
        self.sem = PosixSem(SEM_NAME, create=True, initial=0)

        # Host shared-memory name is /dev/shm/<name>; fw_salvador opens
        # /HYWK_Sim_rgb_shm, which is the very same object.
        self.get_logger().info(
            f"shm {SHM_NAME} ready: {self.width}x{self.height}, {self.buffer_size} bytes")

        qos = QoSProfile(depth=2,
                         reliability=ReliabilityPolicy.BEST_EFFORT,
                         history=HistoryPolicy.KEEP_LAST)
        self.sub_compressed = self.create_subscription(
            CompressedImage, args.image_topic, self.on_compressed, qos)
        if args.raw_topic:
            self.sub_raw = self.create_subscription(
                Image, args.raw_topic, self.on_raw, qos)
        self.sub_depth = self.create_subscription(
            Image, args.depth_topic, self.on_depth, qos)
        if args.joint_topic:
            self.sub_joint = self.create_subscription(
                JointState, args.joint_topic, self.on_joint, qos)

        self.frames = 0
        self.decode_acc = 0.0
        self.write_acc = 0.0
        self.last_log = time.monotonic()
        self.last_stamp = None
        self.info_logged = False

    # ------------------------------------------------------------------ input
    def on_compressed(self, msg: CompressedImage) -> None:
        if cv2 is None:
            self.get_logger().error("cv2 is not available")
            return
        t0 = time.monotonic()
        buf = np.frombuffer(bytes(msg.data), dtype=np.uint8)
        bgr = cv2.imdecode(buf, cv2.IMREAD_COLOR)
        self.decode_acc += time.monotonic() - t0
        if bgr is None:
            return
        self.publish(bgr, msg.header.stamp)

    def on_raw(self, msg: Image) -> None:
        if msg.width != self.width or msg.height != self.height:
            return
        raw = np.frombuffer(bytes(msg.data), dtype=np.uint8).reshape(msg.height, msg.step)
        if msg.encoding == "rgb8":
            raw = raw[:, :self.width * 3].reshape(self.height, self.width, 3)
            bgr = cv2.cvtColor(raw, cv2.COLOR_RGB2BGR)
        elif msg.encoding == "bgr8":
            bgr = raw[:, :self.width * 3].reshape(self.height, self.width, 3).copy()
        elif msg.encoding in ("bgra8", "rgba8"):
            four = raw[:, :self.width * 4].reshape(self.height, self.width, 4)
            bgr = cv2.cvtColor(four, cv2.COLOR_BGRA2BGR)
        else:
            return
        self.publish(bgr, msg.header.stamp)

    def on_joint(self, msg: JointState) -> None:
        self.jnt_stamp_ns = (int(msg.header.stamp.sec) * 1_000_000_000 +
                             int(msg.header.stamp.nanosec))
        self.jnt_wall_ns = time.time_ns()

    def on_depth(self, msg: Image) -> None:
        if msg.width != self.width or msg.height != self.height:
            return
        if msg.encoding not in ("16UC1", "mono16"):
            return
        if msg.step != self.depth_step:
            return
        self.depth_data = bytes(msg.data)
        self.depth_time = time.monotonic()
        self.depth_stamp_ns = (int(msg.header.stamp.sec) * 1_000_000_000 +
                               int(msg.header.stamp.nanosec))
        if not self.depth_valid:
            self.get_logger().info(
                f"depth stream: {msg.width}x{msg.height} {msg.encoding} step={msg.step}")
        self.depth_valid = True

    # ----------------------------------------------------------------- output
    def publish(self, bgr: np.ndarray, stamp) -> None:
        if bgr.shape[0] != self.height or bgr.shape[1] != self.width:
            bgr = cv2.resize(bgr, (self.width, self.height), interpolation=cv2.INTER_AREA)

        t0 = time.monotonic()
        bgra = cv2.cvtColor(bgr, cv2.COLOR_BGR2BGRA)

        # The renderer stamps frames with simulation time (seconds since the
        # sim started), while the firmware's robot_time uses epoch microseconds.
        # Mixing them makes the odometer history look hours old, so write the
        # wall clock at capture time instead (latency is one decode, ~5 ms).
        wall_ns = time.time_ns()
        rgb_stamp_ns = int(stamp.sec) * 1_000_000_000 + int(stamp.nanosec)
        # Reconstruct true wall-clock capture time using sim-time offset from
        # /simulation/joint_states (~2 ms transport) minus JPEG/websocket/decode lag.
        if self.jnt_stamp_ns > 0 and rgb_stamp_ns > 0:
            est_ns = self.jnt_wall_ns - (self.jnt_stamp_ns - rgb_stamp_ns)
            lag_ns = max(0, min(200_000_000, wall_ns - est_ns))
            capture_wall_ns = wall_ns - lag_ns
        else:
            capture_wall_ns = wall_ns - 45_000_000
        # Only attach depth if it arrived recently AND matches the RGB stamp
        # within depth_sync_ms; otherwise leave depth_step=0 so the firmware
        # uses its kinematic ground plane rather than pairing stale geometry.
        depth_fresh = (
            self.depth_valid
            and (time.monotonic() - self.depth_time) < 1.0
            and self.depth_stamp_ns > 0
            and rgb_stamp_ns > 0
            and abs(rgb_stamp_ns - self.depth_stamp_ns) <= self.depth_sync_ns
        )
        header = HEADER.pack(capture_wall_ns // 1_000_000_000,
                             capture_wall_ns % 1_000_000_000,
                             self.width, self.height, self.step, len(ENCODING),
                             self.width, self.height,
                             self.depth_step if depth_fresh else 0, 0)
        view = self.shm.buf
        view[0:HEADER.size] = header
        view[HEADER.size:HEADER.size + len(ENCODING)] = ENCODING
        np.frombuffer(view, dtype=np.uint8, count=self.step * self.height,
                      offset=self.header_len)[:] = bgra.reshape(-1)
        if depth_fresh:
            depth_off = self.header_len + self.step * self.height
            view[depth_off:depth_off + self.depth_size] = self.depth_data
        self.write_acc += time.monotonic() - t0

        self.sem.post()
        self.frames += 1
        self.last_stamp = (stamp.sec, stamp.nanosec)

        now = time.monotonic()
        if now - self.last_log >= self.args.log_every:
            dt = now - self.last_log
            fps = self.frames / dt if dt > 0 else 0.0
            self.get_logger().info(
                f"{fps:5.2f} fps | decode {self.decode_acc / max(self.frames, 1) * 1000:6.2f} ms"
                f" | write {self.write_acc / max(self.frames, 1) * 1000:6.2f} ms"
                f" | frames {self.frames}")
            self.frames = 0
            self.decode_acc = 0.0
            self.write_acc = 0.0
            self.last_log = now

    def destroy(self) -> None:
        self.shm.close()
        try:
            self.shm.unlink()
        except FileNotFoundError:
            pass


def parse_args(argv=None) -> argparse.Namespace:
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--width", type=int, default=DEFAULT_WIDTH)
    p.add_argument("--height", type=int, default=DEFAULT_HEIGHT)
    p.add_argument("--image-topic", default="/rgbd_camera/rgb/image_compressed")
    p.add_argument("--raw-topic", default="")
    p.add_argument("--depth-topic", default="/rgbd_camera/depth/image_raw")
    p.add_argument("--joint-topic", default="/simulation/joint_states")
    p.add_argument("--depth-sync-ms", type=float, default=80.0)
    p.add_argument("--log-every", type=float, default=5.0)
    return p.parse_args(argv)


def main(argv=None) -> int:
    args = parse_args(argv)
    rclpy.init(args=argv)
    node = CameraShmBridge(args)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy()
        node.destroy_node()
        rclpy.shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
