#!/usr/bin/env python3
from __future__ import annotations

import argparse
import json
import socket
import struct
import threading
import time
import zlib

import cv2
import numpy as np
import rclpy
from rclpy.executors import MultiThreadedExecutor
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
)
from sensor_msgs.msg import Image, PointCloud2
from sensor_msgs_py import point_cloud2


SENSOR_QOS = QoSProfile(
    history=HistoryPolicy.KEEP_LAST,
    depth=2,
    reliability=ReliabilityPolicy.BEST_EFFORT,
    durability=DurabilityPolicy.VOLATILE,
)


class RealSenseSender(Node):
    def __init__(self, args: argparse.Namespace):
        super().__init__("g1_realsense_media_sender")

        self.target = (args.target_ip, args.target_port)
        self.camera_period = 1.0 / max(args.camera_hz, 0.1)
        self.rgbd_period = 1.0 / max(args.rgbd_hz, 0.1)
        self.max_points = args.max_points
        self.jpeg_quality = args.jpeg_quality

        self.enabled = {"camera": False, "rgbd": False}
        self.enabled_lock = threading.Lock()

        self.media_sock: socket.socket | None = None
        self.media_lock = threading.Lock()

        self.last_camera_send = 0.0
        self.last_rgbd_send = 0.0

        self.camera_rx = 0
        self.camera_tx = 0
        self.rgbd_rx = 0
        self.rgbd_tx = 0
        self.last_status = time.monotonic()

        self.callback_group = ReentrantCallbackGroup()

        self.camera_sub = self.create_subscription(
            Image,
            args.camera_topic,
            self.on_camera,
            SENSOR_QOS,
            callback_group=self.callback_group,
        )

        self.rgbd_sub = self.create_subscription(
            PointCloud2,
            args.rgbd_topic,
            self.on_rgbd,
            SENSOR_QOS,
            callback_group=self.callback_group,
        )

        self.status_timer = self.create_timer(
            1.0,
            self.print_status,
            callback_group=self.callback_group,
        )

        threading.Thread(
            target=self.control_loop,
            args=(args.control_ip, args.control_port),
            daemon=True,
        ).start()

        print(f"[realsense] camera topic: {args.camera_topic}", flush=True)
        print(f"[realsense] RGB-D topic:  {args.rgbd_topic}", flush=True)
        print(
            f"[realsense] media TCP:    "
            f"{args.target_ip}:{args.target_port}",
            flush=True,
        )
        print(
            f"[realsense] control UDP:  "
            f"{args.control_ip}:{args.control_port}",
            flush=True,
        )
        print(
            "[realsense] QoS: BEST_EFFORT / VOLATILE / depth=2",
            flush=True,
        )
        print(
            "[realsense] initial state: camera=OFF rgbd=OFF",
            flush=True,
        )

    def is_enabled(self, name: str) -> bool:
        with self.enabled_lock:
            return self.enabled[name]

    def state(self) -> dict:
        with self.enabled_lock:
            return dict(self.enabled)

    def set_streams(self, streams: dict) -> None:
        with self.enabled_lock:
            for name in ("camera", "rgbd"):
                if name not in streams:
                    continue

                new_state = bool(streams[name])
                if self.enabled[name] != new_state:
                    self.enabled[name] = new_state
                    print(
                        f"[realsense] {name} "
                        f"{'ON' if new_state else 'OFF'}",
                        flush=True,
                    )

            any_enabled = any(self.enabled.values())

        if not any_enabled:
            self.close_media()

    def control_loop(self, ip: str, port: int) -> None:
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        sock.bind((ip, port))
        sock.settimeout(0.5)

        print(
            f"[control] listening on {ip}:{port}",
            flush=True,
        )

        while rclpy.ok():
            try:
                raw, address = sock.recvfrom(4096)
            except socket.timeout:
                continue
            except OSError as exc:
                if rclpy.ok():
                    print(f"[control] socket error: {exc}", flush=True)
                continue

            try:
                message = json.loads(raw.decode("utf-8"))
                if message.get("schema") != "g1_stream_control_v1":
                    continue

                self.set_streams(message.get("streams", {}))

                reply = {
                    "schema": "g1_stream_control_ack_v1",
                    "streams": self.state(),
                    "time_unix": time.time(),
                }
                sock.sendto(
                    json.dumps(reply).encode("utf-8"),
                    address,
                )
            except Exception as exc:
                print(
                    f"[control] {type(exc).__name__}: {exc}",
                    flush=True,
                )

    def close_media(self) -> None:
        with self.media_lock:
            if self.media_sock is None:
                return

            try:
                self.media_sock.close()
            except OSError:
                pass
            self.media_sock = None
            print("[realsense] media connection closed", flush=True)

    def connect_media(self) -> bool:
        with self.media_lock:
            if self.media_sock is not None:
                return True

            try:
                sock = socket.create_connection(
                    self.target,
                    timeout=3.0,
                )
                sock.setsockopt(
                    socket.IPPROTO_TCP,
                    socket.TCP_NODELAY,
                    1,
                )
                self.media_sock = sock
                print(
                    f"[realsense] connected to "
                    f"{self.target[0]}:{self.target[1]}",
                    flush=True,
                )
                return True
            except OSError as exc:
                print(
                    f"[realsense] connect failed: {exc}",
                    flush=True,
                )
                self.media_sock = None
                return False

    def send_packet(self, header: dict, payload: bytes) -> bool:
        if not self.connect_media():
            return False

        header_bytes = json.dumps(
            header,
            separators=(",", ":"),
        ).encode("utf-8")

        packet = (
            struct.pack("!I", len(header_bytes))
            + header_bytes
            + struct.pack("!I", len(payload))
            + payload
        )

        with self.media_lock:
            try:
                assert self.media_sock is not None
                self.media_sock.sendall(packet)
                return True
            except (OSError, AssertionError) as exc:
                print(
                    f"[realsense] send failed: {exc}",
                    flush=True,
                )
                if self.media_sock is not None:
                    try:
                        self.media_sock.close()
                    except OSError:
                        pass
                self.media_sock = None
                return False

    def on_camera(self, msg: Image) -> None:
        self.camera_rx += 1

        if not self.is_enabled("camera"):
            return

        now = time.monotonic()
        if now - self.last_camera_send < self.camera_period:
            return
        self.last_camera_send = now

        try:
            raw = np.frombuffer(msg.data, dtype=np.uint8)
            encoding = msg.encoding.lower()

            if encoding in ("rgb8", "bgr8"):
                image = raw.reshape(msg.height, msg.step)
                image = image[:, : msg.width * 3]
                image = image.reshape(msg.height, msg.width, 3)

                if encoding == "rgb8":
                    image = cv2.cvtColor(
                        image,
                        cv2.COLOR_RGB2BGR,
                    )

            elif encoding == "mono8":
                image = raw.reshape(msg.height, msg.step)
                image = image[:, : msg.width]

            else:
                raise ValueError(
                    f"unsupported encoding: {msg.encoding}"
                )

            ok, jpeg = cv2.imencode(
                ".jpg",
                image,
                [
                    int(cv2.IMWRITE_JPEG_QUALITY),
                    self.jpeg_quality,
                ],
            )
            if not ok:
                raise RuntimeError("JPEG encoding failed")

            sent = self.send_packet(
                {
                    "schema": "g1_media_v1",
                    "kind": "camera",
                    "source": "rgb",
                    "encoding": "jpeg",
                    "width": int(msg.width),
                    "height": int(msg.height),
                    "frame_id": msg.header.frame_id,
                    "time_unix": time.time(),
                },
                jpeg.tobytes(),
            )

            if sent:
                self.camera_tx += 1

        except Exception as exc:
            print(
                f"[camera] {type(exc).__name__}: {exc}",
                flush=True,
            )

    def on_rgbd(self, msg: PointCloud2) -> None:
        self.rgbd_rx += 1

        if not self.is_enabled("rgbd"):
            return

        now = time.monotonic()
        if now - self.last_rgbd_send < self.rgbd_period:
            return
        self.last_rgbd_send = now

        try:
            # Prefer the vectorized NumPy reader available in sensor_msgs_py.
            # It avoids constructing hundreds of thousands of Python tuples.
            if hasattr(point_cloud2, "read_points_numpy"):
                xyz = point_cloud2.read_points_numpy(
                    msg,
                    field_names=("x", "y", "z"),
                    skip_nans=True,
                )
                xyz = np.asarray(xyz, dtype=np.float32).reshape(-1, 3)
            else:
                # Fallback: sample indices directly from the binary PointCloud2
                # layout without materializing the complete cloud as Python objects.
                fields = {field.name: field for field in msg.fields}
                required = ("x", "y", "z")
                if not all(name in fields for name in required):
                    raise ValueError("PointCloud2 does not contain x/y/z fields")

                if any(fields[name].datatype != 7 for name in required):
                    raise ValueError("x/y/z fields must use FLOAT32")

                total_points = int(msg.width) * int(msg.height)
                if total_points <= 0:
                    return

                sample_count = min(self.max_points, total_points)
                indices = np.linspace(
                    0,
                    total_points - 1,
                    sample_count,
                    dtype=np.int64,
                )

                raw = np.frombuffer(msg.data, dtype=np.uint8)
                base = indices * int(msg.point_step)

                xyz = np.empty((sample_count, 3), dtype=np.float32)
                byte_order = ">" if msg.is_bigendian else "<"

                for column, name in enumerate(required):
                    offset = int(fields[name].offset)
                    values = np.ndarray(
                        shape=(sample_count,),
                        dtype=np.dtype(byte_order + "f4"),
                        buffer=raw,
                        offset=offset,
                        strides=(int(msg.point_step),),
                    )
                    xyz[:, column] = values[indices]

                finite = np.isfinite(xyz).all(axis=1)
                xyz = xyz[finite]

            if xyz.size == 0:
                return

            step = max(1, len(xyz) // self.max_points)
            xyz = np.ascontiguousarray(
                xyz[::step][: self.max_points],
                dtype=np.float32,
            )

            payload = zlib.compress(
                xyz.tobytes(),
                level=1,
            )

            sent = self.send_packet(
                {
                    "schema": "g1_media_v1",
                    "kind": "pointcloud",
                    "source": "rgbd",
                    "encoding": "xyz_f32_zlib",
                    "count": int(len(xyz)),
                    "frame_id": msg.header.frame_id,
                    "time_unix": time.time(),
                },
                payload,
            )

            if sent:
                self.rgbd_tx += 1

        except Exception as exc:
            print(
                f"[rgbd] {type(exc).__name__}: {exc}",
                flush=True,
            )

    def print_status(self) -> None:
        state = self.state()
        print(
            "[realsense] "
            f"camera={'ON' if state['camera'] else 'OFF'} "
            f"rx={self.camera_rx} tx={self.camera_tx} | "
            f"rgbd={'ON' if state['rgbd'] else 'OFF'} "
            f"rx={self.rgbd_rx} tx={self.rgbd_tx}",
            flush=True,
        )


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--target-ip", required=True)
    parser.add_argument("--target-port", type=int, default=5006)
    parser.add_argument("--control-ip", default="0.0.0.0")
    parser.add_argument("--control-port", type=int, default=5008)
    parser.add_argument(
        "--camera-topic",
        default="/camera/camera/color/image_raw",
    )
    parser.add_argument(
        "--rgbd-topic",
        default="/camera/camera/depth/color/points",
    )
    parser.add_argument("--camera-hz", type=float, default=8.0)
    parser.add_argument("--rgbd-hz", type=float, default=3.0)
    parser.add_argument("--max-points", type=int, default=12000)
    parser.add_argument("--jpeg-quality", type=int, default=75)
    args = parser.parse_args()

    rclpy.init()
    node = RealSenseSender(args)

    executor = MultiThreadedExecutor(num_threads=3)
    executor.add_node(node)

    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        executor.shutdown()
        node.close_media()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()

