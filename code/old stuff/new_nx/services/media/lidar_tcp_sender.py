#!/usr/bin/env python3
"""On-demand ROS 2 LiDAR point-cloud sender for Unitree G1.

The process subscribes to PointCloud2 continuously, but it converts, compresses
and sends frames only while the web server has enabled the "lidar" stream.

Control protocol:
  UDP JSON on --control-port
  {"schema":"g1_stream_control_v1","streams":{"lidar":true}}

Media protocol:
  length-prefixed TCP packets compatible with g1_udp_web_server_v4.py
"""

from __future__ import annotations

import argparse
import json
import socket
import struct
import threading
import time
import zlib

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2


class LidarSender(Node):
    def __init__(
        self,
        target_ip: str,
        target_port: int,
        topic: str,
        hz: float,
        max_points: int,
        control_ip: str,
        control_port: int,
    ):
        super().__init__("g1_lidar_tcp_sender")

        self.target = (target_ip, target_port)
        self.period = 1.0 / max(hz, 0.1)
        self.max_points = max_points
        self.last_send = 0.0
        self.media_sock: socket.socket | None = None

        self.enabled = False
        self.enabled_lock = threading.Lock()

        self.received_frames = 0
        self.sent_frames = 0
        self.last_report = time.monotonic()

        self.sub = self.create_subscription(
            PointCloud2,
            topic,
            self.callback,
            qos_profile_sensor_data,
        )

        self.control_thread = threading.Thread(
            target=self.control_loop,
            args=(control_ip, control_port),
            daemon=True,
        )
        self.control_thread.start()

        print(f"[lidar] topic:       {topic}")
        print(f"[lidar] media:       {target_ip}:{target_port} TCP")
        print(f"[lidar] control:     {control_ip}:{control_port} UDP")
        print(f"[lidar] rate limit:  {hz:.1f} Hz")
        print(f"[lidar] max points:  {max_points}")
        print("[lidar] initial state: OFF")

    def is_enabled(self) -> bool:
        with self.enabled_lock:
            return self.enabled

    def set_enabled(self, enabled: bool) -> None:
        with self.enabled_lock:
            changed = self.enabled != enabled
            self.enabled = enabled

        if changed:
            print(f"\n[lidar] stream {'ON' if enabled else 'OFF'}")

        if not enabled and self.media_sock is not None:
            # Closing the media connection is optional, but makes the OFF state
            # explicit and frees resources on both machines.
            try:
                self.media_sock.close()
            except OSError:
                pass
            self.media_sock = None

    def control_loop(self, ip: str, port: int) -> None:
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        sock.bind((ip, port))
        print(f"[control] listening on {ip}:{port}")

        while rclpy.ok():
            try:
                raw, address = sock.recvfrom(4096)
                message = json.loads(raw.decode("utf-8"))

                if message.get("schema") != "g1_stream_control_v1":
                    continue

                streams = message.get("streams", {})
                if "lidar" in streams:
                    self.set_enabled(bool(streams["lidar"]))

                reply = {
                    "schema": "g1_stream_control_ack_v1",
                    "streams": {"lidar": self.is_enabled()},
                    "time_unix": time.time(),
                }
                sock.sendto(
                    json.dumps(reply, separators=(",", ":")).encode("utf-8"),
                    address,
                )
            except (UnicodeDecodeError, json.JSONDecodeError) as exc:
                print(f"[control] invalid packet: {exc}")
            except OSError as exc:
                if rclpy.ok():
                    print(f"[control] socket error: {exc}")
                    time.sleep(0.5)

    def connect_media(self) -> bool:
        if self.media_sock is not None:
            return True

        try:
            sock = socket.create_connection(self.target, timeout=3.0)
            sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            self.media_sock = sock
            print(f"\n[lidar] connected to media server {self.target[0]}:{self.target[1]}")
            return True
        except OSError as exc:
            print(f"\n[lidar] connection failed: {exc}")
            self.media_sock = None
            return False

    def send_packet(self, header: dict, payload: bytes) -> None:
        if not self.is_enabled():
            return

        if not self.connect_media():
            return

        header_data = json.dumps(header, separators=(",", ":")).encode("utf-8")
        packet = (
            struct.pack("!I", len(header_data))
            + header_data
            + struct.pack("!I", len(payload))
            + payload
        )

        try:
            self.media_sock.sendall(packet)
            self.sent_frames += 1
        except OSError as exc:
            print(f"\n[lidar] send failed: {exc}")
            try:
                self.media_sock.close()
            except OSError:
                pass
            self.media_sock = None

    def callback(self, msg: PointCloud2) -> None:
        self.received_frames += 1

        # Critical early exit: while disabled, no conversion, allocation,
        # sampling, compression or network transmission is performed.
        if not self.is_enabled():
            self.report_status()
            return

        now = time.monotonic()
        if now - self.last_send < self.period:
            self.report_status()
            return
        self.last_send = now

        try:
            raw_points = point_cloud2.read_points(
                msg,
                field_names=("x", "y", "z"),
                skip_nans=True,
            )

            points = np.asarray(list(raw_points))
            if points.size == 0:
                return

            if points.dtype.names:
                xyz = np.column_stack(
                    (points["x"], points["y"], points["z"])
                ).astype(np.float32, copy=False)
            else:
                xyz = np.asarray(points, dtype=np.float32).reshape(-1, 3)

            step = max(1, len(xyz) // self.max_points)
            xyz = np.ascontiguousarray(xyz[::step][: self.max_points], dtype=np.float32)

            payload = zlib.compress(xyz.tobytes(), level=1)
            header = {
                "schema": "g1_media_v1",
                "kind": "pointcloud",
                "source": "lidar",
                "encoding": "xyz_f32_zlib",
                "count": int(len(xyz)),
                "frame_id": msg.header.frame_id,
                "time_unix": time.time(),
            }

            self.send_packet(header, payload)
            self.report_status(
                extra=f"points={len(xyz)} payload={len(payload) / 1024:.1f}KiB"
            )

        except Exception as exc:
            print(f"\n[lidar] pointcloud error: {type(exc).__name__}: {exc}")

    def report_status(self, extra: str = "") -> None:
        now = time.monotonic()
        if now - self.last_report < 1.0:
            return

        state = "ON" if self.is_enabled() else "OFF"
        suffix = f" {extra}" if extra else ""
        print(
            f"\r[lidar] {state} received={self.received_frames} "
            f"sent={self.sent_frames}{suffix}      ",
            end="",
            flush=True,
        )
        self.last_report = now


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--target-ip", required=True)
    parser.add_argument("--target-port", type=int, default=5006)
    parser.add_argument("--topic", default="/utlidar/cloud_livox_mid360")
    parser.add_argument("--hz", type=float, default=3.0)
    parser.add_argument("--max-points", type=int, default=12000)
    parser.add_argument("--control-ip", default="0.0.0.0")
    parser.add_argument("--control-port", type=int, default=5007)
    args = parser.parse_args()

    rclpy.init()
    node = LidarSender(
        target_ip=args.target_ip,
        target_port=args.target_port,
        topic=args.topic,
        hz=args.hz,
        max_points=args.max_points,
        control_ip=args.control_ip,
        control_port=args.control_port,
    )

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        print()
    finally:
        if node.media_sock is not None:
            try:
                node.media_sock.close()
            except OSError:
                pass
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
