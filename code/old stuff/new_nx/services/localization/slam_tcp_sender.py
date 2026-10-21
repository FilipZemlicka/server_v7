#!/usr/bin/env python3
"""Send ROS 2 SLAM/localization data from Unitree G1 NX to a PC over TCP.

Subscribed message types:
  * nav_msgs/msg/Odometry
  * nav_msgs/msg/OccupancyGrid
  * optional sensor_msgs/msg/PointCloud2

TCP framing:
  uint32 big-endian JSON header length
  JSON header bytes
  uint32 big-endian payload length
  binary payload bytes
"""

from __future__ import annotations

import argparse
import json
import math
import queue
import socket
import struct
import threading
import time
import zlib
from typing import Any

import numpy as np
import rclpy
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
)
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2


ODOM_QOS = QoSProfile(
    history=HistoryPolicy.KEEP_LAST,
    depth=1,
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.VOLATILE,
)

MAP_QOS = QoSProfile(
    history=HistoryPolicy.KEEP_LAST,
    depth=1,
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.VOLATILE,
)

POINTS_QOS = QoSProfile(
    history=HistoryPolicy.KEEP_LAST,
    depth=1,
    reliability=ReliabilityPolicy.BEST_EFFORT,
    durability=DurabilityPolicy.VOLATILE,
)


def ros_time_to_float(stamp: Any) -> float:
    return float(stamp.sec) + float(stamp.nanosec) * 1e-9


def finite_float(value: Any) -> float | None:
    try:
        result = float(value)
    except (TypeError, ValueError):
        return None
    return result if math.isfinite(result) else None


class SlamTcpSender(Node):
    def __init__(self, args: argparse.Namespace):
        super().__init__("g1_slam_tcp_sender")

        self.target = (args.target_ip, args.target_port)
        self.reconnect_delay = max(0.1, args.reconnect_delay)
        self.compression_level = min(9, max(0, args.compression_level))
        self.max_points = max(100, args.max_points)

        self.odom_period = 1.0 / max(args.odom_hz, 0.1)
        self.map_period = 1.0 / max(args.map_hz, 0.01)
        self.points_period = 1.0 / max(args.points_hz, 0.1)

        self.last_odom_enqueue = 0.0
        self.last_map_enqueue = 0.0
        self.last_points_enqueue = 0.0

        self.queue: queue.Queue[tuple[dict[str, Any], bytes]] = queue.Queue(
            maxsize=max(2, args.queue_size)
        )
        self.stop_event = threading.Event()
        self.network_thread = threading.Thread(
            target=self._network_loop,
            name="slam-network",
            daemon=True,
        )

        self.rx_counts = {"odom": 0, "map": 0, "points": 0}
        self.tx_counts = {"odom": 0, "map": 0, "points": 0}
        self.drop_counts = {"odom": 0, "map": 0, "points": 0}
        self.connected = False

        self.odom_sub = self.create_subscription(
            Odometry,
            args.odom_topic,
            self.on_odometry,
            ODOM_QOS,
        )

        self.map_sub = None
        if args.map_topic:
            map_qos = MAP_QOS
            if args.map_transient_local:
                map_qos = QoSProfile(
                    history=HistoryPolicy.KEEP_LAST,
                    depth=1,
                    reliability=ReliabilityPolicy.RELIABLE,
                    durability=DurabilityPolicy.TRANSIENT_LOCAL,
                )
            self.map_sub = self.create_subscription(
                OccupancyGrid,
                args.map_topic,
                self.on_occupancy_grid,
                map_qos,
            )

        self.points_sub = None
        if args.points_topic:
            self.points_sub = self.create_subscription(
                PointCloud2,
                args.points_topic,
                self.on_points,
                POINTS_QOS,
            )

        self.status_timer = self.create_timer(1.0, self.report_status)
        self.network_thread.start()

        print(f"[slam] TCP target:   {args.target_ip}:{args.target_port}", flush=True)
        print(f"[slam] odom topic:   {args.odom_topic} @ {args.odom_hz:.1f} Hz", flush=True)
        print(f"[slam] map topic:    {args.map_topic or 'DISABLED'} @ {args.map_hz:.2f} Hz", flush=True)
        print(f"[slam] points topic: {args.points_topic or 'DISABLED'} @ {args.points_hz:.1f} Hz", flush=True)

    def destroy_node(self) -> bool:
        self.stop_event.set()
        self.network_thread.join(timeout=2.0)
        return super().destroy_node()

    def _enqueue(self, source: str, header: dict[str, Any], payload: bytes = b"") -> None:
        item = (header, payload)
        try:
            self.queue.put_nowait(item)
            return
        except queue.Full:
            pass

        try:
            self.queue.get_nowait()
        except queue.Empty:
            pass

        try:
            self.queue.put_nowait(item)
        except queue.Full:
            pass
        self.drop_counts[source] += 1

    def on_odometry(self, msg: Odometry) -> None:
        self.rx_counts["odom"] += 1
        now = time.monotonic()
        if now - self.last_odom_enqueue < self.odom_period:
            return
        self.last_odom_enqueue = now

        pose = msg.pose.pose
        twist = msg.twist.twist
        header = {
            "schema": "g1_slam_odom_v1",
            "kind": "odometry",
            "source": "slam_relocation",
            "encoding": "json",
            "frame_id": msg.header.frame_id,
            "child_frame_id": msg.child_frame_id,
            "ros_time": ros_time_to_float(msg.header.stamp),
            "time_unix": time.time(),
            "pose": {
                "position": [
                    finite_float(pose.position.x),
                    finite_float(pose.position.y),
                    finite_float(pose.position.z),
                ],
                "orientation_xyzw": [
                    finite_float(pose.orientation.x),
                    finite_float(pose.orientation.y),
                    finite_float(pose.orientation.z),
                    finite_float(pose.orientation.w),
                ],
                "covariance": [finite_float(v) for v in msg.pose.covariance],
            },
            "twist": {
                "linear": [
                    finite_float(twist.linear.x),
                    finite_float(twist.linear.y),
                    finite_float(twist.linear.z),
                ],
                "angular": [
                    finite_float(twist.angular.x),
                    finite_float(twist.angular.y),
                    finite_float(twist.angular.z),
                ],
                "covariance": [finite_float(v) for v in msg.twist.covariance],
            },
        }
        self._enqueue("odom", header)

    def on_occupancy_grid(self, msg: OccupancyGrid) -> None:
        self.rx_counts["map"] += 1
        now = time.monotonic()
        if now - self.last_map_enqueue < self.map_period:
            return
        self.last_map_enqueue = now

        grid = np.asarray(msg.data, dtype=np.int8)
        raw = grid.tobytes()
        payload = zlib.compress(raw, level=self.compression_level)
        origin = msg.info.origin

        header = {
            "schema": "g1_slam_occupancy_grid_v1",
            "kind": "occupancy_grid",
            "source": "slam",
            "encoding": "int8_zlib",
            "frame_id": msg.header.frame_id,
            "ros_time": ros_time_to_float(msg.header.stamp),
            "map_load_time": ros_time_to_float(msg.info.map_load_time),
            "time_unix": time.time(),
            "width": int(msg.info.width),
            "height": int(msg.info.height),
            "resolution_m": float(msg.info.resolution),
            "origin": {
                "position": [
                    float(origin.position.x),
                    float(origin.position.y),
                    float(origin.position.z),
                ],
                "orientation_xyzw": [
                    float(origin.orientation.x),
                    float(origin.orientation.y),
                    float(origin.orientation.z),
                    float(origin.orientation.w),
                ],
            },
            "cell_count": int(grid.size),
            "uncompressed_bytes": len(raw),
        }
        self._enqueue("map", header, payload)

    def on_points(self, msg: PointCloud2) -> None:
        self.rx_counts["points"] += 1
        now = time.monotonic()
        if now - self.last_points_enqueue < self.points_period:
            return
        self.last_points_enqueue = now

        try:
            if hasattr(point_cloud2, "read_points_numpy"):
                xyz = point_cloud2.read_points_numpy(
                    msg,
                    field_names=("x", "y", "z"),
                    skip_nans=True,
                )
                xyz = np.asarray(xyz, dtype=np.float32).reshape(-1, 3)
            else:
                values = point_cloud2.read_points(
                    msg,
                    field_names=("x", "y", "z"),
                    skip_nans=True,
                )
                xyz = np.asarray(list(values), dtype=np.float32).reshape(-1, 3)

            if xyz.size == 0:
                return

            step = max(1, len(xyz) // self.max_points)
            xyz = np.ascontiguousarray(xyz[::step][: self.max_points], dtype=np.float32)
            raw = xyz.tobytes()
            payload = zlib.compress(raw, level=self.compression_level)

            header = {
                "schema": "g1_slam_points_v1",
                "kind": "pointcloud",
                "source": "slam",
                "encoding": "xyz_f32_zlib",
                "frame_id": msg.header.frame_id,
                "ros_time": ros_time_to_float(msg.header.stamp),
                "time_unix": time.time(),
                "count": int(len(xyz)),
                "uncompressed_bytes": len(raw),
            }
            self._enqueue("points", header, payload)
        except Exception as exc:
            self.get_logger().error(
                f"PointCloud2 conversion failed: {type(exc).__name__}: {exc}"
            )

    @staticmethod
    def _encode_packet(header: dict[str, Any], payload: bytes) -> bytes:
        header_bytes = json.dumps(
            header,
            separators=(",", ":"),
            allow_nan=False,
        ).encode("utf-8")
        return (
            struct.pack("!I", len(header_bytes))
            + header_bytes
            + struct.pack("!I", len(payload))
            + payload
        )

    def _connect(self) -> socket.socket | None:
        try:
            sock = socket.create_connection(self.target, timeout=3.0)
            sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            sock.settimeout(5.0)
            self.connected = True
            print(f"[slam] connected to {self.target[0]}:{self.target[1]}", flush=True)
            return sock
        except OSError as exc:
            self.connected = False
            print(f"[slam] connect failed: {exc}", flush=True)
            return None

    def _network_loop(self) -> None:
        sock: socket.socket | None = None

        while not self.stop_event.is_set():
            if sock is None:
                sock = self._connect()
                if sock is None:
                    self.stop_event.wait(self.reconnect_delay)
                    continue

            try:
                header, payload = self.queue.get(timeout=0.5)
            except queue.Empty:
                continue

            try:
                sock.sendall(self._encode_packet(header, payload))
                kind = str(header.get("kind", ""))
                if kind == "odometry":
                    self.tx_counts["odom"] += 1
                elif kind == "occupancy_grid":
                    self.tx_counts["map"] += 1
                elif kind == "pointcloud":
                    self.tx_counts["points"] += 1
            except OSError as exc:
                print(f"[slam] send failed: {exc}", flush=True)
                self.connected = False
                try:
                    sock.close()
                except OSError:
                    pass
                sock = None

                source = {
                    "odometry": "odom",
                    "occupancy_grid": "map",
                    "pointcloud": "points",
                }.get(str(header.get("kind")), "odom")
                self._enqueue(source, header, payload)

        if sock is not None:
            try:
                sock.close()
            except OSError:
                pass
        self.connected = False

    def report_status(self) -> None:
        print(
            "[slam] "
            f"net={'UP' if self.connected else 'DOWN'} "
            f"queue={self.queue.qsize()}/{self.queue.maxsize} | "
            f"odom rx={self.rx_counts['odom']} tx={self.tx_counts['odom']} drop={self.drop_counts['odom']} | "
            f"map rx={self.rx_counts['map']} tx={self.tx_counts['map']} drop={self.drop_counts['map']} | "
            f"points rx={self.rx_counts['points']} tx={self.tx_counts['points']} drop={self.drop_counts['points']}",
            flush=True,
        )


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Send Unitree G1 SLAM/localization ROS 2 data over TCP."
    )
    parser.add_argument("--target-ip", required=True)
    parser.add_argument("--target-port", type=int, default=5010)
    parser.add_argument("--odom-topic", default="/unitree/slam_relocation/odom")
    parser.add_argument(
        "--map-topic",
        default="/unitree/slam_relocation/global_map",
        help="Expected type nav_msgs/msg/OccupancyGrid. Empty disables it.",
    )
    parser.add_argument(
        "--points-topic",
        default="",
        help="Optional sensor_msgs/msg/PointCloud2 topic. Empty disables it.",
    )
    parser.add_argument("--odom-hz", type=float, default=15.0)
    parser.add_argument("--map-hz", type=float, default=1.0)
    parser.add_argument("--points-hz", type=float, default=2.0)
    parser.add_argument("--max-points", type=int, default=20000)
    parser.add_argument("--queue-size", type=int, default=8)
    parser.add_argument("--compression-level", type=int, default=1)
    parser.add_argument("--reconnect-delay", type=float, default=1.0)
    parser.add_argument(
        "--map-transient-local",
        action="store_true",
        help="Use only when the map publisher offers TRANSIENT_LOCAL durability.",
    )
    return parser.parse_args()


def main() -> None:
    args = parse_args()
    rclpy.init()
    node = SlamTcpSender(args)
    executor = MultiThreadedExecutor(num_threads=3)
    executor.add_node(node)

    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
