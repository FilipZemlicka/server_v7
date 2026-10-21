#!/usr/bin/env python3
from __future__ import annotations

import argparse
import json
import math
import queue
import socket
import struct
import threading
import time

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image


CAMERA_QOS = QoSProfile(
    history=HistoryPolicy.KEEP_LAST,
    depth=1,
    reliability=ReliabilityPolicy.BEST_EFFORT,
    durability=DurabilityPolicy.VOLATILE,
)

# Stay below the usual Ethernet/Wi-Fi MTU. The server reassembles these chunks.
MAGIC = b"D455"
PROTOCOL_VERSION = 1
PACKET_HEADER = struct.Struct("!4sBIHHHHQ")


class RealSenseImageSender(Node):
    def __init__(self, args: argparse.Namespace):
        super().__init__("g1_realsense_d455_image_sender")
        self.target = (args.target_ip, args.target_port)
        self.control_address = (args.control_ip, args.control_port)
        self.period = 1.0 / max(args.hz, 0.1)
        self.jpeg_quality = max(20, min(100, args.jpeg_quality))
        self.output_width = max(0, args.width)
        self.output_height = max(0, args.height)
        self.chunk_size = max(256, min(1400, args.chunk_size))

        self.enabled = False
        self.enabled_lock = threading.Lock()
        self.stop_event = threading.Event()
        self.frames: queue.Queue[tuple[int, int, bytes]] = queue.Queue(maxsize=1)
        self.frame_number = 0
        self.last_selected_time = 0.0

        self.rx_count = self.encoded_count = self.tx_count = self.drop_count = 0
        self.tx_bytes = 0
        self.encode_seconds = 0.0
        self.status_previous = (0, 0, 0, 0, 0, 0.0)

        self.subscription = self.create_subscription(
            Image, args.camera_topic, self.on_image, CAMERA_QOS
        )
        threading.Thread(target=self.network_loop, daemon=True).start()
        threading.Thread(target=self.control_loop, daemon=True).start()
        self.status_timer = self.create_timer(1.0, self.print_status)

        size = (
            f"{self.output_width}x{self.output_height}"
            if self.output_width and self.output_height
            else "source"
        )
        print(f"[d455] topic: {args.camera_topic}", flush=True)
        print(
            f"[d455] UDP target: {args.target_ip}:{args.target_port}; "
            f"control: {args.control_ip}:{args.control_port}; "
            f"output: {size}@{args.hz:g}",
            flush=True,
        )
        print("[d455] initial state: OFF", flush=True)

    def destroy_node(self):
        self.stop_event.set()
        return super().destroy_node()

    def is_enabled(self) -> bool:
        with self.enabled_lock:
            return self.enabled

    def set_enabled(self, enabled: bool) -> None:
        with self.enabled_lock:
            changed = self.enabled != enabled
            self.enabled = enabled
        if not enabled:
            self.clear_queue()
        if changed:
            print(f"[d455] stream {'ON' if enabled else 'OFF'}", flush=True)

    def clear_queue(self) -> None:
        while True:
            try:
                self.frames.get_nowait()
            except queue.Empty:
                return

    @staticmethod
    def image_to_bgr(msg: Image) -> np.ndarray:
        encoding = msg.encoding.lower()
        raw = np.frombuffer(msg.data, dtype=np.uint8)
        if encoding in ("rgb8", "bgr8"):
            row = raw.reshape(msg.height, msg.step)
            image = row[:, : msg.width * 3].reshape(msg.height, msg.width, 3)
            if encoding == "rgb8":
                return cv2.cvtColor(image, cv2.COLOR_RGB2BGR)
            return np.ascontiguousarray(image)
        if encoding in ("rgba8", "bgra8"):
            row = raw.reshape(msg.height, msg.step)
            image = row[:, : msg.width * 4].reshape(msg.height, msg.width, 4)
            code = cv2.COLOR_RGBA2BGR if encoding == "rgba8" else cv2.COLOR_BGRA2BGR
            return cv2.cvtColor(image, code)
        if encoding == "mono8":
            row = raw.reshape(msg.height, msg.step)
            return cv2.cvtColor(row[:, : msg.width], cv2.COLOR_GRAY2BGR)
        raise ValueError(f"unsupported image encoding: {msg.encoding}")

    def enqueue_latest(self, item: tuple[int, int, bytes]) -> None:
        try:
            self.frames.put_nowait(item)
            return
        except queue.Full:
            try:
                self.frames.get_nowait()
                self.drop_count += 1
            except queue.Empty:
                pass
        try:
            self.frames.put_nowait(item)
        except queue.Full:
            self.drop_count += 1

    def on_image(self, msg: Image) -> None:
        self.rx_count += 1
        if not self.is_enabled():
            return

        now = time.monotonic()
        if now < self.last_selected_time + self.period:
            return
        # Fixed-period advancement avoids turning a jittery 30 Hz input into
        # 7.5 Hz by accidentally selecting every fourth input frame.
        self.last_selected_time = max(
            self.last_selected_time + self.period, now - self.period
        )

        started = time.monotonic()
        try:
            image = self.image_to_bgr(msg)
            if self.output_width and self.output_height and (
                image.shape[1] != self.output_width
                or image.shape[0] != self.output_height
            ):
                interpolation = (
                    cv2.INTER_AREA
                    if self.output_width < image.shape[1]
                    or self.output_height < image.shape[0]
                    else cv2.INTER_LINEAR
                )
                image = cv2.resize(
                    image,
                    (self.output_width, self.output_height),
                    interpolation=interpolation,
                )
            ok, encoded = cv2.imencode(
                ".jpg",
                image,
                [int(cv2.IMWRITE_JPEG_QUALITY), self.jpeg_quality],
            )
            if not ok:
                raise RuntimeError("JPEG encode failed")
            self.encoded_count += 1
            self.encode_seconds += time.monotonic() - started
            self.enqueue_latest((image.shape[1], image.shape[0], encoded.tobytes()))
        except Exception as exc:
            self.get_logger().error(
                f"image conversion failed: {type(exc).__name__}: {exc}"
            )

    def control_loop(self) -> None:
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        sock.bind(self.control_address)
        sock.settimeout(0.5)
        while not self.stop_event.is_set():
            try:
                raw, address = sock.recvfrom(4096)
            except socket.timeout:
                continue
            except OSError as exc:
                if not self.stop_event.is_set():
                    print(f"[d455-control] socket error: {exc}", flush=True)
                continue
            try:
                message = json.loads(raw.decode("utf-8"))
                if message.get("schema") != "g1_stream_control_v1":
                    continue
                streams = message.get("streams", {})
                if "d455_camera" in streams:
                    self.set_enabled(bool(streams["d455_camera"]))
                reply = {
                    "schema": "g1_stream_control_ack_v1",
                    "streams": {"d455_camera": self.is_enabled()},
                    "time_unix": time.time(),
                }
                sock.sendto(json.dumps(reply).encode("utf-8"), address)
            except Exception as exc:
                print(f"[d455-control] {type(exc).__name__}: {exc}", flush=True)
        sock.close()

    def network_loop(self) -> None:
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        try:
            sock.setsockopt(socket.SOL_SOCKET, socket.SO_SNDBUF, 1_000_000)
        except OSError:
            pass
        while not self.stop_event.is_set():
            try:
                width, height, jpeg = self.frames.get(timeout=0.5)
            except queue.Empty:
                continue
            if not self.is_enabled():
                continue
            self.frame_number = (self.frame_number + 1) & 0xFFFFFFFF
            fragment_count = math.ceil(len(jpeg) / self.chunk_size)
            if fragment_count > 0xFFFF:
                self.drop_count += 1
                continue
            timestamp_ns = time.time_ns()
            try:
                for fragment_index in range(fragment_count):
                    start = fragment_index * self.chunk_size
                    chunk = jpeg[start : start + self.chunk_size]
                    header = PACKET_HEADER.pack(
                        MAGIC,
                        PROTOCOL_VERSION,
                        self.frame_number,
                        fragment_index,
                        fragment_count,
                        width,
                        height,
                        timestamp_ns,
                    )
                    sock.sendto(header + chunk, self.target)
                    self.tx_bytes += len(header) + len(chunk)
                self.tx_count += 1
            except OSError as exc:
                self.drop_count += 1
                print(f"[d455] UDP send failed: {exc}", flush=True)
        sock.close()

    def print_status(self) -> None:
        current = (
            self.rx_count,
            self.encoded_count,
            self.tx_count,
            self.drop_count,
            self.tx_bytes,
            self.encode_seconds,
        )
        delta = tuple(a - b for a, b in zip(current, self.status_previous))
        self.status_previous = current
        encoded = max(1, delta[1])
        print(
            f"[d455] {'ON' if self.is_enabled() else 'OFF'} "
            f"rx={delta[0]}/s jpeg={delta[1]}/s tx={delta[2]}/s "
            f"drop={delta[3]}/s queue={self.frames.qsize()}/1 "
            f"net={delta[4] * 8 / 1_000_000:.2f}Mbps "
            f"encode={delta[5] * 1000 / encoded:.1f}ms/frame",
            flush=True,
        )


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser()
    parser.add_argument("--target-ip", required=True)
    parser.add_argument("--target-port", type=int, default=5011)
    parser.add_argument("--control-ip", default="0.0.0.0")
    parser.add_argument("--control-port", type=int, default=5012)
    parser.add_argument("--camera-topic", default="/camera/camera/color/image_raw")
    parser.add_argument("--source-name", default="realsense_d455")
    parser.add_argument("--hz", type=float, default=30.0)
    parser.add_argument("--width", type=int, default=640)
    parser.add_argument("--height", type=int, default=480)
    parser.add_argument("--jpeg-quality", type=int, default=70)
    parser.add_argument("--chunk-size", type=int, default=1200)
    return parser.parse_args()


def main() -> None:
    args = parse_args()
    rclpy.init()
    node = RealSenseImageSender(args)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
