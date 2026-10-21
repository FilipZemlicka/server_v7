#!/usr/bin/env python3
"""Unitree G1 telemetry bridge v3.

Reads Unitree DDS directly on the NX internal interface and sends normalized
JSON telemetry over UDP to a workstation. It also listens to selected ROS 2
std_msgs/String state topics when ROS 2/rclpy is available.

Read-only: this program does not publish commands to the robot.
"""

from __future__ import annotations

import argparse
import dataclasses
import json
import math
import socket
import threading
import time
from collections import Counter
from typing import Any, Callable

from unitree_sdk2py.core.channel import ChannelFactoryInitialize, ChannelSubscriber
from unitree_sdk2py.idl.unitree_hg.msg.dds_ import (
    BmsState_,
    LowState_,
    MainBoardState_,
)
from unitree_sdk2py.idl.unitree_go.msg.dds_ import (
    Error_,
    SportModeState_,
    WirelessController_,
)

try:
    import rclpy
    from rclpy.node import Node
    from std_msgs.msg import String
except ImportError:
    rclpy = None
    Node = None
    String = None


def finite(value: Any) -> float | None:
    try:
        result = float(value)
    except (TypeError, ValueError):
        return None
    return result if math.isfinite(result) else None


def plain(value: Any, depth: int = 0) -> Any:
    if depth > 6:
        return None
    if value is None or isinstance(value, (str, bool, int)):
        return value
    if isinstance(value, float):
        return value if math.isfinite(value) else None
    if isinstance(value, (bytes, bytearray)):
        return list(value)
    if isinstance(value, (list, tuple)):
        return [plain(v, depth + 1) for v in value]
    if isinstance(value, dict):
        return {str(k): plain(v, depth + 1) for k, v in value.items()}
    if dataclasses.is_dataclass(value):
        return {
            f.name: plain(getattr(value, f.name), depth + 1)
            for f in dataclasses.fields(value)
        }

    names = []
    if hasattr(value, "__dict__"):
        names.extend(value.__dict__.keys())
    slots = getattr(type(value), "__slots__", ())
    if isinstance(slots, str):
        slots = (slots,)
    names.extend(slots)

    output = {}
    for name in dict.fromkeys(names):
        if name.startswith("_"):
            continue
        try:
            member = getattr(value, name)
        except Exception:
            continue
        if not callable(member):
            output[name] = plain(member, depth + 1)
    return output if output else str(value)


def first_present(raw: dict[str, Any], *names: str) -> Any:
    for name in names:
        if name in raw:
            return raw[name]
    return None


class RosStringMonitor(Node):
    TOPICS = (
        "/multiplestate",
        "/servicestate",
        "/servicestateactivate",
    )

    def __init__(self, store_callback: Callable[[str, Any], None]):
        super().__init__("g1_telemetry_string_monitor")
        self._store = store_callback
        self._subscriptions = [
            self.create_subscription(
                String,
                topic,
                lambda msg, key=topic.strip("/"): self._store(key, msg.data),
                10,
            )
            for topic in self.TOPICS
        ]


class G1TelemetryBridge:
    def __init__(
        self,
        dds_iface: str,
        target_ip: str,
        target_port: int,
        send_hz: float,
        enable_ros_strings: bool,
    ):
        self.target = (target_ip, target_port)
        self.send_period = 1.0 / send_hz
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.lock = threading.Lock()
        self.latest: dict[str, tuple[float, Any]] = {}
        self.rx_counts: Counter[str] = Counter()
        self.subscribers: list[ChannelSubscriber] = []
        self.tx_count = 0
        self.ros_thread: threading.Thread | None = None

        print(f"[bridge] DDS interface: {dds_iface}")
        print(f"[bridge] UDP target:    {target_ip}:{target_port}")
        print(f"[bridge] Send rate:     {send_hz:.1f} Hz")

        ChannelFactoryInitialize(0, dds_iface)

        self.subscribe("lowstate", "rt/lowstate", LowState_)
        self.subscribe("battery", "rt/lf/bmsstate", BmsState_)
        self.subscribe("mainboard", "rt/lf/mainboardstate", MainBoardState_)
        self.subscribe("remote", "rt/wirelesscontroller", WirelessController_)

        # /sportmodestate is ambiguous on this firmware (go + hg types).
        # /odommodestate is explicitly unitree_go/msg/SportModeState.
        self.subscribe("odom_mode", "rt/odommodestate", SportModeState_)
        self.subscribe("odom_mode_lf", "rt/lf/odommodestate", SportModeState_)
        self.subscribe("emergency_stop", "rt/lf/emergency_stop", Error_)

        if enable_ros_strings:
            self.start_ros_string_monitor()

    def subscribe(self, key: str, topic: str, msg_type: Any) -> None:
        try:
            sub = ChannelSubscriber(topic, msg_type)
            sub.Init(lambda msg, k=key: self.store(k, msg), 10)
            self.subscribers.append(sub)
            print(f"[bridge] subscribed: {topic} -> {key}")
        except Exception as exc:
            print(f"[bridge] unavailable: {topic}: {exc}")

    def start_ros_string_monitor(self) -> None:
        if rclpy is None:
            print("[bridge] rclpy/std_msgs unavailable; String topic monitor disabled")
            return

        def worker() -> None:
            try:
                rclpy.init(args=None)
                node = RosStringMonitor(self.store)
                print("[bridge] monitoring ROS String topics: "
                      + ", ".join(RosStringMonitor.TOPICS))
                rclpy.spin(node)
            except Exception as exc:
                print(f"[bridge] ROS String monitor failed: {exc}")
            finally:
                try:
                    if rclpy.ok():
                        rclpy.shutdown()
                except Exception:
                    pass

        self.ros_thread = threading.Thread(target=worker, daemon=True)
        self.ros_thread.start()

    def store(self, key: str, value: Any) -> None:
        with self.lock:
            self.latest[key] = (time.time(), value)
            self.rx_counts[key] += 1

    @staticmethod
    def motor_temperature(motor: Any) -> tuple[list[float], float | None]:
        raw = getattr(motor, "temperature", [])
        values = [finite(v) for v in raw] if isinstance(raw, (list, tuple)) else [finite(raw)]
        values = [v for v in values if v is not None and v > 0]
        return values, max(values) if values else None

    def lowstate_payload(self, msg: LowState_) -> dict[str, Any]:
        motors = []
        active_modes = Counter()

        for index, motor in enumerate(msg.motor_state):
            temperatures, max_temperature = self.motor_temperature(motor)
            mode = int(getattr(motor, "mode", 0))
            voltage = finite(getattr(motor, "vol", None))
            is_populated = (
                mode != 0
                or abs(finite(getattr(motor, "q", 0.0)) or 0.0) > 1e-9
                or (voltage or 0.0) > 0.0
                or bool(temperatures)
            )
            if is_populated:
                active_modes[mode] += 1

            motors.append(
                {
                    "i": index,
                    "mode": mode,
                    "q": finite(getattr(motor, "q", None)),
                    "dq": finite(getattr(motor, "dq", None)),
                    "ddq": finite(getattr(motor, "ddq", None)),
                    "tau_est": finite(getattr(motor, "tau_est", None)),
                    "temperatures_c": temperatures,
                    "temperature_max_c": max_temperature,
                    "voltage_v": voltage,
                    "motorstate": int(getattr(motor, "motorstate", 0)),
                    "sensor": plain(getattr(motor, "sensor", [])),
                    "reserve": plain(getattr(motor, "reserve", [])),
                    "populated": is_populated,
                }
            )

        imu = msg.imu_state
        return {
            "motor_count": len(motors),
            "active_motor_count": sum(active_modes.values()),
            "motor_mode_counts": {str(k): v for k, v in sorted(active_modes.items())},
            "motors": motors,
            "imu": {
                "quaternion_wxyz": [finite(v) for v in imu.quaternion],
                "gyroscope": [finite(v) for v in imu.gyroscope],
                "accelerometer": [finite(v) for v in imu.accelerometer],
                "rpy": [finite(v) for v in imu.rpy],
                "temperature_c": finite(getattr(imu, "temperature", None)),
            },
            "tick": int(getattr(msg, "tick", 0)),
            "robot": {
                "mode_machine": int(getattr(msg, "mode_machine", 0)),
                "mode_pr": int(getattr(msg, "mode_pr", 0)),
                "version": plain(getattr(msg, "version", [])),
            },
        }

    @staticmethod
    def battery_payload(msg: Any) -> dict[str, Any]:
        raw = plain(msg)
        if not isinstance(raw, dict):
            raw = {"value": raw}

        voltage_raw = first_present(raw, "bmsvoltage", "voltage")
        if isinstance(voltage_raw, list):
            nonzero = [finite(v) for v in voltage_raw if finite(v) not in (None, 0)]
            pack_mv = nonzero[0] if nonzero else None
        else:
            pack_mv = finite(voltage_raw)

        current_ma = finite(first_present(raw, "current", "current_ma"))
        cell_mv = [
            finite(v) for v in raw.get("cell_vol", [])
            if finite(v) is not None and finite(v) > 0
        ]
        temperatures = [
            finite(v) for v in raw.get("temperature", [])
            if finite(v) is not None and finite(v) > 0
        ]

        voltage_v = pack_mv / 1000.0 if pack_mv is not None else None
        current_a = current_ma / 1000.0 if current_ma is not None else None

        return {
            "soc_percent": finite(raw.get("soc")),
            "soh_percent": finite(raw.get("soh")),
            "voltage_v": voltage_v,
            "current_a": current_a,
            "power_w": (
                voltage_v * current_a
                if voltage_v is not None and current_a is not None
                else None
            ),
            "cycle_count": raw.get("cycle"),
            "cell_voltages_v": [v / 1000.0 for v in cell_mv],
            "cell_min_v": min(cell_mv) / 1000.0 if cell_mv else None,
            "cell_max_v": max(cell_mv) / 1000.0 if cell_mv else None,
            "cell_delta_v": (max(cell_mv) - min(cell_mv)) / 1000.0 if cell_mv else None,
            "temperatures_c": temperatures,
            "temperature_min_c": min(temperatures) if temperatures else None,
            "temperature_max_c": max(temperatures) if temperatures else None,
            "bms_state_words": raw.get("bmsstate"),
            "manufacturer_date_raw": raw.get("manufacturer_date"),
            "raw": raw,
        }

    @staticmethod
    def sport_payload(msg: SportModeState_) -> dict[str, Any]:
        return {
            "mode": int(getattr(msg, "mode", 0)),
            "gait_type": int(getattr(msg, "gait_type", 0)),
            "progress": finite(getattr(msg, "progress", None)),
            "body_height_m": finite(getattr(msg, "body_height", None)),
            "position_m": [finite(v) for v in getattr(msg, "position", [])],
            "velocity_mps": [finite(v) for v in getattr(msg, "velocity", [])],
            "yaw_speed_rps": finite(getattr(msg, "yaw_speed", None)),
            "foot_raise_height_m": finite(getattr(msg, "foot_raise_height", None)),
            "foot_force": [finite(v) for v in getattr(msg, "foot_force", [])],
            "range_obstacle_m": [finite(v) for v in getattr(msg, "range_obstacle", [])],
            "error_code": int(getattr(msg, "error_code", 0)),
            "raw": plain(msg),
        }

    @staticmethod
    def remote_payload(msg: Any) -> dict[str, Any]:
        return {
            "lx": finite(getattr(msg, "lx", None)),
            "ly": finite(getattr(msg, "ly", None)),
            "rx": finite(getattr(msg, "rx", None)),
            "ry": finite(getattr(msg, "ry", None)),
            "keys": int(getattr(msg, "keys", 0)),
            "raw": plain(msg),
        }

    def make_packet(self) -> dict[str, Any] | None:
        with self.lock:
            snapshot = dict(self.latest)

        if "lowstate" not in snapshot:
            return None

        now = time.time()
        low_stamp, low_msg = snapshot["lowstate"]
        packet = {
            "schema": "g1_telemetry_v3",
            "time_unix": now,
            "source_age_s": {"lowstate": round(now - low_stamp, 4)},
            **self.lowstate_payload(low_msg),
        }

        if "battery" in snapshot:
            stamp, msg = snapshot["battery"]
            packet["battery"] = self.battery_payload(msg)
            packet["source_age_s"]["battery"] = round(now - stamp, 4)

        if "mainboard" in snapshot:
            stamp, msg = snapshot["mainboard"]
            packet["mainboard"] = plain(msg)
            packet["source_age_s"]["mainboard"] = round(now - stamp, 4)

        if "remote" in snapshot:
            stamp, msg = snapshot["remote"]
            packet["remote"] = self.remote_payload(msg)
            packet["source_age_s"]["remote"] = round(now - stamp, 4)

        # Prefer low-frequency odom mode if fresh; otherwise normal odom mode.
        mode_entry = None
        mode_key = None
        for key in ("odom_mode_lf", "odom_mode"):
            if key in snapshot and now - snapshot[key][0] < 2.0:
                mode_key = key
                mode_entry = snapshot[key]
                break
        if mode_entry:
            stamp, msg = mode_entry
            packet["motion"] = self.sport_payload(msg)
            packet["motion"]["source_topic"] = mode_key
            packet["source_age_s"]["motion"] = round(now - stamp, 4)

        if "emergency_stop" in snapshot:
            stamp, msg = snapshot["emergency_stop"]
            packet["emergency_stop"] = plain(msg)
            packet["source_age_s"]["emergency_stop"] = round(now - stamp, 4)

        strings = {}
        for key in ("multiplestate", "servicestate", "servicestateactivate"):
            if key in snapshot:
                stamp, value = snapshot[key]
                strings[key] = value
                packet["source_age_s"][key] = round(now - stamp, 4)
        if strings:
            packet["state_strings"] = strings

        motor_temperatures = [
            m["temperature_max_c"]
            for m in packet["motors"]
            if m["populated"] and m["temperature_max_c"] is not None
        ]
        motor_errors = [
            m["i"] for m in packet["motors"]
            if m["populated"] and m["motorstate"] != 0
        ]

        packet["health"] = {
            "max_motor_temperature_c": max(motor_temperatures) if motor_temperatures else None,
            "mean_motor_temperature_c": (
                sum(motor_temperatures) / len(motor_temperatures)
                if motor_temperatures else None
            ),
            "motors_with_error_state": motor_errors,
            "mainboard_temperature_c": (
                finite(packet.get("mainboard", {}).get("temperature", [None])[0])
                if isinstance(packet.get("mainboard"), dict)
                and packet["mainboard"].get("temperature")
                else None
            ),
            "stale": {
                key: age > (5.0 if key == "remote" else 1.5)
                for key, age in packet["source_age_s"].items()
            },
        }

        # Conservative mode hint: direct labels are taken only from textual state topics.
        state_text = " | ".join(str(v) for v in strings.values()).lower()
        if "zero" in state_text and "torque" in state_text:
            packet["operating_mode_hint"] = "zero_torque"
        elif "damp" in state_text:
            packet["operating_mode_hint"] = "damping"
        elif "run" in state_text or "sport" in state_text:
            packet["operating_mode_hint"] = "running"
        else:
            packet["operating_mode_hint"] = None

        return packet

    def run(self) -> None:
        last_report = time.time()
        previous_counts = Counter()
        previous_tx = 0

        while True:
            started = time.monotonic()
            packet = self.make_packet()
            if packet is not None:
                encoded = json.dumps(
                    packet, separators=(",", ":"), allow_nan=False
                ).encode()
                if len(encoded) <= 60_000:
                    self.sock.sendto(encoded, self.target)
                    self.tx_count += 1
                else:
                    print(f"[bridge] packet too large: {len(encoded)} bytes")

            now = time.time()
            if now - last_report >= 1.0:
                dt = now - last_report
                rates = {
                    key: (count - previous_counts[key]) / dt
                    for key, count in self.rx_counts.items()
                }
                print(
                    "[bridge] "
                    + " ".join(f"{k}={v:.1f}Hz" for k, v in sorted(rates.items()))
                    + f" tx={(self.tx_count - previous_tx) / dt:.1f}Hz"
                )
                previous_counts = self.rx_counts.copy()
                previous_tx = self.tx_count
                last_report = now

            remaining = self.send_period - (time.monotonic() - started)
            if remaining > 0:
                time.sleep(remaining)


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--dds-iface", default="enP8p1s0")
    parser.add_argument("--target-ip", required=True)
    parser.add_argument("--target-port", type=int, default=5005)
    parser.add_argument("--send-hz", type=float, default=30.0)
    parser.add_argument(
        "--no-ros-strings",
        action="store_true",
        help="Disable rclpy subscriptions to std_msgs/String state topics",
    )
    args = parser.parse_args()

    bridge = G1TelemetryBridge(
        args.dds_iface,
        args.target_ip,
        args.target_port,
        args.send_hz,
        not args.no_ros_strings,
    )
    try:
        bridge.run()
    except KeyboardInterrupt:
        print("\n[bridge] stopped")


if __name__ == "__main__":
    main()

