#!/usr/bin/env python3
"""Reliable UDP command receiver for Unitree G1 high-level locomotion control.

The receiver is intended to run on the robot's NX computer. It accepts only a
small, explicit command schema, validates the sender/token, serializes all SDK
calls, and automatically issues StopMove when velocity heartbeats disappear.
"""

from __future__ import annotations

import argparse
import hmac
import json
import queue
import signal
import socket
import threading
import time
from collections import OrderedDict
from dataclasses import dataclass, field
from itertools import count
from typing import Any

from unitree_sdk2py.core.channel import (
    ChannelFactoryInitialize,
    ChannelPublisher,
    ChannelSubscriber,
)
from unitree_sdk2py.idl.default import (
    unitree_hg_msg_dds__LowCmd_,
)
from unitree_sdk2py.idl.unitree_hg.msg.dds_ import LowCmd_, LowState_
from unitree_sdk2py.utils.crc import CRC
from unitree_sdk2py.comm.motion_switcher.motion_switcher_client import (
    MotionSwitcherClient,
)
from unitree_sdk2py.g1.loco.g1_loco_client import LocoClient


SCHEMA_COMMAND = "g1_robot_command_v1"
SCHEMA_ACK = "g1_robot_command_ack_v1"

FSM_ZERO_TORQUE = 0
FSM_DAMPING = 1
FSM_SEATED = 3
FSM_LOCKED_STANDING = 4
FSM_REGULAR = 501
FSM_RUNNING = 802

MOVEMENT_FSMS = {
    FSM_REGULAR,
    FSM_RUNNING,
}

FSM_NAMES = {
    FSM_ZERO_TORQUE: "zero_torque",
    FSM_DAMPING: "damping",
    FSM_SEATED: "seated",
    FSM_LOCKED_STANDING: "locked_standing",
    FSM_REGULAR: "regular",
    FSM_RUNNING: "running",
}

ALWAYS_ALLOWED = {
    "status", "arm", "disarm", "stop", "damp", "walk_disable",
    "arm_raw_disable",
}
MOTION_ACTIONS = {"velocity", "arm_raw_set_targets"}
POSTURE_ACTIONS = {
    "zero_torque",
    "locked_standing",
    "regular_mode",
    "running_mode",
    "sit",
    "walk_enable",
    "set_speed_tier",
    "arm_raw_enable",
}
KNOWN_ACTIONS = ALWAYS_ALLOWED | MOTION_ACTIONS | POSTURE_ACTIONS

PRIORITY = {
    "damp": 0,
    "zero_torque": 0,
    "stop": 1,
    "disarm": 1,
    "walk_disable": 1,
    "arm": 3,
    "walk_enable": 4,
    "regular_mode": 5,
    "running_mode": 5,
    "locked_standing": 5,
    "sit": 5,
    "set_speed_tier": 6,
    "arm_raw_enable": 4,
    "arm_raw_disable": 1,
}


ARM_JOINTS = {
    "left_shoulder_pitch": 15,
    "left_shoulder_roll": 16,
    "left_shoulder_yaw": 17,
    "left_elbow": 18,
    "left_wrist_roll": 19,
    "left_wrist_pitch": 20,
    "left_wrist_yaw": 21,
    "right_shoulder_pitch": 22,
    "right_shoulder_roll": 23,
    "right_shoulder_yaw": 24,
    "right_elbow": 25,
    "right_wrist_roll": 26,
    "right_wrist_pitch": 27,
    "right_wrist_yaw": 28,
}
WAIST_JOINTS = {"waist_yaw": 12, "waist_roll": 13, "waist_pitch": 14}
# Position limits from the local G1 29-DoF URDF (radians).
WAIST_LIMITS = {
    "waist_yaw": (-2.618, 2.618),
    "waist_roll": (-0.52, 0.52),
    "waist_pitch": (-0.52, 0.52),
}
ARM_WEIGHT_INDEX = 29


class G1RawArmController:
    """Independent upper-body controller using Unitree's rt/arm_sdk topic."""

    def __init__(self, args: argparse.Namespace, stop_event: threading.Event):
        self.args = args
        self.stop_event = stop_event
        self.lock = threading.Lock()
        self.crc = CRC()
        self.publisher = ChannelPublisher("rt/arm_sdk", LowCmd_)
        self.publisher.Init()
        self.subscriber = ChannelSubscriber("rt/lowstate", LowState_)
        self.subscriber.Init(self._lowstate_callback, 10)
        self.msg = unitree_hg_msg_dds__LowCmd_()
        self.latest_q: dict[str, float] = {}
        self.latest_waist_q: dict[str, float] = {}
        self.waist_hold_q: dict[str, float] = {}
        self.waist_target_q: dict[str, float] = {}
        self.command_q: dict[str, float] = {}
        self.output_q: dict[str, float] = {}
        self.enabled = False
        self.weight = 0.0
        self.target_weight = 0.0
        self.last_target_time = 0.0
        self.last_error = ""
        self.thread = threading.Thread(
            target=self._loop,
            name="raw-arm-control",
            daemon=True,
        )
        self.thread.start()

    def _lowstate_callback(self, msg: LowState_) -> None:
        values: dict[str, float] = {}
        try:
            for name, index in ARM_JOINTS.items():
                values[name] = float(msg.motor_state[index].q)
            waist_values = {
                name: float(msg.motor_state[index].q)
                for name, index in WAIST_JOINTS.items()
            }
        except Exception as exc:
            with self.lock:
                self.last_error = f"lowstate: {type(exc).__name__}: {exc}"
            return
        with self.lock:
            self.latest_q = values
            self.latest_waist_q = waist_values
            if not self.waist_hold_q:
                self.waist_hold_q = dict(waist_values)
            if not self.command_q:
                self.command_q = dict(values)
                self.output_q = dict(values)

    def wait_for_state(self, timeout: float = 2.0) -> None:
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            with self.lock:
                if len(self.latest_q) == len(ARM_JOINTS):
                    return
            time.sleep(0.02)
        raise RuntimeError("arm lowstate was not received on rt/lowstate")

    def enable(self) -> None:
        self.wait_for_state()
        with self.lock:
            # Capture the physical pose. Enabling therefore cannot create a jump.
            self.command_q = dict(self.latest_q)
            self.output_q = dict(self.latest_q)
            self.waist_hold_q = dict(self.latest_waist_q)
            self.waist_target_q = {}
            self.enabled = True
            self.target_weight = 1.0
            self.last_target_time = time.monotonic()
            self.last_error = ""

    def disable(self) -> None:
        with self.lock:
            self.target_weight = 0.0
            self.enabled = False

    def set_targets(self, targets: dict[str, Any]) -> None:
        with self.lock:
            if not self.enabled:
                raise PermissionError("raw arm control is not enabled")
            updated = dict(self.command_q or self.latest_q)
            waist_updated = dict(self.waist_target_q)
            for name, raw_value in targets.items():
                if name not in ARM_JOINTS and name not in WAIST_JOINTS:
                    raise ValueError(f"unknown arm joint: {name}")
                value = float(raw_value)
                lower, upper = WAIST_LIMITS.get(name, (-3.2, 3.2))
                if not (lower <= value <= upper):
                    raise ValueError(f"unsafe target for {name}: {value}")
                if name in WAIST_JOINTS:
                    waist_updated[name] = value
                else:
                    updated[name] = value
            # Commit only after every joint has passed validation.
            for name in waist_updated:
                if name not in self.waist_target_q:
                    self.waist_hold_q[name] = self.latest_waist_q[name]
            self.command_q = updated
            self.waist_target_q = waist_updated
            self.last_target_time = time.monotonic()

    def snapshot(self) -> dict[str, Any]:
        with self.lock:
            return {
                "enabled": self.enabled,
                "weight": self.weight,
                "target_weight": self.target_weight,
                "actual_q": dict(self.latest_q),
                "target_q": dict(self.command_q),
                "output_q": dict(self.output_q),
                "waist_hold_q": dict(self.waist_hold_q),
                "waist_actual_q": dict(self.latest_waist_q),
                "waist_target_q": dict(self.waist_target_q),
                "last_target_age_s": (
                    time.monotonic() - self.last_target_time
                    if self.last_target_time else None
                ),
                "last_error": self.last_error,
                "topic": "rt/arm_sdk",
                "state_topic": "rt/lowstate",
            }

    def _loop(self) -> None:
        dt = 1.0 / max(self.args.arm_control_hz, 1.0)
        while not self.stop_event.is_set():
            started = time.monotonic()
            try:
                self._publish_cycle(dt)
            except Exception as exc:
                with self.lock:
                    self.last_error = f"publish: {type(exc).__name__}: {exc}"
            self.stop_event.wait(max(0.0, dt - (time.monotonic() - started)))

        # Release arm_sdk ownership when the process exits.
        try:
            for _ in range(60):
                with self.lock:
                    self.target_weight = 0.0
                self._publish_cycle(dt)
                if self.weight <= 1e-4:
                    break
                time.sleep(dt)
        except Exception:
            pass

    def _publish_cycle(self, dt: float) -> None:
        with self.lock:
            if not self.output_q or not self.latest_q:
                return

            weight_step = self.args.arm_weight_rate * dt
            if self.weight < self.target_weight:
                self.weight = min(self.target_weight, self.weight + weight_step)
            elif self.weight > self.target_weight:
                self.weight = max(self.target_weight, self.weight - weight_step)

            # Continue publishing while weight is nonzero or raw mode is enabled.
            if self.weight <= 0.0 and not self.enabled:
                return

            max_delta = self.args.arm_joint_speed * dt
            for name in ARM_JOINTS:
                current = self.output_q.get(name, self.latest_q[name])
                desired = self.command_q.get(name, current)
                delta = max(-max_delta, min(max_delta, desired - current))
                self.output_q[name] = current + delta

            # Uncommanded waist axes keep their existing hold behavior.
            waist_delta = self.args.waist_joint_speed * dt
            for name, desired in self.waist_target_q.items():
                current = self.waist_hold_q[name]
                delta = max(-waist_delta, min(waist_delta, desired - current))
                self.waist_hold_q[name] = current + delta

            output = dict(self.output_q)
            waist_output = dict(self.waist_hold_q or self.latest_waist_q)
            weight = self.weight

        self.msg.motor_cmd[ARM_WEIGHT_INDEX].q = weight
        for name, index in WAIST_JOINTS.items():
            if name not in waist_output:
                continue
            motor = self.msg.motor_cmd[index]
            motor.mode = 1
            motor.q = waist_output[name]
            motor.dq = 0.0
            motor.tau = 0.0
            motor.kp = self.args.waist_kp
            motor.kd = self.args.waist_kd

        for name, index in ARM_JOINTS.items():
            motor = self.msg.motor_cmd[index]
            motor.mode = 1
            motor.q = output[name]
            motor.dq = 0.0
            motor.tau = 0.0
            motor.kp = self.args.arm_kp
            motor.kd = self.args.arm_kd

        self.msg.crc = self.crc.Crc(self.msg)
        self.publisher.Write(self.msg)


@dataclass
class CommandTask:
    action: str
    args: dict[str, Any]
    event: threading.Event = field(default_factory=threading.Event)
    reply: dict[str, Any] | None = None


class G1CommandReceiver:
    def __init__(self, args: argparse.Namespace):
        self.args = args
        self.stop_event = threading.Event()
        self.state_lock = threading.Lock()
        self.sdk_lock = threading.Lock()
        self.cache_lock = threading.Lock()
        self.pending_lock = threading.Lock()

        self.armed = False
        self.walk_enabled = False
        self.speed_tier = "low"
        self.current_fsm: int | None = None
        self.current_fsm_code: int | None = None
        self.last_fsm_read = 0.0
        self.last_fsm_poll = 0.0
        self.motion_switcher_mode = "unknown"
        self.last_action = "startup"
        self.last_result_code: int | None = None
        self.last_error = ""
        self.last_source = ""
        self.last_packet_time = 0.0

        self.desired_velocity = (0.0, 0.0, 0.0)
        self.last_velocity_packet = 0.0
        self.last_velocity_send = 0.0
        self.motion_active = False

        self.tasks: queue.PriorityQueue[tuple[int, int, CommandTask]] = (
            queue.PriorityQueue(maxsize=64)
        )
        self.task_counter = count()

        self.reply_cache: OrderedDict[tuple[str, int], dict[str, Any]] = OrderedDict()
        self.reply_cache_limit = 256
        self.pending: dict[tuple[str, int], CommandTask] = {}

        ChannelFactoryInitialize(args.domain_id, args.dds_iface)

        self.motion_switcher = MotionSwitcherClient()
        self.motion_switcher.SetTimeout(args.motion_switcher_timeout)
        self.motion_switcher.Init()

        self.client = LocoClient()
        self.client.SetTimeout(args.sdk_timeout)
        self.client.Init()

        self.arm_controller = G1RawArmController(args, self.stop_event)

        self.ensure_motion_mode()
        self.read_fsm()

        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.sock.bind((args.listen_ip, args.port))
        self.sock.settimeout(0.25)

        print(
            f"[command] UDP receiver {args.listen_ip}:{args.port}, "
            f"DDS interface={args.dds_iface}",
            flush=True,
        )
        print(
            f"[command] allowed source={args.allowed_ip or 'ANY'}, "
            f"token={'enabled' if args.token else 'DISABLED'}",
            flush=True,
        )
        print(
            f"[command] motion_switcher={self.motion_switcher_mode}, "
            f"FSM={self.current_fsm} "
            f"({FSM_NAMES.get(self.current_fsm, 'unknown')})",
            flush=True,
        )
        print(
            "[command] velocity watchdog="
            f"{args.watchdog_timeout:.2f}s, control rate={args.control_hz:.1f}Hz, "
            f"velocity={'enabled' if args.movement_fsm_id >= 0 else 'DISABLED'}",
            flush=True,
        )

    def snapshot(self) -> dict[str, Any]:
        with self.state_lock:
            packet_age = (
                time.monotonic() - self.last_packet_time
                if self.last_packet_time
                else None
            )
            fsm_age = (
                time.monotonic() - self.last_fsm_read
                if self.last_fsm_read
                else None
            )
            return {
                "armed": self.armed,
                "walk_enabled": self.walk_enabled,
                "speed_tier": self.speed_tier,
                "motion_active": self.motion_active,
                "desired_velocity": list(self.desired_velocity),
                "current_fsm": self.current_fsm,
                "current_fsm_name": FSM_NAMES.get(self.current_fsm, "unknown"),
                "current_fsm_code": self.current_fsm_code,
                "fsm_age_s": fsm_age,
                "motion_switcher_mode": self.motion_switcher_mode,
                "velocity_enabled": self.args.movement_fsm_id >= 0,
                "movement_ready": (
                    self.armed
                    and self.walk_enabled
                    and self.movement_fsm_allowed(self.current_fsm)
                ),
                "movement_fsm_id": (
                    self.current_fsm
                    if self.current_fsm in MOVEMENT_FSMS
                    else None
                ),
                "movement_fsm_ids": sorted(MOVEMENT_FSMS),
                "last_action": self.last_action,
                "last_result_code": self.last_result_code,
                "last_error": self.last_error,
                "last_source": self.last_source,
                "last_packet_age_s": packet_age,
                "limits": self.velocity_limits(),
                "verified_fsm_map": dict(FSM_NAMES),
                "arm_raw": self.arm_controller.snapshot(),
            }

    def movement_fsm_allowed(self, fsm: int | None) -> bool:
        # Raw upper-body ownership may coexist with locomotion in Regular only.
        # Use the same rule for enabling, incoming velocity, and the watchdog.
        return fsm in MOVEMENT_FSMS and (
            fsm == FSM_REGULAR or not self.arm_controller.snapshot()["enabled"]
        )

    def velocity_limits(self) -> dict[str, float]:
        if self.speed_tier == "high":
            return {
                "vx": self.args.high_vx,
                "vy": self.args.high_vy,
                "yaw": self.args.high_yaw,
            }
        return {
            "vx": self.args.low_vx,
            "vy": self.args.low_vy,
            "yaw": self.args.low_yaw,
        }

    def set_result(
        self,
        action: str,
        code: int | None = None,
        error: str = "",
    ) -> None:
        with self.state_lock:
            self.last_action = action
            self.last_result_code = code
            self.last_error = error

    def make_reply(
        self,
        seq: int,
        ok: bool,
        *,
        accepted: bool = False,
        code: int | None = None,
        error: str = "",
    ) -> dict[str, Any]:
        reply: dict[str, Any] = {
            "schema": SCHEMA_ACK,
            "seq": seq,
            "ok": ok,
            "accepted": accepted,
            "time_unix": time.time(),
            "state": self.snapshot(),
        }
        if code is not None:
            reply["code"] = code
        if error:
            reply["error"] = error
        return reply

    def cache_get(self, source_ip: str, seq: int) -> dict[str, Any] | None:
        with self.cache_lock:
            key = (source_ip, seq)
            reply = self.reply_cache.get(key)
            if reply is not None:
                self.reply_cache.move_to_end(key)
            return reply

    def cache_put(self, source_ip: str, seq: int, reply: dict[str, Any]) -> None:
        with self.cache_lock:
            key = (source_ip, seq)
            self.reply_cache[key] = reply
            self.reply_cache.move_to_end(key)
            while len(self.reply_cache) > self.reply_cache_limit:
                self.reply_cache.popitem(last=False)

    def validate_packet(
        self,
        packet: dict[str, Any],
        source_ip: str,
    ) -> tuple[int, str, dict[str, Any]]:
        if self.args.allowed_ip and source_ip != self.args.allowed_ip:
            raise ValueError(f"source {source_ip} is not allowed")

        if packet.get("schema") != SCHEMA_COMMAND:
            raise ValueError("invalid schema")

        seq = packet.get("seq")
        if not isinstance(seq, int) or seq < 0:
            raise ValueError("seq must be a non-negative integer")

        if self.args.token:
            supplied = str(packet.get("token", ""))
            if not hmac.compare_digest(supplied, self.args.token):
                raise ValueError("invalid command token")

        action = str(packet.get("action", ""))
        if action not in KNOWN_ACTIONS:
            raise ValueError(f"unsupported action: {action}")

        args = packet.get("args", {})
        if not isinstance(args, dict):
            raise ValueError("args must be an object")

        ttl_ms = packet.get("ttl_ms", 1500)
        issued_at = packet.get("time_unix")
        if (
            isinstance(issued_at, (int, float))
            and isinstance(ttl_ms, (int, float))
            and ttl_ms > 0
        ):
            age_ms = (time.time() - float(issued_at)) * 1000.0
            if age_ms > float(ttl_ms):
                raise ValueError(f"stale command ({age_ms:.0f} ms)")
            if age_ms < -2000:
                raise ValueError("command timestamp is too far in the future")

        return seq, action, args

    @staticmethod
    def sdk_code(result: Any) -> int:
        if result is None:
            return 0
        return int(result)

    def sdk_call(self, method: str, *args: Any) -> int:
        function = getattr(self.client, method, None)
        if function is None:
            raise RuntimeError(
                f"installed unitree_sdk2py has no LocoClient.{method}()"
            )
        with self.sdk_lock:
            return self.sdk_code(function(*args))

    def ensure_motion_mode(self) -> None:
        with self.sdk_lock:
            code, data = self.motion_switcher.CheckMode()
        if code != 0:
            raise RuntimeError(f"MotionSwitcher.CheckMode failed: {code}")

        mode = str((data or {}).get("name", ""))
        if mode != self.args.motion_mode:
            with self.sdk_lock:
                select_code, _ = self.motion_switcher.SelectMode(
                    self.args.motion_mode
                )
            if select_code != 0:
                raise RuntimeError(
                    f"MotionSwitcher.SelectMode({self.args.motion_mode!r}) "
                    f"failed: {select_code}"
                )
            time.sleep(self.args.motion_mode_settle)
            with self.sdk_lock:
                code, data = self.motion_switcher.CheckMode()
            if code != 0:
                raise RuntimeError(
                    f"MotionSwitcher.CheckMode after SelectMode failed: {code}"
                )
            mode = str((data or {}).get("name", ""))

        with self.state_lock:
            self.motion_switcher_mode = mode or "unknown"

        if mode != self.args.motion_mode:
            raise RuntimeError(
                f"motion switcher did not enter {self.args.motion_mode!r}; "
                f"current mode={mode!r}"
            )

    def read_fsm(self) -> tuple[int, int | None]:
        with self.sdk_lock:
            result = self.client.GetFsmId()
        if not isinstance(result, tuple) or len(result) != 2:
            raise RuntimeError(f"unexpected GetFsmId result: {result!r}")
        code = int(result[0])
        fsm = int(result[1]) if code == 0 else None
        with self.state_lock:
            self.current_fsm_code = code
            self.current_fsm = fsm
            self.last_fsm_read = time.monotonic()
        return code, fsm

    def set_fsm_verified(
        self,
        target_fsm: int,
        *,
        allowed_from: tuple[int, ...] | None = None,
    ) -> int:
        read_code, current = self.read_fsm()
        if read_code != 0 or current is None:
            raise RuntimeError(f"cannot read current FSM: code={read_code}")
        if allowed_from is not None and current not in allowed_from:
            allowed_text = ", ".join(str(value) for value in allowed_from)
            raise RuntimeError(
                f"FSM {target_fsm} is allowed only from [{allowed_text}]; "
                f"current FSM={current}"
            )
        if current == target_fsm:
            return 0

        code = self.sdk_call("SetFsmId", target_fsm)
        if code != 0:
            raise RuntimeError(
                f"SetFsmId({target_fsm}) failed with code {code}"
            )

        deadline = time.monotonic() + self.args.fsm_verify_timeout
        last_code = code
        last_fsm = current
        while time.monotonic() < deadline:
            time.sleep(self.args.fsm_verify_interval)
            last_code, last_fsm = self.read_fsm()
            if last_code == 0 and last_fsm == target_fsm:
                return code

        raise RuntimeError(
            f"FSM transition not confirmed: requested={target_fsm}, "
            f"current={last_fsm}, read_code={last_code}"
        )

    def clear_velocity(self) -> None:
        with self.state_lock:
            self.desired_velocity = (0.0, 0.0, 0.0)
            self.last_velocity_packet = 0.0
            self.motion_active = False

    def disable_walk(self, *, send_stop: bool = True) -> int:
        self.clear_velocity()
        code = self.sdk_call("StopMove") if send_stop else 0
        with self.state_lock:
            self.walk_enabled = False
        return code

    def execute_discrete(self, action: str, args: dict[str, Any]) -> tuple[int, str]:
        try:
            if action == "arm":
                if args.get("confirm") != "ARM":
                    raise ValueError("arming requires confirm='ARM'")
                self.ensure_motion_mode()
                self.read_fsm()
                with self.state_lock:
                    self.armed = True
                self.set_result(action, 0)
                return 0, ""

            if action == "disarm":
                self.arm_controller.disable()
                code = self.disable_walk(send_stop=True)
                with self.state_lock:
                    self.armed = False
                self.set_result(action, code)
                return code, ""

            if action == "arm_raw_disable":
                self.arm_controller.disable()
                self.set_result(action, 0)
                return 0, ""

            if action == "walk_disable":
                code = self.disable_walk(send_stop=True)
                self.set_result(action, code)
                return code, ""

            if action == "stop":
                # StopMove zeros commanded velocity but deliberately keeps the
                # explicit WALK enable latch. Releasing a dead-man button must
                # not require enabling walking again.
                self.clear_velocity()
                code = self.sdk_call("StopMove")
                self.set_result(action, code)
                return code, ""

            if action == "damp":
                self.arm_controller.disable()
                self.disable_walk(send_stop=True)
                code = self.set_fsm_verified(FSM_DAMPING)
                with self.state_lock:
                    self.armed = False
                self.set_result(action, code)
                return code, ""

            with self.state_lock:
                armed = self.armed
            if not armed:
                raise PermissionError("robot control is not armed")

            if action == "zero_torque":
                if args.get("confirm") != "ZERO_TORQUE":
                    raise ValueError(
                        "zero torque requires confirm='ZERO_TORQUE'"
                    )
                self.arm_controller.disable()
                self.disable_walk(send_stop=True)
                code = self.set_fsm_verified(FSM_ZERO_TORQUE)
                with self.state_lock:
                    self.armed = False

            elif action == "locked_standing":
                self.arm_controller.disable()
                self.disable_walk(send_stop=True)
                code = self.set_fsm_verified(
                    FSM_LOCKED_STANDING,
                    allowed_from=(FSM_DAMPING, FSM_LOCKED_STANDING),
                )

            elif action == "arm_raw_enable":
                if args.get("confirm") != "RAW_ARMS":
                    raise ValueError("raw arm control requires confirm='RAW_ARMS'")
                read_code, current = self.read_fsm()
                if read_code != 0 or current is None:
                    raise RuntimeError(
                        f"cannot read current FSM: code={read_code}"
                    )
                with self.state_lock:
                    walk_enabled = self.walk_enabled
                if walk_enabled and current != FSM_REGULAR:
                    raise RuntimeError(
                        "raw arm control while walking requires Regular FSM 501; "
                        f"current FSM={current}"
                    )
                # In Regular, preserve the WALK latch and velocity heartbeat.
                # Other stationary modes keep the existing stop-before-enable.
                if current != FSM_REGULAR:
                    self.disable_walk(send_stop=True)
                self.arm_controller.enable()
                code = 0

            elif action == "regular_mode":
                read_code, current = self.read_fsm()
                if read_code != 0 or current is None:
                    raise RuntimeError(
                        f"cannot read current FSM: code={read_code}"
                    )
                if current != FSM_REGULAR:
                    self.arm_controller.disable()
                self.disable_walk(send_stop=True)
                self.ensure_motion_mode()
                zero_code = self.sdk_call(
                    "SetVelocity", 0.0, 0.0, 0.0, 0.30
                )
                if zero_code != 0:
                    raise RuntimeError(
                        f"zero velocity before Regular failed: {zero_code}"
                    )
                time.sleep(0.20)
                code = self.set_fsm_verified(
                    self.args.regular_fsm_id,
                    allowed_from=(FSM_LOCKED_STANDING, self.args.regular_fsm_id),
                )

            elif action == "running_mode":
                if self.arm_controller.snapshot()["enabled"]:
                    raise RuntimeError(
                        "disable raw arm control before entering Running; "
                        "simultaneous walking and raw arms require Regular FSM 501"
                    )
                # Verified on this robot/firmware: R2+A enters FSM 802.
                # Enter it only from Locked Standing. The transition is
                # confirmed with GetFsmId before any velocity is accepted.
                self.disable_walk(send_stop=True)
                zero_code = self.sdk_call(
                    "SetVelocity", 0.0, 0.0, 0.0, 0.30
                )
                if zero_code != 0:
                    raise RuntimeError(
                        f"zero velocity before Running failed: {zero_code}"
                    )
                time.sleep(0.30)
                code = self.set_fsm_verified(
                    FSM_RUNNING,
                    allowed_from=(FSM_LOCKED_STANDING, FSM_RUNNING),
                )

            elif action == "sit":
                self.disable_walk(send_stop=True)
                code = self.set_fsm_verified(
                    FSM_SEATED,
                    allowed_from=(FSM_LOCKED_STANDING, FSM_SEATED),
                )
                with self.state_lock:
                    self.armed = False

            elif action == "walk_enable":
                if args.get("confirm") != "WALK":
                    raise ValueError("walking requires confirm='WALK'")

                self.ensure_motion_mode()
                read_code, current = self.read_fsm()
                if read_code != 0 or current is None:
                    raise RuntimeError(
                        f"cannot read current FSM: code={read_code}"
                    )
                if self.args.movement_fsm_id < 0:
                    raise RuntimeError("velocity control is disabled")
                if not self.movement_fsm_allowed(current):
                    raise RuntimeError(
                        "walking requires a movement FSM; with raw arm control "
                        "enabled it requires Regular FSM 501; "
                        f"current FSM={current}"
                    )

                # Clear any stale locomotion command before taking control.
                zero_code = self.sdk_call(
                    "SetVelocity", 0.0, 0.0, 0.0, 0.30
                )
                if zero_code != 0:
                    raise RuntimeError(
                        f"initial zero velocity failed with code {zero_code}"
                    )
                time.sleep(0.20)

                # External SDK velocity control needs explicit ownership.
                code = self.sdk_call("SwitchToUserCtrl")
                if code != 0:
                    raise RuntimeError(
                        f"SwitchToUserCtrl failed with code {code}"
                    )
                time.sleep(0.40)

                read_code, current = self.read_fsm()
                if read_code != 0 or not self.movement_fsm_allowed(current):
                    raise RuntimeError(
                        "Movement FSM was lost after SwitchToUserCtrl; "
                        f"current FSM={current}, code={read_code}, "
                        "raw arm control permits walking only in Regular FSM 501"
                    )

                with self.state_lock:
                    self.walk_enabled = True

            elif action == "set_speed_tier":
                tier = str(args.get("tier", ""))
                if tier not in ("low", "high"):
                    raise ValueError("tier must be 'low' or 'high'")
                with self.state_lock:
                    self.speed_tier = tier
                code = 0

            else:
                raise ValueError(f"unsupported discrete action: {action}")

            self.set_result(action, code)
            return code, ""

        except Exception as exc:
            error = f"{type(exc).__name__}: {exc}"
            self.set_result(action, None, error)
            return -1, error

    def accept_velocity(self, args: dict[str, Any]) -> None:
        with self.state_lock:
            if not self.armed:
                raise PermissionError("robot control is not armed")
            if not self.walk_enabled:
                raise PermissionError(
                    "walking is not enabled; use walk_enable first"
                )
            if not self.movement_fsm_allowed(self.current_fsm):
                raise PermissionError(
                    "velocity requires one of FSM "
                    f"{sorted(MOVEMENT_FSMS)} and, with raw arm control, "
                    f"Regular FSM 501; current FSM={self.current_fsm}"
                )

            normalized = []
            for key in ("x", "y", "yaw"):
                value = float(args.get(key, 0.0))
                normalized.append(max(-1.0, min(1.0, value)))

            limits = self.velocity_limits()
            self.desired_velocity = (
                normalized[0] * limits["vx"],
                normalized[1] * limits["vy"],
                normalized[2] * limits["yaw"],
            )
            self.last_velocity_packet = time.monotonic()
            self.motion_active = any(
                abs(value) > 1e-4 for value in self.desired_velocity
            )
            self.last_action = "velocity"
            self.last_error = ""

    def enqueue_task(self, action: str, args: dict[str, Any]) -> CommandTask:
        task = CommandTask(action=action, args=args)
        priority = PRIORITY.get(action, 10)
        self.tasks.put_nowait((priority, next(self.task_counter), task))
        return task

    def send_reply(
        self,
        address: tuple[str, int],
        reply: dict[str, Any],
    ) -> None:
        try:
            self.sock.sendto(
                json.dumps(reply, separators=(",", ":")).encode(),
                address,
            )
        except OSError as exc:
            if not self.stop_event.is_set():
                print(f"[command] ACK send failed: {exc}", flush=True)

    def finish_discrete_request(
        self,
        address: tuple[str, int],
        key: tuple[str, int],
        seq: int,
        task: CommandTask,
    ) -> None:
        if not task.event.wait(timeout=self.args.command_wait_timeout):
            timeout_reply = self.make_reply(
                seq,
                False,
                error="command execution timeout",
            )
            self.send_reply(address, timeout_reply)

            # Keep waiting so the final result is cached and a retry with the
            # same sequence number cannot execute the command a second time.
            task.event.wait()
        if task.reply is None:
            final_reply = self.make_reply(
                seq,
                False,
                error="command completed without a reply",
            )
        else:
            final_reply = {
                "schema": SCHEMA_ACK,
                "seq": seq,
                **task.reply,
                "time_unix": time.time(),
                "state": self.snapshot(),
            }

        self.cache_put(key[0], key[1], final_reply)
        self.send_reply(address, final_reply)

        with self.pending_lock:
            if self.pending.get(key) is task:
                self.pending.pop(key, None)

    def network_loop(self) -> None:
        while not self.stop_event.is_set():
            try:
                raw, address = self.sock.recvfrom(8192)
            except socket.timeout:
                continue
            except OSError:
                if not self.stop_event.is_set():
                    raise
                break

            source_ip = address[0]
            seq = -1

            try:
                if len(raw) >= 8192:
                    raise ValueError("packet too large")

                packet = json.loads(raw.decode("utf-8"))
                if not isinstance(packet, dict):
                    raise ValueError("packet must be an object")

                seq, action, command_args = self.validate_packet(packet, source_ip)
                key = (source_ip, seq)

                cached = self.cache_get(source_ip, seq)
                if cached is not None:
                    self.send_reply(address, cached)
                    continue

                with self.state_lock:
                    self.last_source = source_ip
                    self.last_packet_time = time.monotonic()

                if action == "status":
                    reply = self.make_reply(seq, True, accepted=True)
                    self.cache_put(source_ip, seq, reply)
                    self.send_reply(address, reply)
                    continue

                if action == "arm_raw_set_targets":
                    with self.state_lock:
                        if not self.armed:
                            raise PermissionError("robot control is not armed")
                    targets = command_args.get("targets", {})
                    if not isinstance(targets, dict):
                        raise ValueError("targets must be an object")
                    self.arm_controller.set_targets(targets)
                    reply = self.make_reply(seq, True, accepted=True)
                    self.cache_put(source_ip, seq, reply)
                    self.send_reply(address, reply)
                    continue

                if action == "velocity":
                    self.accept_velocity(command_args)
                    reply = self.make_reply(seq, True, accepted=True)
                    self.cache_put(source_ip, seq, reply)
                    self.send_reply(address, reply)
                    continue

                with self.pending_lock:
                    task = self.pending.get(key)
                    if task is None:
                        task = self.enqueue_task(action, command_args)
                        self.pending[key] = task

                # Do not block the UDP receive loop while an SDK RPC runs.
                # This keeps DAMP/STOP packets responsive and lets the priority
                # queue place them ahead of pending non-emergency commands.
                threading.Thread(
                    target=self.finish_discrete_request,
                    args=(address, key, seq, task),
                    daemon=True,
                ).start()
                continue

            except Exception as exc:
                reply = self.make_reply(
                    seq,
                    False,
                    error=f"{type(exc).__name__}: {exc}",
                )
                self.send_reply(address, reply)

    def process_task(self, task: CommandTask) -> None:
        code, error = self.execute_discrete(task.action, task.args)
        task.reply = {
            "ok": code == 0 and not error,
            "accepted": True,
            "code": code,
        }
        if error:
            task.reply["error"] = error
        task.event.set()

    def control_loop(self) -> None:
        period = 1.0 / max(self.args.control_hz, 1.0)

        while not self.stop_event.is_set():
            cycle_start = time.monotonic()

            # Emergency/discrete commands are serialized through this one loop.
            for _ in range(8):
                try:
                    _, _, task = self.tasks.get_nowait()
                except queue.Empty:
                    break
                self.process_task(task)

            now = time.monotonic()
            if (
                now - self.last_fsm_poll
                >= 1.0 / max(self.args.fsm_poll_hz, 0.1)
            ):
                self.last_fsm_poll = now
                try:
                    self.read_fsm()
                except Exception as exc:
                    self.set_result(
                        "fsm_poll",
                        None,
                        f"{type(exc).__name__}: {exc}",
                    )

            should_stop = False
            velocity_to_send: tuple[float, float, float] | None = None

            with self.state_lock:
                armed = self.armed
                walk_enabled = self.walk_enabled
                active = self.motion_active
                last_rx = self.last_velocity_packet
                desired = self.desired_velocity
                movement_fsm_ok = self.movement_fsm_allowed(self.current_fsm)

                if active and (
                    not armed
                    or not walk_enabled
                    or not movement_fsm_ok
                    or not last_rx
                    or now - last_rx > self.args.watchdog_timeout
                ):
                    self.motion_active = False
                    self.desired_velocity = (0.0, 0.0, 0.0)
                    should_stop = True
                elif (
                    armed
                    and active
                    and now - self.last_velocity_send
                    >= 1.0 / max(self.args.velocity_send_hz, 1.0)
                ):
                    velocity_to_send = desired
                    self.last_velocity_send = now

            if should_stop:
                try:
                    code = self.sdk_call("StopMove")
                    self.set_result("watchdog_stop", code)
                    print("[command] velocity watchdog -> StopMove", flush=True)
                except Exception as exc:
                    self.set_result(
                        "watchdog_stop",
                        None,
                        f"{type(exc).__name__}: {exc}",
                    )

            if velocity_to_send is not None:
                try:
                    vx, vy, yaw = velocity_to_send
                    with self.sdk_lock:
                        code = self.sdk_code(
                            self.client.SetVelocity(
                                vx,
                                vy,
                                yaw,
                                self.args.velocity_duration,
                            )
                        )
                    self.set_result("velocity", code)
                except Exception as exc:
                    self.clear_velocity()
                    self.set_result(
                        "velocity",
                        None,
                        f"{type(exc).__name__}: {exc}",
                    )

            elapsed = time.monotonic() - cycle_start
            self.stop_event.wait(max(0.0, period - elapsed))

        # Complete queued HTTP/UDP callers during shutdown.
        while True:
            try:
                _, _, task = self.tasks.get_nowait()
            except queue.Empty:
                break
            task.reply = {
                "ok": False,
                "accepted": False,
                "code": -1,
                "error": "receiver is shutting down",
            }
            task.event.set()

    def run(self) -> None:
        network_thread = threading.Thread(
            target=self.network_loop,
            name="command-network",
            daemon=True,
        )
        control_thread = threading.Thread(
            target=self.control_loop,
            name="command-control",
            daemon=True,
        )
        network_thread.start()
        control_thread.start()

        while not self.stop_event.wait(0.5):
            pass

        try:
            self.sock.close()
        except OSError:
            pass

        network_thread.join(timeout=2.0)
        control_thread.join(timeout=2.0)

        try:
            self.sdk_call("StopMove")
            if self.args.damp_on_exit:
                self.sdk_call("Damp")
        except Exception as exc:
            print(f"[command] shutdown safety command failed: {exc}", flush=True)

    def stop(self) -> None:
        self.stop_event.set()


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser()
    parser.add_argument("--dds-iface", required=True)
    parser.add_argument("--domain-id", type=int, default=0)
    parser.add_argument("--listen-ip", default="0.0.0.0")
    parser.add_argument("--port", type=int, default=5009)
    parser.add_argument("--allowed-ip", default="192.168.124.100")
    parser.add_argument("--token", default="")
    parser.add_argument("--sdk-timeout", type=float, default=1.0)
    parser.add_argument("--command-wait-timeout", type=float, default=4.0)

    parser.add_argument("--control-hz", type=float, default=20.0)
    parser.add_argument("--velocity-send-hz", type=float, default=10.0)
    parser.add_argument("--velocity-duration", type=float, default=0.20)
    parser.add_argument("--watchdog-timeout", type=float, default=0.35)

    parser.add_argument("--motion-switcher-timeout", type=float, default=5.0)
    parser.add_argument("--motion-mode", default="ai")
    parser.add_argument("--motion-mode-settle", type=float, default=1.0)
    parser.add_argument("--fsm-poll-hz", type=float, default=5.0)
    parser.add_argument("--fsm-verify-timeout", type=float, default=2.5)
    parser.add_argument("--fsm-verify-interval", type=float, default=0.10)

    # Movement FSMs enabled by this receiver:
    #   FSM 501 = Regular
    #   FSM 802 = Running / locomotion
    # --movement-fsm-id remains as the master enable/disable switch.
    parser.add_argument("--movement-fsm-id", type=int, default=802)
    parser.add_argument("--regular-fsm-id", type=int, default=501)

    # Robot-side speed caps. Browser commands are normalized to [-1, 1].
    parser.add_argument("--low-vx", type=float, default=0.80)
    parser.add_argument("--low-vy", type=float, default=0.80)
    parser.add_argument("--low-yaw", type=float, default=0.80)
    parser.add_argument("--high-vx", type=float, default=0.80)
    parser.add_argument("--high-vy", type=float, default=0.80)
    parser.add_argument("--high-yaw", type=float, default=0.80)

    parser.add_argument("--arm-control-hz", type=float, default=50.0)
    parser.add_argument("--arm-weight-rate", type=float, default=0.35,
                        help="arm_sdk ownership ramp per second")
    parser.add_argument("--arm-joint-speed", type=float, default=0.50,
                        help="maximum raw arm joint speed in rad/s")
    parser.add_argument("--arm-kp", type=float, default=60.0)
    parser.add_argument("--arm-kd", type=float, default=1.5)
    parser.add_argument("--waist-joint-speed", type=float, default=0.20,
                        help="maximum commanded waist joint speed in rad/s")
    parser.add_argument("--waist-kp", type=float, default=200.0)
    parser.add_argument("--waist-kd", type=float, default=5.0)

    parser.add_argument("--damp-on-exit", action="store_true")
    return parser.parse_args()


def main() -> int:
    args = parse_args()
    receiver = G1CommandReceiver(args)

    def request_stop(_signum, _frame):
        receiver.stop()

    signal.signal(signal.SIGINT, request_stop)
    signal.signal(signal.SIGTERM, request_stop)

    receiver.run()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
