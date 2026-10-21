"""Independent rt/arm_sdk upper-body controller."""
from __future__ import annotations

import argparse
import threading
import time
from typing import Any, Callable

from unitree_sdk2py.core.channel import ChannelPublisher, ChannelSubscriber
from unitree_sdk2py.idl.default import unitree_hg_msg_dds__LowCmd_
from unitree_sdk2py.idl.unitree_hg.msg.dds_ import LowCmd_, LowState_
from unitree_sdk2py.utils.crc import CRC

from .constants import ARM_JOINTS, WAIST_JOINTS, WAIST_LIMITS, ARM_WEIGHT_INDEX

class G1RawArmController:
    """Independent upper-body controller using Unitree's rt/arm_sdk topic."""

    def __init__(
        self,
        args: argparse.Namespace,
        stop_event: threading.Event,
        walking_active_callback,
    ):
        self.args = args
        self.stop_event = stop_event
        self.walking_active_callback = walking_active_callback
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
        walking_active = bool(self.walking_active_callback())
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
                "walking_compatible": True,
                "walking_active": walking_active,
                "waist_control_active": not walking_active or bool(self.waist_target_q),
                "waist_owner": (
                    "arm_sdk_targets" if self.waist_target_q
                    else "locomotion" if walking_active else "arm_sdk_hold"
                ),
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
        # Read locomotion state before taking the arm-controller lock.
        # This preserves a consistent lock order and prevents deadlocks with
        # status snapshots, which read receiver state before arm state.
        walking_active = bool(self.walking_active_callback())

        with self.lock:
            if not self.output_q or not self.latest_q:
                return

            weight_step = self.args.arm_weight_rate * dt
            if self.weight < self.target_weight:
                self.weight = min(
                    self.target_weight,
                    self.weight + weight_step,
                )
            elif self.weight > self.target_weight:
                self.weight = max(
                    self.target_weight,
                    self.weight - weight_step,
                )

            # Continue publishing while ownership is nonzero or raw mode is
            # enabled. The ownership weight applies to the arm SDK channel.
            if self.weight <= 0.0 and not self.enabled:
                return

            max_delta = self.args.arm_joint_speed * dt
            for name in ARM_JOINTS:
                current = self.output_q.get(name, self.latest_q[name])
                desired = self.command_q.get(name, current)
                delta = max(
                    -max_delta,
                    min(max_delta, desired - current),
                )
                self.output_q[name] = current + delta

            # Uncommanded waist axes keep their existing hold behavior.
            waist_delta = self.args.waist_joint_speed * dt
            for name, desired in self.waist_target_q.items():
                current = self.waist_hold_q[name]
                delta = max(-waist_delta, min(waist_delta, desired - current))
                self.waist_hold_q[name] = current + delta

            output = dict(self.output_q)
            waist_output = dict(
                self.waist_hold_q or self.latest_waist_q
            )
            waist_commanded = set(self.waist_target_q)
            weight = self.weight

        self.msg.motor_cmd[ARM_WEIGHT_INDEX].q = weight

        for name, index in WAIST_JOINTS.items():
            motor = self.msg.motor_cmd[index]
            if walking_active and name not in waist_commanded:
                # Preserve locomotion ownership unless explicitly commanded.
                motor.mode = 0
                motor.q = 0.0
                motor.dq = 0.0
                motor.tau = 0.0
                motor.kp = 0.0
                motor.kd = 0.0
            elif name in waist_output:
                motor.mode = 1
                motor.q = waist_output[name]
                motor.dq = 0.0
                motor.tau = 0.0
                motor.kp = self.args.waist_kp
                motor.kd = self.args.waist_kd

        # Arms remain controlled in both standing and walking states.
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

