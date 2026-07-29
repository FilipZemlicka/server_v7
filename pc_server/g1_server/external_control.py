"""Exclusive, watchdog-protected control sessions for policies and trajectories."""
from __future__ import annotations

import secrets
import threading
import time
from typing import Any


MODES = {
    "locked_arms": {
        "label": "Ruce v locked standing",
        "fsm": 4,
        "velocity": False,
        "waist_owner": "arm_sdk_hold",
    },
    "balanced_arms": {
        "label": "Ruce při stání / balancování",
        "fsm": 501,
        "velocity": False,
        "waist_owner": "locomotion",
    },
    "walking_arms": {
        "label": "Ruce a směr chůze",
        "fsm": 501,
        "velocity": True,
        "waist_owner": "locomotion",
    },
}


class ExternalControlManager:
    """Own one external control lease and route commands through existing guards."""

    def __init__(self, robot_client, ik_solver, timeout_s: float = 3.0):
        self.robot_client = robot_client
        self.ik_solver = ik_solver
        self.timeout_s = max(0.4, float(timeout_s))
        self.lock = threading.RLock()
        self.session_id: str | None = None
        self.mode: str | None = None
        self.self_collision = True
        self.last_heartbeat = 0.0
        self.last_error = ""
        self.last_command = "idle"
        self.stop_event = threading.Event()
        self.monitor = threading.Thread(
            target=self._monitor_loop,
            name="external-control-watchdog",
            daemon=True,
        )
        self.monitor.start()

    def status(self, include_session: bool = False) -> dict[str, Any]:
        with self.lock:
            age = (
                time.monotonic() - self.last_heartbeat
                if self.session_id else None
            )
            result = {
                "available": self.robot_client is not None,
                "enabled": self.session_id is not None,
                "mode": self.mode,
                "modes": MODES,
                "self_collision": self.self_collision,
                "heartbeat_age_s": age,
                "timeout_s": self.timeout_s,
                "last_command": self.last_command,
                "last_error": self.last_error,
            }
            if include_session and self.session_id:
                result["session_id"] = self.session_id
            return result

    @staticmethod
    def _require_ok(reply: dict, description: str) -> dict:
        if not reply.get("ok"):
            raise RuntimeError(
                f"{description}: {reply.get('error', 'robot rejected command')}"
            )
        return reply

    def enable(self, mode: str, self_collision: bool = True) -> dict[str, Any]:
        if mode not in MODES:
            raise ValueError(f"unknown external control mode: {mode}")
        with self.lock:
            if self.session_id:
                raise RuntimeError("external control is already owned by another session")

            state_reply = self._require_ok(self.robot_client.send("status"), "status")
            state = state_reply.get("state", {})
            expected_fsm = MODES[mode]["fsm"]
            if state.get("current_fsm") != expected_fsm:
                raise RuntimeError(
                    f"{mode} requires FSM {expected_fsm}; "
                    f"current FSM={state.get('current_fsm')}. "
                    "Prepare the posture in Locomotion first"
                )

            if not state.get("armed"):
                self._require_ok(
                    self.robot_client.send("arm", {"confirm": "ARM"}),
                    "arming",
                )

            if mode == "walking_arms":
                if not state.get("walk_enabled"):
                    self._require_ok(
                        self.robot_client.send("walk_enable", {"confirm": "WALK"}),
                        "enabling walk",
                    )
            elif state.get("walk_enabled"):
                self._require_ok(
                    self.robot_client.send("walk_disable"),
                    "disabling walk",
                )

            self._require_ok(
                self.robot_client.send(
                    "arm_raw_enable", {"confirm": "RAW_ARMS"}
                ),
                "enabling arms",
            )
            self.session_id = secrets.token_urlsafe(24)
            self.mode = mode
            self.self_collision = bool(self_collision)
            self.last_heartbeat = time.monotonic()
            self.last_command = "enabled"
            self.last_error = ""
            return self.status(include_session=True)

    def _validate_session(self, session_id: str) -> None:
        if not self.session_id or not secrets.compare_digest(
            str(session_id), self.session_id
        ):
            raise PermissionError("invalid or expired external control session")

    def heartbeat(self, session_id: str) -> dict[str, Any]:
        with self.lock:
            self._validate_session(session_id)
            self.last_heartbeat = time.monotonic()
            return self.status()

    def robot_state(self, session_id: str) -> dict[str, Any]:
        """Return the NX state while also refreshing the external lease."""
        with self.lock:
            self._validate_session(session_id)
            self.last_heartbeat = time.monotonic()
            reply = self._require_ok(
                self.robot_client.send("status"),
                "reading robot state",
            )
            return {
                "ok": True,
                "mode": self.mode,
                "state": reply.get("state", {}),
            }

    def configure(
        self, session_id: str, *, self_collision: bool
    ) -> dict[str, Any]:
        with self.lock:
            self._validate_session(session_id)
            self.self_collision = bool(self_collision)
            self.last_heartbeat = time.monotonic()
            self.last_command = "configure"
            return self.status()

    def command(
        self,
        session_id: str,
        *,
        arms: dict[str, Any] | None = None,
        velocity: dict[str, Any] | None = None,
    ) -> dict[str, Any]:
        with self.lock:
            self._validate_session(session_id)
            self.last_heartbeat = time.monotonic()
            mode = self.mode
            collision_enabled = self.self_collision

            result: dict[str, Any] = {"ok": True, "mode": mode}
            if arms is not None:
                if not isinstance(arms, dict):
                    raise ValueError("arms must be an object of joint targets")
                safe_targets = arms
                collision = None
                if collision_enabled:
                    if self.ik_solver is None:
                        raise RuntimeError("IK model is required for self-collision")
                    safe_targets, collision = self.ik_solver.collision_filter_targets(arms)
                    if collision.get("available") and not collision.get("accepted", True):
                        raise RuntimeError(
                            collision.get("message", "self-collision blocked")
                        )
                result["arms"] = self._require_ok(
                    self.robot_client.send(
                        "arm_raw_set_targets", {"targets": safe_targets}
                    ),
                    "arm command",
                )
                result["safe_targets"] = safe_targets
                result["collision"] = collision

            if velocity is not None:
                if mode != "walking_arms":
                    raise PermissionError(
                        "velocity is available only in walking_arms mode"
                    )
                if not isinstance(velocity, dict):
                    raise ValueError("velocity must be an object")
                values = {
                    key: max(-1.0, min(1.0, float(velocity.get(key, 0.0))))
                    for key in ("x", "y", "yaw")
                }
                result["velocity"] = self._require_ok(
                    self.robot_client.send("velocity", values),
                    "velocity command",
                )

            self.last_command = "command"
            self.last_error = ""
            return result

    def disable(self, session_id: str | None = None, *, expired=False) -> dict:
        with self.lock:
            if session_id is not None:
                self._validate_session(session_id)
            if not self.session_id:
                return self.status()

            errors = []
            for action in ("stop", "walk_disable", "arm_raw_disable"):
                reply = self.robot_client.send(action)
                if not reply.get("ok"):
                    errors.append(f"{action}: {reply.get('error', 'failed')}")
            self.session_id = None
            self.mode = None
            self.last_heartbeat = 0.0
            self.last_command = "watchdog_release" if expired else "disabled"
            self.last_error = "; ".join(errors)
            return self.status()

    def _monitor_loop(self) -> None:
        while not self.stop_event.wait(0.1):
            with self.lock:
                expired = bool(
                    self.session_id
                    and time.monotonic() - self.last_heartbeat > self.timeout_s
                )
            if expired:
                try:
                    self.disable(expired=True)
                except Exception as exc:
                    with self.lock:
                        self.last_error = f"{type(exc).__name__}: {exc}"

    def close(self) -> None:
        self.stop_event.set()
        try:
            self.disable()
        finally:
            self.monitor.join(timeout=1.0)
