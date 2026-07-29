"""Thread-safe UDP request/ACK client for the NX receiver."""
from __future__ import annotations
import json
import socket
import threading
import time
from .constants import ROBOT_ACTIONS

class RobotCommandClient:
    """Thread-safe UDP request/ACK client for the NX command receiver."""

    def __init__(
        self,
        target: tuple[str, int],
        token: str,
        timeout: float = 0.25,
        retries: int = 2,
    ):
        self.target = target
        self.token = token
        self.timeout = timeout
        self.retries = retries
        self.lock = threading.Lock()
        self.sequence = int(time.time() * 1000) & 0x7FFFFFFF
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.settimeout(timeout)

    def close(self) -> None:
        try:
            self.sock.close()
        except OSError:
            pass

    def next_seq(self) -> int:
        self.sequence = (self.sequence + 1) & 0x7FFFFFFF
        return self.sequence

    def send(self, action: str, args: dict | None = None) -> dict:
        if action not in ROBOT_ACTIONS:
            return {"ok": False, "error": f"unsupported action: {action}"}

        args = dict(args or {})
        if action in ("velocity", "arm_raw_set_targets"):
            ttl_ms = 550
        elif action in ("damp", "stop", "disarm", "zero_torque", "walk_disable"):
            ttl_ms = 2000
        else:
            ttl_ms = 3500

        with self.lock:
            seq = self.next_seq()
            packet = {
                "schema": "g1_robot_command_v1",
                "seq": seq,
                "action": action,
                "args": args,
                "time_unix": time.time(),
                "ttl_ms": ttl_ms,
                "token": self.token,
            }
            encoded = json.dumps(
                packet,
                separators=(",", ":"),
                allow_nan=False,
            ).encode("utf-8")

            started = time.monotonic()
            last_error = ""

            for attempt in range(self.retries + 1):
                try:
                    self.sock.sendto(encoded, self.target)
                    deadline = time.monotonic() + self.timeout

                    while time.monotonic() < deadline:
                        raw, address = self.sock.recvfrom(16384)
                        if address[0] != self.target[0]:
                            continue

                        reply = json.loads(raw.decode("utf-8"))
                        if (
                            reply.get("schema") != "g1_robot_command_ack_v1"
                            or reply.get("seq") != seq
                        ):
                            continue

                        reply["_web"] = {
                            "latency_ms": round(
                                (time.monotonic() - started) * 1000.0,
                                1,
                            ),
                            "attempt": attempt + 1,
                            "target": f"{self.target[0]}:{self.target[1]}",
                        }
                        return reply

                except socket.timeout:
                    last_error = "ACK timeout"
                except Exception as exc:
                    last_error = f"{type(exc).__name__}: {exc}"

            return {
                "ok": False,
                "accepted": False,
                "error": (
                    f"robot command receiver {self.target[0]}:"
                    f"{self.target[1]} did not acknowledge"
                    + (f" ({last_error})" if last_error else "")
                ),
                "_web": {
                    "latency_ms": round(
                        (time.monotonic() - started) * 1000.0,
                        1,
                    ),
                    "attempt": self.retries + 1,
                },
            }

