#!/usr/bin/env python3
"""Dedicated low-latency self-collision process for Unitree G1."""

from __future__ import annotations

import multiprocessing as mp
import threading
import traceback
from pathlib import Path
from typing import Any, Iterable, Sequence


class SelfCollisionProcessError(RuntimeError):
    pass


def _worker_main(connection, settings: dict[str, Any]) -> None:
    try:
        from .self_collision_guard import G1SelfCollisionGuard

        guard = G1SelfCollisionGuard(
            settings["urdf_path"],
            security_margin_m=settings["security_margin_m"],
            path_samples=settings["path_samples"],
            binary_iterations=settings["binary_iterations"],
            adjacent_joint_depth=settings["adjacent_joint_depth"],
            ignored_pairs=settings.get("ignored_pairs", ()),
        )
        connection.send({"type": "ready", "status": guard.status()})
    except Exception as exc:
        connection.send({
            "type": "startup_error",
            "error": f"{type(exc).__name__}: {exc}",
            "traceback": traceback.format_exc(),
        })
        connection.close()
        return

    while True:
        try:
            request = connection.recv()
        except EOFError:
            break

        request_id = request.get("id")
        action = request.get("action")

        try:
            if action == "shutdown":
                connection.send({"id": request_id, "ok": True})
                break

            if action == "status":
                connection.send({
                    "id": request_id,
                    "ok": True,
                    "status": guard.status(),
                })
                continue

            if action == "check":
                info = guard.check(request["q"])
                connection.send({
                    "id": request_id,
                    "ok": True,
                    "collision": info.to_dict(),
                })
                continue

            if action == "filter_motion":
                requested_samples = request.get("path_samples")
                requested_binary = request.get("binary_iterations")
                original_samples = guard.path_samples
                original_binary = guard.binary_iterations
                if requested_samples is not None:
                    guard.path_samples = max(1, int(requested_samples))
                if requested_binary is not None:
                    guard.binary_iterations = max(0, int(requested_binary))
                try:
                    result = guard.filter_motion(
                        request["q_start"],
                        request["q_requested"],
                    )
                finally:
                    guard.path_samples = original_samples
                    guard.binary_iterations = original_binary

                payload = result.to_dict()
                payload["q_safe"] = [float(v) for v in result.q_safe]
                connection.send({
                    "id": request_id,
                    "ok": True,
                    "result": payload,
                })
                continue

            raise ValueError(f"unsupported worker action: {action}")

        except Exception as exc:
            connection.send({
                "id": request_id,
                "ok": False,
                "error": f"{type(exc).__name__}: {exc}",
                "traceback": traceback.format_exc(),
            })

    connection.close()


class SelfCollisionProcessClient:
    """Synchronous client with separate preview and execution fidelity."""

    def __init__(
        self,
        urdf_path: str | Path,
        *,
        security_margin_m: float = 0.0,
        path_samples: int = 6,
        preview_path_samples: int = 2,
        binary_iterations: int = 5,
        preview_binary_iterations: int = 2,
        adjacent_joint_depth: int = 1,
        ignored_pairs: Iterable[Sequence[str]] = (),
        startup_timeout_s: float = 30.0,
        request_timeout_s: float = 0.5,
    ) -> None:
        self.lock = threading.Lock()
        self.sequence = 0
        self.request_timeout_s = float(request_timeout_s)
        self.preview_path_samples = max(1, int(preview_path_samples))
        self.full_path_samples = max(1, int(path_samples))
        self.preview_binary_iterations = max(0, int(preview_binary_iterations))
        self.full_binary_iterations = max(0, int(binary_iterations))
        self.available = False
        self.error = ""
        self._status: dict[str, Any] = {}

        context = mp.get_context("spawn")
        parent, child = context.Pipe(duplex=True)
        self.connection = parent
        settings = {
            "urdf_path": str(Path(urdf_path).expanduser().resolve()),
            "security_margin_m": float(security_margin_m),
            "path_samples": self.full_path_samples,
            "binary_iterations": self.full_binary_iterations,
            "adjacent_joint_depth": int(adjacent_joint_depth),
            "ignored_pairs": [list(pair) for pair in ignored_pairs],
        }

        self.process = context.Process(
            target=_worker_main,
            args=(child, settings),
            name="g1-fast-self-collision",
            daemon=True,
        )
        self.process.start()
        child.close()

        if not self.connection.poll(startup_timeout_s):
            self.error = "collision worker startup timeout"
            self.close(force=True)
            return

        message = self.connection.recv()
        if message.get("type") != "ready":
            self.error = message.get("error", "collision worker failed to start")
            self.close(force=True)
            return

        self._status = dict(message.get("status", {}))
        self.available = bool(self._status.get("available"))
        self.error = str(self._status.get("error", ""))

    def _request(self, action: str, **payload) -> dict[str, Any]:
        if not self.available:
            raise SelfCollisionProcessError(
                self.error or "collision worker unavailable"
            )

        with self.lock:
            if not self.process.is_alive():
                self.available = False
                raise SelfCollisionProcessError("collision worker process stopped")

            self.sequence += 1
            request_id = self.sequence
            self.connection.send({
                "id": request_id,
                "action": action,
                **payload,
            })

            if not self.connection.poll(self.request_timeout_s):
                raise SelfCollisionProcessError(
                    f"collision worker timeout after "
                    f"{self.request_timeout_s:.3f}s"
                )

            response = self.connection.recv()
            if response.get("id") != request_id:
                raise SelfCollisionProcessError(
                    "collision worker response id mismatch"
                )
            if not response.get("ok"):
                raise SelfCollisionProcessError(
                    response.get("error", "collision worker error")
                )
            return response

    def status(self) -> dict[str, Any]:
        value = dict(self._status)
        value.update({
            "available": self.available and self.process.is_alive(),
            "error": self.error,
            "process_pid": self.process.pid,
            "process_alive": self.process.is_alive(),
            "preview_path_samples": self.preview_path_samples,
            "full_path_samples": self.full_path_samples,
            "preview_binary_iterations": self.preview_binary_iterations,
            "full_binary_iterations": self.full_binary_iterations,
        })
        return value

    def filter_motion(
        self,
        q_start,
        q_requested,
        *,
        preview: bool = False,
    ) -> dict[str, Any]:
        response = self._request(
            "filter_motion",
            q_start=[float(v) for v in q_start],
            q_requested=[float(v) for v in q_requested],
            path_samples=(
                self.preview_path_samples
                if preview
                else self.full_path_samples
            ),
            binary_iterations=(
                self.preview_binary_iterations
                if preview
                else self.full_binary_iterations
            ),
        )
        return response["result"]

    def check(self, q) -> dict[str, Any]:
        return self._request(
            "check",
            q=[float(v) for v in q],
        )["collision"]

    def close(self, *, force: bool = False) -> None:
        process = getattr(self, "process", None)
        connection = getattr(self, "connection", None)

        if process is None:
            return

        if process.is_alive() and not force:
            try:
                with self.lock:
                    self.sequence += 1
                    connection.send({
                        "id": self.sequence,
                        "action": "shutdown",
                    })
                    if connection.poll(1.0):
                        connection.recv()
            except Exception:
                pass
            process.join(timeout=2.0)

        if process.is_alive():
            process.terminate()
            process.join(timeout=2.0)

        try:
            connection.close()
        except Exception:
            pass

        self.available = False


if __name__ == "__main__":
    raise SystemExit(
        "This module is started by g1_udp_web_server_v5.py"
    )

