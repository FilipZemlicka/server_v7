"""Thread-safe shared in-memory state for telemetry and media."""
from __future__ import annotations
import queue
import threading
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
WEB_ROOT = ROOT / "web"
CLIENTS: set[queue.Queue] = set()
CLIENTS_LOCK = threading.Lock()
LATEST = {
    "camera": None, "lidar": None, "rgbd": None,
    "streams": {"lidar": False, "rgbd": False, "camera": False},
}
LATEST_LOCK = threading.Lock()
LATEST_ROBOT_STATE = {"motor_q": {}, "received_monotonic": 0.0}
