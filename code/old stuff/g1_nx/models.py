"""Small data structures used by the command queue."""
from __future__ import annotations
from dataclasses import dataclass, field
import threading
from typing import Any

class CommandTask:
    action: str
    args: dict[str, Any]
    event: threading.Event = field(default_factory=threading.Event)
    reply: dict[str, Any] | None = None

