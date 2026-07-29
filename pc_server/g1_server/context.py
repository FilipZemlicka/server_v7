"""Runtime dependency container passed to the HTTP layer."""
from dataclasses import dataclass
from typing import Any

@dataclass
class AppContext:
    robot_client: Any
    ik_solver: Any
    collision_guard: Any
    control_targets: dict
    external_control: Any = None
