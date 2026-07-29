#!/usr/bin/env python3
"""Fast arm-only self-collision guard for Unitree G1.

The collision URDF should contain only conservative primitive collision shapes.
This guard intentionally uses binary collision tests with early exit instead of
computing the minimum mesh distance for every pair.

Checked groups:
  * left arm  <-> torso/head/pelvis
  * right arm <-> torso/head/pelvis
  * left arm  <-> right arm

Not checked:
  * legs
  * body <-> body
  * same-side arm <-> arm
  * adjacent kinematic links

Safety clearance is represented by oversized primitive geometry in the reduced
collision URDF. This module is a software safety layer, not a certified safety
system.
"""

from __future__ import annotations

import threading
from dataclasses import asdict, dataclass
from pathlib import Path
from typing import Iterable, Sequence


@dataclass(frozen=True)
class CollisionInfo:
    safe: bool
    pair: tuple[str, str] | None
    checked_pairs: int
    message: str = ""

    def to_dict(self) -> dict:
        value = asdict(self)
        if self.pair is not None:
            value["pair"] = list(self.pair)
        # Kept for compatibility with the existing GUI/server payload.
        value["minimum_distance_m"] = None if self.safe else 0.0
        return value


@dataclass(frozen=True)
class CollisionFilterResult:
    accepted: bool
    limited: bool
    q_safe: object
    requested: CollisionInfo
    result: CollisionInfo
    fraction: float
    message: str = ""

    def to_dict(self) -> dict:
        return {
            "accepted": self.accepted,
            "limited": self.limited,
            "fraction": self.fraction,
            "message": self.message,
            "requested": self.requested.to_dict(),
            "result": self.result.to_dict(),
        }


class G1SelfCollisionGuard:
    """Pinocchio/HPP-FCL guard optimized for arm-only primitive collision."""

    DEFAULT_LEFT_ARM_TOKENS = (
    "left_shoulder_yaw_link",
    "left_elbow_link",
    "left_wrist_yaw_link",
    )

    DEFAULT_RIGHT_ARM_TOKENS = (
        "right_shoulder_yaw_link",
        "right_elbow_link",
        "right_wrist_yaw_link",
    )

    DEFAULT_BODY_TOKENS = (
        "torso_link",
        "head_link",
        "pelvis_contour_link",
    )

    def __init__(
        self,
        urdf_path: str | Path,
        *,
        security_margin_m: float = 0.0,
        path_samples: int = 6,
        binary_iterations: int = 5,
        adjacent_joint_depth: int = 1,
        ignored_pairs: Iterable[Sequence[str]] = (),
        left_arm_tokens: Sequence[str] = DEFAULT_LEFT_ARM_TOKENS,
        right_arm_tokens: Sequence[str] = DEFAULT_RIGHT_ARM_TOKENS,
        body_tokens: Sequence[str] = DEFAULT_BODY_TOKENS,
    ) -> None:
        if path_samples < 1:
            raise ValueError("path_samples must be at least 1")
        if binary_iterations < 0:
            raise ValueError("binary_iterations must be non-negative")

        self.lock = threading.RLock()
        self.available = False
        self.error = ""
        self.urdf_path = str(Path(urdf_path).expanduser().resolve())
        # Kept only for status/config compatibility. Margin is baked into
        # primitive sizes and is therefore not evaluated with computeDistance.
        self.security_margin_m = float(security_margin_m)
        self.path_samples = int(path_samples)
        self.binary_iterations = int(binary_iterations)
        self.adjacent_joint_depth = int(adjacent_joint_depth)

        self.left_arm_tokens = tuple(v.lower() for v in left_arm_tokens)
        self.right_arm_tokens = tuple(v.lower() for v in right_arm_tokens)
        self.body_tokens = tuple(v.lower() for v in body_tokens)
        self.ignored_pairs = {
            frozenset((str(pair[0]), str(pair[1])))
            for pair in ignored_pairs
            if len(pair) == 2
        }

        self.pin = None
        self.np = None
        self.model = None
        self.data = None
        self.geom_model = None
        self.geom_data = None
        self.active_pair_indices: list[int] = []
        self.pair_names: dict[int, tuple[str, str]] = {}

        try:
            import numpy as np
            import pinocchio as pin

            self.np = np
            self.pin = pin
            urdf = Path(self.urdf_path)

            self.model = pin.buildModelFromUrdf(str(urdf))
            self.data = self.model.createData()
            self.geom_model = pin.buildGeomFromUrdf(
                self.model,
                str(urdf),
                pin.GeometryType.COLLISION,
            )
            self.geom_model.addAllCollisionPairs()
            self.geom_data = pin.GeometryData(self.geom_model)
            self._select_active_pairs()

            if not self.active_pair_indices:
                raise RuntimeError(
                    "no arm/body collision pairs remained; check collision names "
                    "in the reduced URDF"
                )
            self.available = True
        except Exception as exc:
            self.error = f"{type(exc).__name__}: {exc}"

    def status(self) -> dict:
        return {
            "available": self.available,
            "error": self.error,
            "urdf": self.urdf_path,
            "backend": "primitive_binary_early_exit",
            "security_margin_m": self.security_margin_m,
            "margin_mode": "inflated_collision_primitives",
            "path_samples": self.path_samples,
            "binary_iterations": self.binary_iterations,
            "collision_objects": (
                len(self.geom_model.geometryObjects) if self.geom_model is not None else 0
            ),
            "active_pairs": len(self.active_pair_indices),
            "active_pair_names": [
                list(self.pair_names[index]) for index in self.active_pair_indices
            ],
        }

    @staticmethod
    def _matches(name: str, tokens: Sequence[str]) -> bool:
        lowered = name.lower()
        return any(token in lowered for token in tokens)

    def _group(self, name: str) -> str | None:
        if self._matches(name, self.left_arm_tokens):
            return "left"
        if self._matches(name, self.right_arm_tokens):
            return "right"
        if self._matches(name, self.body_tokens):
            return "body"
        return None

    def _joint_is_near(self, first: int, second: int) -> bool:
        if first == second:
            return True
        if first <= 0 or second <= 0:
            return False

        def ancestors(joint_id: int, depth: int) -> set[int]:
            values = {joint_id}
            current = joint_id
            for _ in range(depth):
                current = int(self.model.parents[current])
                values.add(current)
                if current == 0:
                    break
            return values

        return bool(
            ancestors(first, self.adjacent_joint_depth)
            & ancestors(second, self.adjacent_joint_depth)
        )

    def _select_active_pairs(self) -> None:
        self.active_pair_indices.clear()
        self.pair_names.clear()

        for index, pair in enumerate(self.geom_model.collisionPairs):
            first = self.geom_model.geometryObjects[pair.first]
            second = self.geom_model.geometryObjects[pair.second]
            names = (str(first.name), str(second.name))
            first_group = self._group(names[0])
            second_group = self._group(names[1])

            # Only arm-body or left-arm/right-arm.
            relevant = (
                {first_group, second_group} == {"left", "body"}
                or {first_group, second_group} == {"right", "body"}
                or {first_group, second_group} == {"left", "right"}
            )
            if not relevant:
                continue
            if frozenset(names) in self.ignored_pairs:
                continue
            if self._joint_is_near(int(first.parentJoint), int(second.parentJoint)):
                continue

            self.active_pair_indices.append(index)
            self.pair_names[index] = names

        active = getattr(self.geom_data, "activeCollisionPairs", None)
        if active is not None:
            selected = set(self.active_pair_indices)
            for index in range(len(active)):
                active[index] = index in selected

    def check(self, q) -> CollisionInfo:
        if not self.available:
            raise RuntimeError(self.error or "self-collision guard is unavailable")

        with self.lock:
            q = self.np.asarray(q, dtype=float).reshape(-1)
            if q.size != self.model.nq or not self.np.all(self.np.isfinite(q)):
                raise ValueError(f"q must contain {self.model.nq} finite values")

            self.pin.forwardKinematics(self.model, self.data, q)
            self.pin.updateGeometryPlacements(
                self.model,
                self.data,
                self.geom_model,
                self.geom_data,
                q,
            )

            checked = 0
            for index in self.active_pair_indices:
                checked += 1
                collided = bool(
                    self.pin.computeCollision(
                        self.geom_model,
                        self.geom_data,
                        index,
                    )
                )
                if collided:
                    pair = self.pair_names[index]
                    return CollisionInfo(
                        safe=False,
                        pair=pair,
                        checked_pairs=checked,
                        message=f"collision: {pair[0]} <-> {pair[1]}",
                    )

            return CollisionInfo(
                safe=True,
                pair=None,
                checked_pairs=checked,
                message="safe",
            )

    def filter_motion(self, q_start, q_requested) -> CollisionFilterResult:
        """Clip a joint-space segment at the last collision-free configuration.

        Starting from a colliding pose is handled explicitly:
          * any directly safe target is accepted, allowing escape;
          * otherwise the request is rejected instead of moving deeper.
        """
        if not self.available:
            raise RuntimeError(self.error or "self-collision guard is unavailable")

        with self.lock:
            q0 = self.np.asarray(q_start, dtype=float).copy()
            q1 = self.np.asarray(q_requested, dtype=float).copy()
            start_info = self.check(q0)
            requested_info = self.check(q1)

            if requested_info.safe:
                return CollisionFilterResult(
                    accepted=True,
                    limited=False,
                    q_safe=q1,
                    requested=requested_info,
                    result=requested_info,
                    fraction=1.0,
                    message="requested configuration is safe",
                )

            if not start_info.safe:
                return CollisionFilterResult(
                    accepted=False,
                    limited=True,
                    q_safe=q0,
                    requested=requested_info,
                    result=start_info,
                    fraction=0.0,
                    message=(
                        "start and requested configurations collide; move toward "
                        "a directly collision-free target to escape"
                    ),
                )

            last_t = 0.0
            last_q = q0.copy()
            last_info = start_info
            first_unsafe_t = 1.0

            # Includes the requested endpoint. With small GUI increments,
            # 2 preview samples are typically sufficient.
            for sample in range(1, self.path_samples + 1):
                t = sample / self.path_samples
                q = self.pin.interpolate(self.model, q0, q1, t)
                info = self.check(q)
                if info.safe:
                    last_t, last_q, last_info = t, q, info
                    continue
                first_unsafe_t = t
                break

            low, high = last_t, first_unsafe_t
            for _ in range(self.binary_iterations):
                middle = 0.5 * (low + high)
                q = self.pin.interpolate(self.model, q0, q1, middle)
                info = self.check(q)
                if info.safe:
                    low, last_q, last_info = middle, q, info
                else:
                    high = middle

            return CollisionFilterResult(
                accepted=low > 1e-6,
                limited=True,
                q_safe=last_q,
                requested=requested_info,
                result=last_info,
                fraction=float(low),
                message=(
                    f"motion clipped at {100.0 * low:.1f}% before "
                    f"{requested_info.pair}"
                ),
            )
