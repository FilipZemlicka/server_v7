"""Pinocchio arm IK and collision-filter integration."""
from __future__ import annotations
import math
import threading
import time
from dataclasses import dataclass
from pathlib import Path

from .constants import G1_JOINT_NAMES, ARM_OUTPUT_KEYS, WAIST_LIMITS
from .state import LATEST_LOCK, LATEST_ROBOT_STATE


@dataclass
class IKResult:
    ok: bool
    targets: dict[str, float]
    position_error_m: float
    rotation_error_rad: float
    iterations: int
    message: str = ""
    collision: dict | None = None
    collision_limited: bool = False
    achieved_pose: dict[str, list[float]] | None = None


class G1ArmIKSolver:
    """PC-side damped-least-squares IK using Pinocchio and the viewer URDF."""

    ARM_JOINT_NAMES = {
        "left": G1_JOINT_NAMES[15:22],
        "right": G1_JOINT_NAMES[22:29],
    }
    EE_CANDIDATES = {
        "left": [
            "left_wrist_yaw_link", "left_wrist_yaw_joint",
            "left_hand_link", "left_palm_link", "left_wrist_roll_link",
        ],
        "right": [
            "right_wrist_yaw_link", "right_wrist_yaw_joint",
            "right_hand_link", "right_palm_link", "right_wrist_roll_link",
        ],
    }

    def __init__(self, urdf_path: Path, left_ee: str = "", right_ee: str = ""):
        self.lock = threading.Lock()
        self.available = False
        self.error = ""
        self.urdf_path = str(urdf_path)
        self.pin = None
        self.np = None
        self.model = None
        self.data = None
        self.ee_frame_ids = {}
        self.q_indices = {}
        self.v_indices = {}

        # Offline preview state. When fresh robot telemetry is unavailable,
        # IK continues from this configuration so the ghost model still works.
        # As soon as fresh telemetry arrives, it automatically becomes the
        # starting configuration for IK again.
        self.preview_q = None
        self.collision_guard = None
        self.last_state_source = "uninitialized"
        self.telemetry_timeout_s = 0.75
        try:
            import numpy as np
            import pinocchio as pin
            self.pin = pin
            self.np = np
            self.model = pin.buildModelFromUrdf(str(urdf_path))
            self.data = self.model.createData()
            requested = {"left": left_ee, "right": right_ee}
            for side in ("left", "right"):
                self.q_indices[side], self.v_indices[side] = self._joint_indices(
                    self.ARM_JOINT_NAMES[side]
                )
                self.ee_frame_ids[side] = self._resolve_frame(
                    requested[side], self.EE_CANDIDATES[side]
                )

            # Neutral URDF pose is the initial offline ghost configuration.
            self.preview_q = self.pin.neutral(self.model).copy()
            self.last_state_source = "offline_neutral"
            self.available = True
        except Exception as exc:
            self.error = f"{type(exc).__name__}: {exc}"

    def _joint_indices(self, names):
        q_idx, v_idx = [], []
        for name in names:
            jid = self.model.getJointId(name)
            if jid == 0:
                raise RuntimeError(f"URDF joint not found: {name}")
            joint = self.model.joints[jid]
            if joint.nq != 1 or joint.nv != 1:
                raise RuntimeError(f"joint {name} is not 1-DOF")
            q_idx.append(joint.idx_q)
            v_idx.append(joint.idx_v)
        return q_idx, v_idx

    def _resolve_frame(self, explicit, candidates):
        names = {frame.name for frame in self.model.frames}
        if explicit:
            if explicit not in names:
                raise RuntimeError(f"end-effector frame not found: {explicit}")
            return self.model.getFrameId(explicit)
        for name in candidates:
            if name in names:
                return self.model.getFrameId(name)
        matching = [name for name in names if "wrist" in name.lower()]
        raise RuntimeError(
            "end-effector frame was not found; available wrist frames: "
            + ", ".join(sorted(matching)[:20])
        )

    def _telemetry_snapshot(self):
        """Return a consistent copy of the latest motor telemetry."""
        with LATEST_LOCK:
            motor_q = dict(LATEST_ROBOT_STATE["motor_q"])
            received = float(LATEST_ROBOT_STATE["received_monotonic"])

        if received <= 0.0:
            return motor_q, float("inf")

        return motor_q, max(0.0, time.monotonic() - received)

    def _q_from_motor_telemetry(self, motor_q):
        """Build a Pinocchio configuration from indexed G1 motor values."""
        q = self.pin.neutral(self.model)

        for motor_index, joint_name in enumerate(G1_JOINT_NAMES):
            if motor_index not in motor_q:
                continue

            jid = self.model.getJointId(joint_name)
            if jid == 0:
                continue

            joint = self.model.joints[jid]
            if joint.nq == 1:
                q[joint.idx_q] = float(motor_q[motor_index])

        return q

    def _starting_q(self):
        """Choose online robot state or the persistent offline preview state."""
        if not self.available:
            raise RuntimeError(self.error or "IK solver is unavailable")

        motor_q, age = self._telemetry_snapshot()

        if motor_q and age <= self.telemetry_timeout_s:
            q = self._q_from_motor_telemetry(motor_q)
            self.last_state_source = "robot_telemetry"
            return q, "robot_telemetry", age

        if self.preview_q is None:
            self.preview_q = self.pin.neutral(self.model).copy()
            self.last_state_source = "offline_neutral"
        else:
            self.last_state_source = "offline_preview"

        return self.preview_q.copy(), self.last_state_source, age

    def status(self):
        motor_q, telemetry_age = self._telemetry_snapshot()
        robot_online = bool(
            motor_q and telemetry_age <= self.telemetry_timeout_s
        )

        return {
            "available": self.available,
            "error": self.error,
            "urdf": self.urdf_path,
            "frames": {
                side: self.model.frames[fid].name
                for side, fid in self.ee_frame_ids.items()
            } if self.available else {},
            "robot_online": robot_online,
            "telemetry_age_s": (
                telemetry_age if math.isfinite(telemetry_age) else None
            ),
            "state_source": (
                "robot_telemetry" if robot_online else self.last_state_source
            ),
            "offline_preview_available": self.preview_q is not None,
        }

    def q_with_arm_targets(self, targets: dict[str, float], base_q=None):
        """Apply named arm/waist targets to a full Pinocchio configuration."""
        if base_q is None:
            base_q, _, _ = self._starting_q()
        q = base_q.copy()
        key_to_joint = {
            key: joint_name
            for side in ("left", "right")
            for key, joint_name in zip(
                ARM_OUTPUT_KEYS[side], self.ARM_JOINT_NAMES[side]
            )
        }
        key_to_joint.update({name: name + "_joint" for name in WAIST_LIMITS})
        for key, raw_value in targets.items():
            joint_name = key_to_joint.get(key)
            if joint_name is None:
                raise ValueError(f"unknown arm target: {key}")
            value = float(raw_value)
            if not math.isfinite(value):
                raise ValueError(f"non-finite arm target: {key}")
            jid = self.model.getJointId(joint_name)
            if jid == 0 or self.model.joints[jid].nq != 1:
                raise ValueError(f"collision model lacks scalar joint {joint_name}")
            if key in WAIST_LIMITS:
                low, high = WAIST_LIMITS[key]
                if not low <= value <= high:
                    raise ValueError(f"unsafe waist target {key}={value}")
            q[self.model.joints[jid].idx_q] = value
        return q

    def targets_from_q(self, q, *, waist_names=()) -> dict[str, float]:
        targets = {}
        for side in ("left", "right"):
            for key, qi in zip(ARM_OUTPUT_KEYS[side], self.q_indices[side]):
                targets[key] = float(q[qi])
        for name in waist_names:
            jid = self.model.getJointId(name + "_joint")
            if jid == 0 or self.model.joints[jid].nq != 1:
                raise ValueError(f"collision model lacks scalar joint {name}")
            targets[name] = float(q[self.model.joints[jid].idx_q])
        return targets

    def collision_filter_targets(
        self, targets: dict[str, float], *, preview: bool = False
    ) -> tuple[dict[str, float], dict]:
        if self.collision_guard is None or not self.collision_guard.available:
            return dict(targets), {
                "available": False,
                "error": (self.collision_guard.error if self.collision_guard else "disabled"),
            }
        with self.lock:
            q_start, source, age = self._starting_q()
            q_requested = self.q_with_arm_targets(targets, q_start)
            result = self.collision_guard.filter_motion(
                q_start, q_requested, preview=preview
            )
            q_safe = self.np.asarray(result["q_safe"], dtype=float)
            safe_targets = self.targets_from_q(q_safe, waist_names=tuple(
                name for name in targets if name in WAIST_LIMITS))
            if source != "robot_telemetry" and result.get("accepted", False):
                self.preview_q = q_safe.copy()
                self.last_state_source = "offline_preview"
            report = dict(result)
            report.pop("q_safe", None)
            report["available"] = True
            report["quality"] = "preview" if preview else "full"
            report["state_source"] = source
            report["telemetry_age_s"] = age if math.isfinite(age) else None
            return safe_targets, report

    def current_pose(self, side):

        with self.lock:
            q, source, telemetry_age = self._starting_q()
            self.pin.forwardKinematics(self.model, self.data, q)
            self.pin.updateFramePlacements(self.model, self.data)
            pose = self.data.oMf[self.ee_frame_ids[side]]
            rpy = self.pin.rpy.matrixToRpy(pose.rotation)
            return {
                "position": [float(v) for v in pose.translation],
                "rpy": [float(v) for v in rpy],
                "state_source": source,
                "telemetry_age_s": (
                    telemetry_age if math.isfinite(telemetry_age) else None
                ),
            }

    def _pose_from_q(self, side: str, q):
        """Return the end-effector pose for a model configuration."""
        self.pin.forwardKinematics(self.model, self.data, q)
        self.pin.updateFramePlacements(self.model, self.data)
        pose = self.data.oMf[self.ee_frame_ids[side]]
        rpy = self.pin.rpy.matrixToRpy(pose.rotation)
        return {
            "position": [float(v) for v in pose.translation],
            "rpy": [float(v) for v in rpy],
        }

    def solve(self, side: str, target_value: dict, position_only: bool = False) -> IKResult:
        if side not in ("left", "right"):
            raise ValueError("side must be left or right")

        with self.lock:
            q, _state_source, _telemetry_age = self._starting_q()
            q_start = q.copy()

            position = target_value.get("position", [])
            rpy = target_value.get("rpy", [])
            if len(position) != 3 or len(rpy) != 3:
                raise ValueError("target requires position[3] and rpy[3]")

            values = [float(v) for v in (*position, *rpy)]
            if not all(math.isfinite(v) for v in values):
                raise ValueError("IK target contains non-finite values")

            target = self.pin.SE3(
                self.pin.rpy.rpyToMatrix(*values[3:]),
                self.np.asarray(values[:3], dtype=float),
            )

            frame_id = self.ee_frame_ids[side]
            active_v = self.v_indices[side]
            max_iterations = 140
            damping = 1e-3
            step = 0.45

            # Rotation is expressed in radians while position is expressed in
            # metres. This scale makes orientation visible and controllable
            # without allowing it to completely dominate position tracking.
            rotation_weight = 0.75
            pos_err = rot_err = float("inf")

            for iteration in range(max_iterations):
                self.pin.forwardKinematics(self.model, self.data, q)
                self.pin.updateFramePlacements(self.model, self.data)
                current = self.data.oMf[frame_id]

                # Compute the two errors explicitly. This avoids relying on
                # the internal ordering of components returned by log6().
                # Both errors are represented in the current EE local frame,
                # matching a LOCAL frame Jacobian.
                position_error = (
                    current.rotation.T
                    @ (target.translation - current.translation)
                )
                rotation_error = self.pin.log3(
                    current.rotation.T @ target.rotation
                )

                pos_err = float(self.np.linalg.norm(position_error))
                rot_err = float(self.np.linalg.norm(rotation_error))

                if pos_err < 0.002 and (position_only or rot_err < 0.025):
                    return self._result(
                        side, q, q_start, pos_err, rot_err, iteration, True,
                        position_only=position_only,
                    )

                jacobian = self.pin.computeFrameJacobian(
                    self.model,
                    self.data,
                    q,
                    frame_id,
                    self.pin.ReferenceFrame.LOCAL,
                )

                if position_only:
                    error = position_error
                    solve_jacobian = jacobian[:3, :]
                else:
                    error = self.np.concatenate((
                        position_error,
                        rotation_weight * rotation_error,
                    ))
                    solve_jacobian = self.np.vstack((
                        jacobian[:3, :],
                        rotation_weight * jacobian[3:, :],
                    ))

                active_jacobian = solve_jacobian[:, active_v]
                system = (
                    active_jacobian @ active_jacobian.T
                    + damping * self.np.eye(active_jacobian.shape[0])
                )
                dq_active = (
                    active_jacobian.T
                    @ self.np.linalg.solve(system, error)
                )

                max_norm = float(self.np.max(self.np.abs(dq_active)))
                if max_norm > 0.20:
                    dq_active *= 0.20 / max_norm

                dq = self.np.zeros(self.model.nv)
                dq[active_v] = step * dq_active
                q = self.pin.integrate(self.model, q, dq)
                q = self.np.minimum(q, self.model.upperPositionLimit)
                q = self.np.maximum(q, self.model.lowerPositionLimit)

            return self._result(
                side, q, q_start, pos_err, rot_err, max_iterations, False,
                "IK did not converge within the configured tolerance",
                position_only=position_only,
            )

    def _result(
        self,
        side,
        q,
        q_start,
        pos_err,
        rot_err,
        iterations,
        ok,
        message="",
        position_only=False,
    ):
        collision_report = None
        collision_limited = False

        if self.collision_guard is not None and self.collision_guard.available:
            filtered = self.collision_guard.filter_motion(
                q_start, q, preview=True
            )
            q = self.np.asarray(filtered["q_safe"], dtype=float)
            collision_report = dict(filtered)
            collision_report.pop("q_safe", None)
            collision_report["available"] = True
            collision_report["quality"] = "preview"
            collision_limited = bool(filtered.get("limited", False))
            if not filtered.get("accepted", False):
                ok = False
                message = str(filtered.get("message", "self-collision blocked"))

        targets = {}
        achieved_pose = self._pose_from_q(side, q)

        for key, qi in zip(ARM_OUTPUT_KEYS[side], self.q_indices[side]):
            value = float(q[qi])
            delta = value - float(q_start[qi])
            if abs(delta) > 0.60:
                return IKResult(
                    ok=False,
                    targets={},
                    position_error_m=pos_err,
                    rotation_error_rad=rot_err,
                    iterations=iterations,
                    message=f"unsafe IK jump for {key}: {delta:.3f} rad",
                    collision=collision_report,
                    collision_limited=collision_limited,
                    achieved_pose=achieved_pose,
                )
            targets[key] = value

        if pos_err > 0.04:
            ok = False
            message = message or f"position error is too large: {pos_err:.3f} m"
        if (not position_only) and rot_err > 0.35 and not message:
            ok = False
            message = f"orientation error is too large: {rot_err:.3f} rad"

        # A clipped collision result is still a valid preview: the ghost stops
        # at the last safe configuration and can then be commanded away from
        # the boundary.
        if collision_limited and collision_report and collision_report.get("accepted"):
            ok = True
            message = collision_report.get("message", message)

        if ok:
            self.preview_q = q.copy()
            if self.last_state_source != "robot_telemetry":
                self.last_state_source = "offline_preview"

        return IKResult(
            ok=ok,
            targets=targets,
            position_error_m=pos_err,
            rotation_error_rad=rot_err,
            iterations=iterations,
            message=message,
            collision=collision_report,
            collision_limited=collision_limited,
            achieved_pose=achieved_pose,
        )
