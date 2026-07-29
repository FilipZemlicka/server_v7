#!/usr/bin/env python3
"""Move all 14 arm joints to one pose and smoothly return to the start."""
from __future__ import annotations

import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from external_control_client import LockedStandingArms, BalancedStandingArms, WalkingArms


SERVER_URL = "http://192.168.124.101:8080"
SELF_COLLISION = True
COMMAND_HZ = 20.0


MOVE_SECONDS = 4.0
HOLD_SECONDS = 2.0

# Absolute joint targets in radians. Start with small values and adjust them
# for the required pose only after verifying the direction of every joint.
TARGET_POSE = {
    "left_shoulder_pitch": 0.27,
    "left_shoulder_roll": 0.21,
    "left_shoulder_yaw": 0.00,
    "left_elbow": -0.42,
    "left_wrist_roll": -0.91,
    "left_wrist_pitch": 0.03,
    "left_wrist_yaw": -0.77,
    "right_shoulder_pitch": 0.27,
    "right_shoulder_roll": -1.37,
    "right_shoulder_yaw": 0.03,
    "right_elbow": 0.98,
    "right_wrist_roll": 0.00,
    "right_wrist_pitch": 0.10,
    "right_wrist_yaw": -0.02,
}


def smoothstep(value: float) -> float:
    """Cubic interpolation with zero velocity at both endpoints."""
    value = max(0.0, min(1.0, value))
    return value * value * (3.0 - 2.0 * value)


def interpolate_pose(
    start: dict[str, float],
    target: dict[str, float],
    amount: float,
) -> dict[str, float]:
    amount = smoothstep(amount)
    return {
        joint: start[joint] + (target[joint] - start[joint]) * amount
        for joint in TARGET_POSE
    }


def move(
    robot: LockedStandingArms,
    start: dict[str, float],
    target: dict[str, float],
    duration: float,
) -> None:
    period = 1.0 / COMMAND_HZ
    started = time.monotonic()

    while True:
        elapsed = time.monotonic() - started
        progress = min(1.0, elapsed / duration)
        robot.set_arms(interpolate_pose(start, target, progress))

        if progress >= 1.0:
            return
        time.sleep(period)

def main() -> None:
    robot = LockedStandingArms(
        SERVER_URL,
        self_collision=SELF_COLLISION,
    )
    
    robot.start()
    start_pose = robot.get_arm_positions()

    missing = set(TARGET_POSE) - set(start_pose)
    if missing:
        raise RuntimeError(
            "Missing measured arm joints: " + ", ".join(sorted(missing))
        )

    print("Moving to TARGET_POSE...")
    move(robot, start_pose, TARGET_POSE, MOVE_SECONDS)
    print(f"Holding target for {HOLD_SECONDS:.1f} s...")
    time.sleep(HOLD_SECONDS)
    print("Returning to captured starting pose...")
    move(robot, TARGET_POSE, start_pose, MOVE_SECONDS)
    time.sleep(0.5)
    print("Trajectory completed.")


if __name__ == "__main__":
    main()
