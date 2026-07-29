#!/usr/bin/env python3
"""Move only the right wrist yaw joint while the G1 is in FSM 4."""
from __future__ import annotations

import math
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from external_control_client import LockedStandingArms


SERVER_URL = "http://192.168.124.101:8080"
TRAJECTORY_SECONDS = 6.0
COMMAND_HZ = 20.0
WRIST_AMPLITUDE_RAD = 0.35
SELF_COLLISION = False


def main() -> None:
    period = 1.0 / COMMAND_HZ

    # Before running this script:
    #   1. Open the Locomotion panel.
    #   2. ARM the robot.
    #   3. Put it into Locked standing (FSM 4).
    #
    # start() verifies FSM 4 and enables rt/arm_sdk. The context manager
    # maintains a heartbeat and releases arm control when this block ends.
    with LockedStandingArms(
        SERVER_URL,
        self_collision=SELF_COLLISION,
    ) as robot:

        
        started = time.monotonic()

        while True:
            elapsed = time.monotonic() - started
            if elapsed >= TRAJECTORY_SECONDS:
                break

            # One complete, smooth oscillation. Only this joint is supplied,
            # so all other arm joints retain their captured targets.
            phase = 2.0 * math.pi * elapsed / TRAJECTORY_SECONDS
            wrist_yaw = WRIST_AMPLITUDE_RAD * math.sin(phase)

            robot.set_arms({
                "right_wrist_yaw": wrist_yaw,
            })
            time.sleep(period)

        # Finish at the neutral yaw target before releasing Arm SDK.
        robot.set_arms({"right_wrist_yaw": 0.0})
        time.sleep(0.5)


if __name__ == "__main__":
    main()
