#!/usr/bin/env python3
"""NX command receiver entry point."""
from __future__ import annotations
import argparse
import signal
from .receiver import G1CommandReceiver

def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser()
    parser.add_argument("--dds-iface", required=True)
    parser.add_argument("--domain-id", type=int, default=0)
    parser.add_argument("--listen-ip", default="0.0.0.0")
    parser.add_argument("--port", type=int, default=5009)
    parser.add_argument("--allowed-ip", default="192.168.124.100")
    parser.add_argument("--token", default="")
    parser.add_argument("--sdk-timeout", type=float, default=1.0)
    parser.add_argument("--command-wait-timeout", type=float, default=4.0)

    parser.add_argument("--control-hz", type=float, default=20.0)
    parser.add_argument("--velocity-send-hz", type=float, default=10.0)
    parser.add_argument("--velocity-duration", type=float, default=0.20)
    parser.add_argument("--watchdog-timeout", type=float, default=0.35)

    parser.add_argument("--motion-switcher-timeout", type=float, default=5.0)
    parser.add_argument("--motion-mode", default="ai")
    parser.add_argument("--motion-mode-settle", type=float, default=1.0)
    parser.add_argument("--fsm-poll-hz", type=float, default=5.0)
    parser.add_argument("--fsm-verify-timeout", type=float, default=2.5)
    parser.add_argument("--fsm-verify-interval", type=float, default=0.10)

    # Movement FSMs enabled by this receiver:
    #   FSM 501 = Regular
    #   FSM 802 = Running / locomotion
    # --movement-fsm-id remains as the master enable/disable switch.
    parser.add_argument("--movement-fsm-id", type=int, default=501)
    parser.add_argument("--regular-fsm-id", type=int, default=501)
    parser.add_argument(
        "--arm-walk-fsm-id",
        type=int,
        default=501,
        help=(
            "firmware-verified FSM that keeps the waist under locomotion "
            "while rt/arm_sdk controls the arms; use -1 to forbid concurrent "
            "arm control and walking"
        ),
    )

    # Robot-side speed caps. Browser commands are normalized to [-1, 1].
    parser.add_argument("--low-vx", type=float, default=0.80)
    parser.add_argument("--low-vy", type=float, default=0.80)
    parser.add_argument("--low-yaw", type=float, default=0.80)
    parser.add_argument("--high-vx", type=float, default=0.80)
    parser.add_argument("--high-vy", type=float, default=0.80)
    parser.add_argument("--high-yaw", type=float, default=0.80)

    parser.add_argument("--arm-control-hz", type=float, default=50.0)
    parser.add_argument("--arm-weight-rate", type=float, default=0.35,
                        help="arm_sdk ownership ramp per second")
    parser.add_argument("--arm-joint-speed", type=float, default=0.50,
                        help="maximum raw arm joint speed in rad/s")
    parser.add_argument("--arm-kp", type=float, default=60.0)
    parser.add_argument("--arm-kd", type=float, default=1.5)
    parser.add_argument("--waist-kp", type=float, default=200.0)
    parser.add_argument("--waist-kd", type=float, default=5.0)

    parser.add_argument("--damp-on-exit", action="store_true")
    return parser.parse_args()


def main() -> int:
    args = parse_args()
    receiver = G1CommandReceiver(args)

    def request_stop(_signum, _frame):
        receiver.stop()

    signal.signal(signal.SIGINT, request_stop)
    signal.signal(signal.SIGTERM, request_stop)

    receiver.run()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
