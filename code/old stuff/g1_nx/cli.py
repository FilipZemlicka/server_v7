#!/usr/bin/env python3
"""NX command receiver entry point."""

from __future__ import annotations

import argparse
import os
import signal

from .receiver import G1CommandReceiver


DEFAULT_DDS_IFACE = "enP8p1s0"
DEFAULT_ALLOWED_IP = "192.168.124.101"
DEFAULT_LISTEN_IP = "0.0.0.0"
DEFAULT_COMMAND_PORT = 5009
DEFAULT_TOKEN = "7Wrw8F0NI-0J4t7YbeJYYhnrJZwu3qWoof0c8roZs8k4rQ2Afg_bgN9GUD3B0xkX"


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description=(
            "Unitree G1 NX command receiver. "
            "All parameters have defaults, so the receiver can be started "
            "without command-line arguments."
        )
    )

    # ------------------------------------------------------------
    # DDS and network
    # ------------------------------------------------------------

    parser.add_argument(
        "--dds-iface",
        default=DEFAULT_DDS_IFACE,
        help=(
            "Network interface used for Unitree DDS "
            f"(default: {DEFAULT_DDS_IFACE})"
        ),
    )

    parser.add_argument(
        "--domain-id",
        type=int,
        default=0,
        help="DDS domain ID (default: 0)",
    )

    parser.add_argument(
        "--listen-ip",
        default=DEFAULT_LISTEN_IP,
        help=(
            "Local IP address for the UDP command receiver "
            f"(default: {DEFAULT_LISTEN_IP})"
        ),
    )

    parser.add_argument(
        "--port",
        type=int,
        default=DEFAULT_COMMAND_PORT,
        help=(
            "UDP command receiver port "
            f"(default: {DEFAULT_COMMAND_PORT})"
        ),
    )

    parser.add_argument(
        "--allowed-ip",
        default=DEFAULT_ALLOWED_IP,
        help=(
            "Only commands from this PC IP address are accepted "
            f"(default: {DEFAULT_ALLOWED_IP})"
        ),
    )

    parser.add_argument(
        "--token",
        default=DEFAULT_TOKEN,
        help=(
            "Command authentication token. "
            "Defaults to the G1_COMMAND_TOKEN environment variable."
        ),
    )

    # ------------------------------------------------------------
    # SDK and command execution
    # ------------------------------------------------------------

    parser.add_argument(
        "--sdk-timeout",
        type=float,
        default=1.0,
        help="Unitree SDK RPC timeout in seconds (default: 1.0)",
    )

    parser.add_argument(
        "--command-wait-timeout",
        type=float,
        default=4.0,
        help=(
            "Maximum time to wait for a discrete command "
            "before returning a timeout ACK (default: 4.0)"
        ),
    )

    # ------------------------------------------------------------
    # Locomotion control
    # ------------------------------------------------------------

    parser.add_argument(
        "--control-hz",
        type=float,
        default=20.0,
        help="Main receiver control loop frequency (default: 20 Hz)",
    )

    parser.add_argument(
        "--velocity-send-hz",
        type=float,
        default=10.0,
        help="Velocity command send frequency (default: 10 Hz)",
    )

    parser.add_argument(
        "--velocity-duration",
        type=float,
        default=0.20,
        help=(
            "Duration passed to LocoClient.SetVelocity "
            "(default: 0.20 s)"
        ),
    )

    parser.add_argument(
        "--watchdog-timeout",
        type=float,
        default=0.35,
        help=(
            "Stop walking if velocity heartbeats are missing "
            "(default: 0.35 s)"
        ),
    )

    # ------------------------------------------------------------
    # Motion switcher and FSM
    # ------------------------------------------------------------

    parser.add_argument(
        "--motion-switcher-timeout",
        type=float,
        default=5.0,
        help="MotionSwitcher RPC timeout (default: 5.0 s)",
    )

    parser.add_argument(
        "--motion-mode",
        default="ai",
        help="Required Unitree motion mode (default: ai)",
    )

    parser.add_argument(
        "--motion-mode-settle",
        type=float,
        default=1.0,
        help=(
            "Delay after changing motion mode "
            "(default: 1.0 s)"
        ),
    )

    parser.add_argument(
        "--fsm-poll-hz",
        type=float,
        default=5.0,
        help="FSM status polling frequency (default: 5 Hz)",
    )

    parser.add_argument(
        "--fsm-verify-timeout",
        type=float,
        default=2.5,
        help=(
            "Maximum time to verify an FSM transition "
            "(default: 2.5 s)"
        ),
    )

    parser.add_argument(
        "--fsm-verify-interval",
        type=float,
        default=0.10,
        help=(
            "Delay between FSM verification requests "
            "(default: 0.10 s)"
        ),
    )

    # Movement FSMs enabled by the receiver:
    #   FSM 501 = Regular
    #   FSM 802 = Running / locomotion
    #
    # movement_fsm_id is still used as a master enable/disable switch.
    # A negative value disables velocity control completely.

    parser.add_argument(
        "--movement-fsm-id",
        type=int,
        default=802,
        help=(
            "Master movement FSM configuration. "
            "Use a negative value to disable velocity control "
            "(default: 802)"
        ),
    )

    parser.add_argument(
        "--regular-fsm-id",
        type=int,
        default=501,
        help="Regular mode FSM ID (default: 501)",
    )

    # ------------------------------------------------------------
    # Robot-side velocity limits
    # ------------------------------------------------------------

    parser.add_argument(
        "--low-vx",
        type=float,
        default=0.80,
        help="Low profile maximum forward velocity (default: 0.80 m/s)",
    )

    parser.add_argument(
        "--low-vy",
        type=float,
        default=0.80,
        help="Low profile maximum lateral velocity (default: 0.80 m/s)",
    )

    parser.add_argument(
        "--low-yaw",
        type=float,
        default=0.80,
        help="Low profile maximum yaw velocity (default: 0.80 rad/s)",
    )

    parser.add_argument(
        "--high-vx",
        type=float,
        default=0.80,
        help="High profile maximum forward velocity (default: 0.80 m/s)",
    )

    parser.add_argument(
        "--high-vy",
        type=float,
        default=0.80,
        help="High profile maximum lateral velocity (default: 0.80 m/s)",
    )

    parser.add_argument(
        "--high-yaw",
        type=float,
        default=0.80,
        help="High profile maximum yaw velocity (default: 0.80 rad/s)",
    )

    # ------------------------------------------------------------
    # Raw arm controller
    # ------------------------------------------------------------

    parser.add_argument(
        "--arm-control-hz",
        type=float,
        default=50.0,
        help="Raw arm publishing frequency (default: 50 Hz)",
    )

    parser.add_argument(
        "--arm-weight-rate",
        type=float,
        default=0.35,
        help=(
            "arm_sdk ownership weight ramp per second "
            "(default: 0.35)"
        ),
    )

    parser.add_argument(
        "--arm-joint-speed",
        type=float,
        default=0.50,
        help=(
            "Maximum raw arm joint speed "
            "(default: 0.50 rad/s)"
        ),
    )

    parser.add_argument(
        "--arm-kp",
        type=float,
        default=60.0,
        help="Arm joint proportional gain (default: 60.0)",
    )

    parser.add_argument(
        "--arm-kd",
        type=float,
        default=1.5,
        help="Arm joint derivative gain (default: 1.5)",
    )

    parser.add_argument(
        "--waist-joint-speed",
        type=float,
        default=0.20,
        help="Maximum commanded waist joint speed in rad/s (default: 0.20)",
    )

    parser.add_argument(
        "--waist-kp",
        type=float,
        default=200.0,
        help=(
            "Waist proportional gain while locomotion is inactive "
            "(default: 200.0)"
        ),
    )

    parser.add_argument(
        "--waist-kd",
        type=float,
        default=5.0,
        help=(
            "Waist derivative gain while locomotion is inactive "
            "(default: 5.0)"
        ),
    )

    # ------------------------------------------------------------
    # Shutdown safety
    # ------------------------------------------------------------

    parser.add_argument(
        "--damp-on-exit",
        action=argparse.BooleanOptionalAction,
        default=False,
        help=(
            "Enter damping mode when the receiver exits "
            "(default: false)"
        ),
    )

    return parser.parse_args()


def print_configuration(args: argparse.Namespace) -> None:
    """Print important startup configuration."""

    token_state = "enabled" if args.token else "DISABLED"

    print(
        "[config] "
        f"DDS interface={args.dds_iface}, "
        f"domain={args.domain_id}",
        flush=True,
    )

    print(
        "[config] "
        f"UDP receiver={args.listen_ip}:{args.port}, "
        f"allowed source={args.allowed_ip}",
        flush=True,
    )

    print(
        "[config] "
        f"token={token_state}, "
        f"motion mode={args.motion_mode}",
        flush=True,
    )

    print(
        "[config] "
        f"Regular FSM={args.regular_fsm_id}, "
        f"movement FSM switch={args.movement_fsm_id}",
        flush=True,
    )

    print(
        "[config] "
        f"velocity limits low="
        f"({args.low_vx}, {args.low_vy}, {args.low_yaw}), "
        f"high="
        f"({args.high_vx}, {args.high_vy}, {args.high_yaw})",
        flush=True,
    )


def main() -> int:
    args = parse_args()
    print_configuration(args)

    receiver = G1CommandReceiver(args)

    def request_stop(_signum, _frame) -> None:
        receiver.stop()

    signal.signal(signal.SIGINT, request_stop)
    signal.signal(signal.SIGTERM, request_stop)

    receiver.run()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())


