#!/usr/bin/env python3
"""CLI test sender for g1_robot_command_receiver.py."""

from __future__ import annotations

import argparse
import json
import socket
import time


def send_command(
    host: str,
    port: int,
    token: str,
    action: str,
    args: dict,
    timeout: float,
    retries: int,
) -> dict:
    seq = int(time.time_ns() & 0x7FFFFFFF)
    ttl_ms = 550 if action == "velocity" else 3500
    packet = {
        "schema": "g1_robot_command_v1",
        "seq": seq,
        "action": action,
        "args": args,
        "time_unix": time.time(),
        "ttl_ms": ttl_ms,
        "token": token,
    }

    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.settimeout(timeout)
    try:
        encoded = json.dumps(packet, separators=(",", ":")).encode()
        for _ in range(retries + 1):
            sock.sendto(encoded, (host, port))
            try:
                while True:
                    raw, address = sock.recvfrom(16384)
                    if address[0] != host:
                        continue
                    reply = json.loads(raw.decode())
                    if (
                        reply.get("schema") == "g1_robot_command_ack_v1"
                        and reply.get("seq") == seq
                    ):
                        return reply
            except socket.timeout:
                continue
        return {"ok": False, "error": "receiver did not acknowledge"}
    finally:
        sock.close()


def parse_json_object(value: str) -> dict:
    decoded = json.loads(value)
    if not isinstance(decoded, dict):
        raise argparse.ArgumentTypeError("--args must decode to a JSON object")
    return decoded


def main() -> int:
    parser = argparse.ArgumentParser(
        description="Send verified Unitree G1 commands to the NX receiver.",
        epilog=(
            "Examples: status; arm; locked_standing; running_mode; walk_enable; "
            "velocity --args '{\"x\":0.4,\"y\":0,\"yaw\":0}'; "
            "zero_torque --args '{\"confirm\":\"ZERO_TORQUE\"}'"
        ),
    )
    parser.add_argument(
        "action",
        choices=(
            "status", "arm", "disarm", "stop", "damp",
            "zero_torque", "locked_standing", "regular_mode", "running_mode", "sit",
            "walk_enable", "walk_disable",
            "set_speed_tier", "velocity",
            "arm_raw_enable", "arm_raw_disable", "arm_raw_set_targets",
        ),
    )
    parser.add_argument("--host", default="192.168.124.102")
    parser.add_argument("--port", type=int, default=5009)
    parser.add_argument("--token", required=True)
    parser.add_argument("--args", type=parse_json_object, default={})
    parser.add_argument("--timeout", type=float, default=0.3)
    parser.add_argument("--retries", type=int, default=2)
    options = parser.parse_args()

    command_args = dict(options.args)
    if options.action == "arm" and "confirm" not in command_args:
        command_args["confirm"] = "ARM"
    if options.action == "walk_enable" and "confirm" not in command_args:
        command_args["confirm"] = "WALK"
    if options.action == "arm_raw_enable" and "confirm" not in command_args:
        command_args["confirm"] = "RAW_ARMS"

    reply = send_command(
        options.host,
        options.port,
        options.token,
        options.action,
        command_args,
        options.timeout,
        options.retries,
    )
    print(json.dumps(reply, indent=2, ensure_ascii=False))
    return 0 if reply.get("ok") else 1


if __name__ == "__main__":
    raise SystemExit(main())
