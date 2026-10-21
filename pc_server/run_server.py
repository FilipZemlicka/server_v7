#!/usr/bin/env python3
"""Composition root for the modular G1 PC server."""
from __future__ import annotations
import json
import threading
from http.server import ThreadingHTTPServer
from pathlib import Path

from collision.self_collision_process import SelfCollisionProcessClient
from g1_server.config import parse_args
from g1_server.context import AppContext
from g1_server.external_control import ExternalControlManager
from g1_server.http_handler import Handler
from g1_server.ik_solver import G1ArmIKSolver
from g1_server.media import d455_udp_server, media_server
from g1_server.robot_client import RobotCommandClient
from g1_server.telemetry import telemetry_loop


def resolve_resource(config_path: Path, value: str) -> Path:
    path = Path(value).expanduser()
    if not path.is_absolute():
        path = config_path.parent / path
    return path.resolve()


def build_context(args) -> AppContext:
    ik = G1ArmIKSolver(
        resolve_resource(args.config_path, args.ik_urdf),
        args.ik_left_ee,
        args.ik_right_ee,
    )
    collision = SelfCollisionProcessClient(
        resolve_resource(args.config_path, args.collision_urdf),
        security_margin_m=args.collision_margin,
        path_samples=args.collision_path_samples,
        preview_path_samples=args.collision_preview_path_samples,
        binary_iterations=args.collision_binary_iterations,
        adjacent_joint_depth=args.collision_adjacent_depth,
        ignored_pairs=args.collision_ignored_pairs,
        request_timeout_s=args.collision_request_timeout,
    )
    ik.collision_guard = collision
    robot = RobotCommandClient(
        (args.nx_ip, args.robot_command_port),
        args.robot_command_token,
        args.robot_command_timeout,
        max(0, args.robot_command_retries),
    )
    context = AppContext(
        robot_client=robot,
        ik_solver=ik,
        collision_guard=collision,
        control_targets={
            "lidar": (args.nx_ip, args.lidar_control_port),
            "realsense": (args.nx_ip, args.realsense_control_port),
            "d455": (args.nx_ip, args.d455_control_port),
        },
    )
    context.external_control = ExternalControlManager(robot, ik)
    return context


def main() -> int:
    args = parse_args()
    context = build_context(args)
    print("IK:", json.dumps(context.ik_solver.status(), ensure_ascii=False))
    print("SELF COLLISION:", json.dumps(context.collision_guard.status(), ensure_ascii=False))

    stop = threading.Event()
    threading.Thread(target=telemetry_loop, args=(args.listen_ip, args.telemetry_port, stop), daemon=True).start()
    threading.Thread(target=media_server, args=(args.listen_ip, args.media_port, stop), daemon=True).start()
    threading.Thread(
        target=d455_udp_server,
        args=(args.listen_ip, args.d455_media_port, stop),
        daemon=True,
    ).start()

    server = ThreadingHTTPServer((args.web_ip, args.web_port), Handler)
    server.app_context = context
    server.daemon_threads = True
    print(f"WEB: http://localhost:{args.web_port}")
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        stop.set()
        server.server_close()
        context.external_control.close()
        context.robot_client.close()
        context.collision_guard.close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
