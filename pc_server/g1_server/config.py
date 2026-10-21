"""JSON configuration and command-line overrides."""
from __future__ import annotations
import argparse
import json
import os
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
DEFAULT_CONFIG_PATH = ROOT / "server_config.json"

def load_server_config(path: Path) -> dict:
    """Load and validate the JSON configuration file."""
    if not path.exists():
        raise FileNotFoundError(
            f"configuration file not found: {path}. "
            "Copy server_config.json next to the server script or use --config."
        )
    try:
        value = json.loads(path.read_text(encoding="utf-8"))
    except json.JSONDecodeError as exc:
        raise ValueError(
            f"invalid JSON in configuration file {path}: "
            f"line {exc.lineno}, column {exc.colno}: {exc.msg}"
        ) from exc
    if not isinstance(value, dict):
        raise ValueError("configuration root must be a JSON object")
    return value


def config_value(config: dict, section: str, key: str, default):
    section_value = config.get(section, {})
    if not isinstance(section_value, dict):
        raise ValueError(f"configuration section {section!r} must be an object")
    return section_value.get(key, default)


def parse_args() -> argparse.Namespace:
    # First parse only --config, so its values can become argparse defaults.
    bootstrap = argparse.ArgumentParser(add_help=False)
    bootstrap.add_argument(
        "--config",
        default=str(DEFAULT_CONFIG_PATH),
        help="path to JSON configuration file",
    )
    known, _ = bootstrap.parse_known_args()

    config_path = Path(known.config).expanduser()
    if not config_path.is_absolute():
        config_path = Path.cwd() / config_path
    config = load_server_config(config_path)

    parser = argparse.ArgumentParser(
        description="G1 telemetry, media, command and IK web server.",
        parents=[bootstrap],
    )

    parser.add_argument(
        "--listen-ip",
        default=config_value(config, "network", "listen_ip", "0.0.0.0"),
    )
    parser.add_argument(
        "--telemetry-port",
        type=int,
        default=config_value(config, "network", "telemetry_port", 5005),
    )
    parser.add_argument(
        "--media-port",
        type=int,
        default=config_value(config, "network", "media_port", 5006),
    )
    parser.add_argument(
        "--d455-media-port",
        type=int,
        default=config_value(config, "network", "d455_media_port", 5011),
        help="UDP port used by the standalone RealSense D455 sender",
    )
    parser.add_argument(
        "--web-ip",
        default=config_value(config, "web", "ip", "0.0.0.0"),
    )
    parser.add_argument(
        "--web-port",
        type=int,
        default=config_value(config, "web", "port", 8080),
    )
    parser.add_argument(
        "--nx-ip",
        default=config_value(config, "robot", "nx_ip", "192.168.124.102"),
    )
    parser.add_argument(
        "--lidar-control-port",
        type=int,
        default=config_value(config, "robot", "lidar_control_port", 5007),
    )
    parser.add_argument(
        "--realsense-control-port",
        type=int,
        default=config_value(config, "robot", "realsense_control_port", 5008),
    )
    parser.add_argument(
        "--d455-control-port",
        type=int,
        default=config_value(config, "robot", "d455_control_port", 5012),
    )
    parser.add_argument(
        "--robot-command-port",
        type=int,
        default=config_value(config, "robot", "command_port", 5009),
    )
    parser.add_argument(
        "--robot-command-token",
        default=(
            os.environ.get("G1_COMMAND_TOKEN")
            or config_value(config, "robot", "command_token", "")
        ),
    )
    parser.add_argument(
        "--robot-command-timeout",
        type=float,
        default=config_value(config, "robot", "command_timeout", 0.25),
    )
    parser.add_argument(
        "--robot-command-retries",
        type=int,
        default=config_value(config, "robot", "command_retries", 2),
    )
    parser.add_argument(
        "--ik-urdf",
        default=config_value(config, "ik", "urdf", "G1_urdf.urdf"),
    )
    parser.add_argument(
        "--ik-left-ee",
        default=config_value(config, "ik", "left_ee", ""),
    )
    parser.add_argument(
        "--ik-right-ee",
        default=config_value(config, "ik", "right_ee", ""),
    )
    parser.add_argument(
        "--collision-margin",
        type=float,
        default=config_value(config, "collision", "security_margin_m", 0.035),
    )
    parser.add_argument(
        "--collision-path-samples",
        type=int,
        default=config_value(config, "collision", "path_samples", 24),
    )
    parser.add_argument(
        "--collision-preview-path-samples",
        type=int,
        default=config_value(config, "collision", "preview_path_samples", 6),
    )
    parser.add_argument(
        "--collision-request-timeout",
        type=float,
        default=config_value(config, "collision", "request_timeout_s", 4.0),
    )
    parser.add_argument(
        "--collision-binary-iterations",
        type=int,
        default=config_value(config, "collision", "binary_iterations", 12),
    )
    parser.add_argument(
        "--collision-adjacent-depth",
        type=int,
        default=config_value(config, "collision", "adjacent_joint_depth", 1),
    )
    parser.add_argument(
        "--collision-urdf",
        default=config_value(
            config,
            "collision",
            "urdf",
            "G1_collision_fast.urdf",
        ),
    )
    
    args_ignored = config_value(config, "collision", "ignored_pairs", [])


    args = parser.parse_args()
    args.config_path = config_path
    args.collision_ignored_pairs = args_ignored
    return args
