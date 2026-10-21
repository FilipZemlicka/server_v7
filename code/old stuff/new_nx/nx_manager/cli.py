"""Command-line interface for the G1 NX process manager."""

from __future__ import annotations

import argparse
from pathlib import Path

from .config import load_config
from .supervisor import ProcessSupervisor


DEFAULT_CONFIG = Path(__file__).resolve().parent.parent / "config" / "g1_nx.toml"


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Start and supervise all G1 NX services."
    )
    parser.add_argument(
        "config",
        nargs="?",
        type=Path,
        default=DEFAULT_CONFIG,
        help=f"TOML configuration (default: {DEFAULT_CONFIG})",
    )
    return parser.parse_args()


def main() -> int:
    args = parse_args()
    config_path = args.config.expanduser().resolve()
    print(f"Config: {config_path}")
    settings, process_specs = load_config(config_path)
    return ProcessSupervisor(settings, process_specs).run()
