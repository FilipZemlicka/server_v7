"""Loading and validation of the process configuration."""

from __future__ import annotations

import os
from dataclasses import dataclass
from pathlib import Path

try:
    import tomllib
except ModuleNotFoundError:
    try:
        import tomli as tomllib
    except ModuleNotFoundError:
        # Ubuntu's Python 3.10 keeps a compatible TOML parser inside pip.
        from pip._vendor import tomli as tomllib


@dataclass(frozen=True)
class ManagerSettings:
    log_dir: Path
    startup_delay: float = 0.5


@dataclass(frozen=True)
class ProcessSpec:
    name: str
    command: str
    setup: tuple[str, ...]
    working_directory: Path | None
    enabled: bool
    restart: bool
    restart_delay: float
    log_file: Path


def _resolve_path(value: str, relative_to: Path) -> Path:
    path = Path(os.path.expanduser(value))
    return path if path.is_absolute() else (relative_to / path).resolve()


def load_config(config_path: Path) -> tuple[ManagerSettings, list[ProcessSpec]]:
    """Read a TOML file and convert it to explicit runtime objects."""
    data = tomllib.loads(config_path.read_text(encoding="utf-8"))

    raw_settings = data.get("settings", {})
    config_directory = config_path.parent
    log_dir = _resolve_path(
        raw_settings.get("log_dir", "~/g1_logs/nx"),
        config_directory,
    )
    settings = ManagerSettings(
        log_dir=log_dir,
        startup_delay=float(raw_settings.get("startup_delay", 0.5)),
    )

    specs: list[ProcessSpec] = []
    known_names: set[str] = set()
    for item in data.get("process", []):
        name = str(item["name"])
        if name in known_names:
            raise ValueError(f"Duplicate process name in config: {name}")
        known_names.add(name)

        raw_cwd = item.get("cwd")
        working_directory = (
            _resolve_path(str(raw_cwd), config_directory)
            if raw_cwd is not None
            else None
        )
        specs.append(
            ProcessSpec(
                name=name,
                command=str(item["command"]).strip(),
                setup=tuple(str(command) for command in item.get("setup", [])),
                working_directory=working_directory,
                enabled=bool(item.get("enabled", True)),
                restart=bool(item.get("restart", True)),
                restart_delay=float(item.get("restart_delay", 2.0)),
                log_file=log_dir / item.get("log", f"{name}.log"),
            )
        )

    return settings, specs
