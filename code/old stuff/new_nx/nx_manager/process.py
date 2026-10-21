"""Lifecycle of one child process."""

from __future__ import annotations

import os
import shlex
import signal
import subprocess
import time
from typing import BinaryIO

from .config import ProcessSpec


class ManagedProcess:
    def __init__(self, spec: ProcessSpec) -> None:
        self.spec = spec
        self.process: subprocess.Popen[bytes] | None = None
        self._log_handle: BinaryIO | None = None

    def _shell_command(self) -> str:
        commands = ["set -e", *self.spec.setup]
        if self.spec.working_directory is not None:
            commands.append(f"cd {shlex.quote(str(self.spec.working_directory))}")
        commands.append(f"exec {self.spec.command}")
        return " && ".join(commands)

    def start(self) -> None:
        self.spec.log_file.parent.mkdir(parents=True, exist_ok=True)
        self._log_handle = self.spec.log_file.open("ab", buffering=0)
        command = self._shell_command()
        header = (
            f"\n\n===== {time.strftime('%Y-%m-%d %H:%M:%S')} "
            f"START {self.spec.name} =====\n{command}\n"
        )
        self._log_handle.write(header.encode())
        self.process = subprocess.Popen(
            ["bash", "-lc", command],
            stdout=self._log_handle,
            stderr=subprocess.STDOUT,
            start_new_session=True,
        )
        print(
            f"[START] {self.spec.name:<24} "
            f"pid={self.process.pid} log={self.spec.log_file}",
            flush=True,
        )

    def close_log(self) -> None:
        if self._log_handle is not None:
            self._log_handle.close()
            self._log_handle = None

    def stop(self, timeout: float = 8.0) -> None:
        if self.process is None or self.process.poll() is not None:
            self.close_log()
            return

        print(f"[STOP ] {self.spec.name}", flush=True)
        try:
            os.killpg(self.process.pid, signal.SIGINT)
            self.process.wait(timeout=timeout)
        except subprocess.TimeoutExpired:
            os.killpg(self.process.pid, signal.SIGTERM)
            try:
                self.process.wait(timeout=3)
            except subprocess.TimeoutExpired:
                os.killpg(self.process.pid, signal.SIGKILL)
                self.process.wait()
        except ProcessLookupError:
            pass
        finally:
            self.close_log()
