"""Startup, monitoring, restart and shutdown of all configured processes."""

from __future__ import annotations

import signal
import time

from .config import ManagerSettings, ProcessSpec
from .process import ManagedProcess


class ProcessSupervisor:
    def __init__(
        self,
        settings: ManagerSettings,
        process_specs: list[ProcessSpec],
    ) -> None:
        self.settings = settings
        self.processes = [
            ManagedProcess(spec) for spec in process_specs if spec.enabled
        ]
        self.stopping = False

    def request_stop(self, _signum=None, _frame=None) -> None:
        self.stopping = True

    def run(self) -> int:
        if not self.processes:
            print("No enabled processes in config.")
            return 1

        signal.signal(signal.SIGINT, self.request_stop)
        signal.signal(signal.SIGTERM, self.request_stop)

        for process in self.processes:
            process.start()
            time.sleep(self.settings.startup_delay)

        try:
            self._monitor()
        finally:
            for process in reversed(self.processes):
                process.stop()

        print("All G1 processes stopped.")
        return 0

    def _monitor(self) -> None:
        while not self.stopping:
            for process in self.processes:
                child = process.process
                if child is None or child.poll() is None:
                    continue

                return_code = child.returncode
                process.close_log()
                print(
                    f"[EXIT ] {process.spec.name:<24} code={return_code}",
                    flush=True,
                )
                if process.spec.restart and not self.stopping:
                    time.sleep(process.spec.restart_delay)
                    process.start()
            time.sleep(0.5)
