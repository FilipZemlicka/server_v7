#!/usr/bin/env python3
from __future__ import annotations
import argparse, os, shlex, signal, subprocess, time
from dataclasses import dataclass
from pathlib import Path
try:
    import tomllib
except ModuleNotFoundError:
    import tomli as tomllib

@dataclass
class ProcessSpec:
    name: str
    command: str
    setup: list[str]
    cwd: str | None
    enabled: bool
    restart: bool
    restart_delay: float
    log_file: Path

class ManagedProcess:
    def __init__(self, spec: ProcessSpec):
        self.spec = spec
        self.process: subprocess.Popen | None = None
        self.log_handle = None

    def shell_command(self) -> str:
        parts = ['set -e'] + self.spec.setup
        if self.spec.cwd:
            parts.append(f"cd {shlex.quote(os.path.expanduser(self.spec.cwd))}")
        parts.append(f"exec {self.spec.command}")
        return ' && '.join(parts)

    def start(self) -> None:
        self.spec.log_file.parent.mkdir(parents=True, exist_ok=True)
        self.log_handle = self.spec.log_file.open('ab', buffering=0)
        cmd = self.shell_command()
        self.log_handle.write((f"\n\n===== {time.strftime('%Y-%m-%d %H:%M:%S')} START {self.spec.name} =====\n{cmd}\n").encode())
        self.process = subprocess.Popen(['bash','-lc',cmd], stdout=self.log_handle, stderr=subprocess.STDOUT, start_new_session=True)
        print(f"[START] {self.spec.name:<24} pid={self.process.pid} log={self.spec.log_file}")

    def close_log(self):
        if self.log_handle:
            self.log_handle.close()
            self.log_handle = None

    def stop(self, timeout: float = 8.0) -> None:
        if self.process is None or self.process.poll() is not None:
            self.close_log(); return
        print(f"[STOP ] {self.spec.name}")
        try:
            os.killpg(self.process.pid, signal.SIGINT)
            self.process.wait(timeout=timeout)
        except subprocess.TimeoutExpired:
            os.killpg(self.process.pid, signal.SIGTERM)
            try: self.process.wait(timeout=3)
            except subprocess.TimeoutExpired:
                os.killpg(self.process.pid, signal.SIGKILL)
                self.process.wait()
        except ProcessLookupError:
            pass
        finally:
            self.close_log()

def load_config(path: Path):
    with path.open('rb') as f:
        data = tomllib.load(f)
    settings = data.get('settings', {})
    log_dir = Path(os.path.expanduser(settings.get('log_dir','~/g1_logs')))
    specs=[]
    for item in data.get('process',[]):
        specs.append(ProcessSpec(
            name=item['name'], command=item['command'], setup=list(item.get('setup',[])), cwd=item.get('cwd'),
            enabled=bool(item.get('enabled',True)), restart=bool(item.get('restart',True)),
            restart_delay=float(item.get('restart_delay',2.0)), log_file=log_dir/item.get('log',f"{item['name']}.log")
        ))
    return settings,specs

def main():
    ap=argparse.ArgumentParser(); ap.add_argument('config',type=Path); args=ap.parse_args()
    settings,specs=load_config(args.config.expanduser().resolve())
    active=[ManagedProcess(s) for s in specs if s.enabled]
    if not active:
        print('No enabled processes in config.'); return 1
    stopping=False
    def request_stop(signum,frame):
        nonlocal stopping; stopping=True
    signal.signal(signal.SIGINT,request_stop); signal.signal(signal.SIGTERM,request_stop)
    print(f"Config: {args.config}")
    for p in active:
        p.start(); time.sleep(float(settings.get('startup_delay',0.5)))
    try:
        while not stopping:
            for p in active:
                if p.process and p.process.poll() is not None:
                    code=p.process.returncode; p.close_log(); print(f"[EXIT ] {p.spec.name:<24} code={code}")
                    if p.spec.restart and not stopping:
                        time.sleep(p.spec.restart_delay); p.start()
            time.sleep(0.5)
    finally:
        for p in reversed(active): p.stop()
    print('All G1 processes stopped.'); return 0

if __name__=='__main__':
    raise SystemExit(main())
