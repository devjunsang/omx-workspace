"""Manage the optional local Isaac Sim process without affecting ROS bringup."""
import os
from pathlib import Path
import signal
from subprocess import DEVNULL, STDOUT, Popen, TimeoutExpired
from threading import Lock
import time

STARTUP_TIMEOUT_S = 60


class IsaacLauncher:
    def __init__(self, executable: Path, logs: Path):
        self.executable = executable
        self.logs = logs
        self.lock = Lock()
        self.process = None
        self.started = 0.0
        self.attempt = 0
        self.state = "idle"
        self.log_path = None
        self.exit_code = None

    def _snapshot(self):
        return {
            "state": self.state,
            "log_file": self.log_path.name if self.log_path is not None else None,
            "exit_code": self.exit_code,
        }

    def _observe(self):
        if self.process is None:
            return
        code = self.process.poll()
        if code is not None:
            self.state = "stopped" if code == 0 else "failed"
            self.exit_code = code
            self.process = None
        elif self.state != "running":
            try:
                with self.log_path.open("rb") as file:
                    file.seek(max(0, os.fstat(file.fileno()).st_size - 65_536))
                    ready = b"app ready" in file.read()
            except OSError:
                ready = False
            if ready:
                self.state = "running"
            elif time.monotonic() - self.started >= STARTUP_TIMEOUT_S:
                self.state = "slow"

    def snapshot(self):
        with self.lock:
            self._observe()
            return self._snapshot()

    def start(self):
        with self.lock:
            self._observe()
            if self.process is not None:
                return 409, self._snapshot()
            self.attempt += 1
            filename = "isaac.log" if self.attempt == 1 else f"isaac-{self.attempt}.log"
            self.log_path = self.logs / filename
            self.exit_code = None
            try:
                with self.log_path.open("ab") as output:
                    self.process = Popen(
                        [os.fspath(self.executable)], stdin=DEVNULL,
                        stdout=output, stderr=STDOUT, start_new_session=True,
                    )
            except OSError:
                self.state = "failed"
                return 503, self._snapshot()
            self.started = time.monotonic()
            self.state = "starting"
            return 202, self._snapshot()

    def close(self):
        with self.lock:
            self._observe()
            process = self.process
            if process is None:
                return True
            for sig, wait_s in ((signal.SIGINT, 3), (signal.SIGTERM, 3), (signal.SIGKILL, 2)):
                try:
                    os.killpg(process.pid, sig)
                    process.wait(timeout=wait_s)
                    break
                except ProcessLookupError:
                    break
                except TimeoutExpired:
                    continue
            return process.poll() is not None
