"""Owned follow, recording and policy processes. ROS callbacks never wait for a child."""

import json
import os
from pathlib import Path
import signal
import subprocess
import time

from .runtime_paths import runtime_workspace


class TaskManager:
    def __init__(self, python, runner, config, log_dir, record_ports=(5565, 5566), policy_ports=(5575, 5576)):
        # Capture invocation paths before the child changes to the ROS workspace.
        # abspath keeps a virtualenv interpreter symlink inside its environment.
        self.python = os.path.abspath(os.path.expanduser(python)) if python else python
        self.runner = os.path.abspath(os.path.expanduser(runner)) if runner else runner
        self.config = os.path.abspath(os.path.expanduser(config))
        # Empty python/runner/log_dir means: resolve from the runtime config in start().
        self.log_dir = Path(os.path.abspath(os.path.expanduser(log_dir))) if log_dir else None
        self.ports = {"follow": record_ports, "record": record_ports, "policy": policy_ports}
        self.proc = None
        self.mode, self.stopping_at, self.log, self.log_path = None, None, None, None
        self.last_exit = None
        self._ready = False

    def start(self, mode):
        self.finished()
        if self.proc is not None:
            raise ValueError("A task is running or still stopping; wait for its exit before switching")
        if mode not in self.ports:
            raise ValueError("Expected follow, record or policy")
        try:
            cfg = json.loads(Path(self.config).read_text())
            if mode in ("follow", "record") and (not cfg.get("leader_port") or not Path(cfg["leader_port"]).exists()):
                raise ValueError("Configure an existing SO101 leader_port before starting teleoperation")
            if mode == "policy" and (not cfg.get("policy_path") or not Path(cfg["policy_path"]).is_dir()):
                raise ValueError(
                    "Configure an existing local pretrained_model directory before policy execution"
                )
            # Executables and cwd belong to the checkout, independently of profile location.
            # Explicit ROS paths win, followed by runtime configuration overrides.
            requested_runner = self.runner or cfg.get("task_runner")
            try:
                workspace = runtime_workspace(__file__)
            except ValueError:
                if not requested_runner:
                    raise
                workspace = Path(os.path.abspath(os.path.expanduser(requested_runner))).parent
            python = self.python or cfg.get("task_python") or ""
            python = os.path.abspath(os.path.expanduser(python)) if python else python
            runner = requested_runner or str(workspace / "runtime" / "task_runner.py")
            runner = os.path.abspath(os.path.expanduser(runner))
            log_dir = (
                self.log_dir
                if self.log_dir is not None
                else Path(cfg.get("task_log_dir") or str(workspace.parent / "logs" / "tasks"))
            )
            log_dir = Path(os.path.abspath(os.path.expanduser(log_dir)))
            if not Path(python).is_file() or not Path(runner).is_file():
                raise ValueError("Python3.12 environment or task runner is missing")
        except (OSError, json.JSONDecodeError, TypeError) as exc:
            raise ValueError("Invalid task configuration: " + str(exc)) from exc
        self.log_dir = log_dir
        log_dir.mkdir(parents=True, exist_ok=True)
        self.log_path = log_dir / f"{mode}-{time.time_ns()}.log"
        self.log = self.log_path.open("w")
        cp, op = self.ports[mode]
        args = [
            python,
            "-u",
            runner,
            "--mode",
            mode,
            "--config",
            self.config,
            "--command-port",
            str(cp),
            "--observation-port",
            str(op),
        ]
        try:
            self.proc = subprocess.Popen(
                args,
                stdout=self.log,
                stderr=subprocess.STDOUT,
                start_new_session=True,
                cwd=str(workspace),
            )
        except OSError as exc:
            self.log.close()
            self.log = None
            raise ValueError("Could not start task: " + str(exc)) from exc
        self.mode, self.stopping_at, self.last_exit = mode, None, None
        self._ready = False

    def stop(self):
        if self.proc is None or self.proc.poll() is not None or self.stopping_at is not None:
            return
        self.stopping_at = time.monotonic()
        try:
            os.killpg(self.proc.pid, signal.SIGINT)
        except ProcessLookupError:
            pass

    def finished(self):
        if self.proc is None:
            return False
        if self.proc.poll() is None and self.stopping_at is not None:
            age = time.monotonic() - self.stopping_at
            if age > 30.0:
                try:
                    os.killpg(self.proc.pid, signal.SIGKILL if age > 35.0 else signal.SIGTERM)
                except ProcessLookupError:
                    pass
        if self.proc.poll() is None:
            return False
        self.last_exit = self.proc.returncode
        self.proc.wait()
        self.proc, self.mode, self.stopping_at = None, None, None
        if self.log is not None:
            self.log.close()
            self.log = None
        return True

    def status(self):
        alive = self.proc is not None and self.proc.poll() is None
        if alive and self.mode == "follow" and not self._ready and self.log_path is not None:
            try:
                # Bounded read; the worker flushes this marker only after devices connect and the first direct target is sent.
                with self.log_path.open("rb") as stream:
                    stream.seek(max(0, self.log_path.stat().st_size - 65536))
                    self._ready = any(line.startswith(b"Follow ready:") for line in stream.read().splitlines())
            except OSError:
                pass
        return dict(
            mode=self.mode,
            pid=self.proc.pid if self.proc is not None else None,
            stopping=self.stopping_at is not None,
            last_exit=self.last_exit,
            log=str(self.log_path) if self.log_path is not None else None,
            ready=alive and self.mode == "follow" and self._ready and self.stopping_at is None,
        )

    def close(self):
        self.stop()
        deadline = time.monotonic() + 36.0
        while self.proc is not None and not self.finished() and time.monotonic() < deadline:
            time.sleep(0.02)
