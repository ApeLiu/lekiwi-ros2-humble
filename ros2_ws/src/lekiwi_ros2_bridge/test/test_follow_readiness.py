"""Follow readiness is a live worker state, not merely successful process creation."""

import importlib.util
from pathlib import Path
from types import SimpleNamespace

import pytest

from lekiwi_ros2_bridge.tasks import TaskManager


def test_follow_status_waits_for_worker_ready_and_rejects_exited_worker(tmp_path):
    manager = TaskManager("", "", "", str(tmp_path))
    manager.mode = "follow"
    code = [None]
    manager.proc = SimpleNamespace(pid=123, poll=lambda: code[0])
    manager.log_path = tmp_path / "follow.log"
    manager.log_path.write_text("Follow initial feedback: shoulder=20\n")
    assert manager.status()["ready"] is False
    with manager.log_path.open("a") as stream:
        stream.write("Follow ready: leader only, base stationary\n")
    assert manager.status()["ready"] is True
    code[0] = 1
    assert manager.status()["ready"] is False


def load_waiter():
    path = Path(__file__).resolve().parents[3] / "scripts/wait_follow_ready.py"
    spec = importlib.util.spec_from_file_location("wait_follow_ready", path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def test_waiter_requires_connected_follow_mode_and_ready_task():
    check = load_waiter().follow_ready
    status = dict(mode="follow", host_connected=True, estop=False,
                  task=dict(mode="follow", pid=123, ready=False, stopping=False))
    assert check(status) is False
    status["task"]["ready"] = True
    assert check(status) is True
    status["host_connected"] = False
    assert check(status) is False
    status["task"]["pid"] = None
    with pytest.raises(RuntimeError, match="退出"):
        check(status)


def test_waiter_rejects_estop_or_changed_owner():
    check = load_waiter().follow_ready
    with pytest.raises(RuntimeError, match="急停"):
        check(dict(estop=True))
    with pytest.raises(RuntimeError, match="退出"):
        check(dict(mode="ros", estop=False, task=dict(pid=None)))
