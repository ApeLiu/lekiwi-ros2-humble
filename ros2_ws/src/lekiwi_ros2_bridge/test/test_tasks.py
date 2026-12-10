import json
import sys
import time
import pytest
from lekiwi_ros2_bridge.tasks import TaskManager


def test_owned_child_exclusivity_exit_and_nonblocking_stop(tmp_path):
    runner = tmp_path / "runner.py"
    runner.write_text("import time\ntime.sleep(60)\n")
    leader = tmp_path / "serial"
    leader.touch()
    checkpoint = tmp_path / "policy"
    checkpoint.mkdir()
    config = tmp_path / "runtime.json"
    config.write_text(json.dumps({"leader_port": str(leader), "policy_path": str(checkpoint)}))
    manager = TaskManager(sys.executable, str(runner), str(config), str(tmp_path / "logs"))
    try:
        manager.start("follow")
        assert manager.status()["mode"] == "follow"
        assert manager.proc.args[-4:] == ["--command-port", "5565", "--observation-port", "5566"]
        with pytest.raises(ValueError):
            manager.start("record")
        with pytest.raises(ValueError):
            manager.start("policy")
        started = time.monotonic()
        manager.stop()
        assert time.monotonic() - started < 0.2
        deadline = time.monotonic() + 4.0
        while not manager.finished() and time.monotonic() < deadline:
            time.sleep(0.02)
        assert manager.proc is None
        manager.start("policy")
        assert manager.status()["mode"] == "policy"
    finally:
        manager.close()


def test_missing_hardware_or_model_fails_before_spawn(tmp_path):
    runner = tmp_path / "runner.py"
    runner.write_text('raise RuntimeError("must not run")')
    config = tmp_path / "config.json"
    config.write_text("{}")
    m = TaskManager(sys.executable, str(runner), str(config), str(tmp_path))
    with pytest.raises(ValueError):
        m.start("record")
    with pytest.raises(ValueError):
        m.start("follow")
    with pytest.raises(ValueError):
        m.start("policy")
    assert m.proc is None
