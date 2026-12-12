"""Utility commands use the real motor-bus API over an in-memory port only."""

import importlib.util
import json
from pathlib import Path
import sys
from types import SimpleNamespace

import pytest

from lerobot.motors import Motor, MotorNormMode, SerialMotorsBus

SCRIPTS = Path(__file__).parents[3] / "scripts"


def load_script(name):
    spec = importlib.util.spec_from_file_location(name, SCRIPTS / f"{name}.py")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


class MemoryPort:
    def __init__(self, responsive, requested=range(1, 10)):
        self.responsive = set(responsive)
        self.torque = dict.fromkeys(requested, True)
        self.events = []
        self.closed = False

    def read_register_with_error(self, motor_id, register, **kwargs):
        self.events.append(("read", motor_id, register))
        assert register == "model_number", "utilities must not read or command positions"
        if motor_id not in self.responsive:
            raise OSError("simulated offline motor")
        return 777, 0

    def sync_read_register_with_error(self, ids, register, **kwargs):
        self.events.append(("read_firmware", tuple(ids), register))
        assert register in ("firmware_major_version", "firmware_minor_version")
        return [(1, 0) for _ in ids]

    def set_torque(self, ids, enabled, **kwargs):
        self.events.append(("torque", tuple(ids), enabled))
        assert not enabled, "release must never enable torque"
        for motor_id in ids:
            if motor_id in self.responsive:
                self.torque[motor_id] = False
        return {motor_id: "offline" for motor_id in ids if motor_id not in self.responsive}

    def close(self):
        self.events.append(("close",))
        self.closed = True


def attach_port(bus, port):
    def open_port():
        port.events.append(("open",))
        return port

    # Preserve connect, handshake, ping, per-motor torque and disconnect logic.
    bus._open_bus = open_port
    return bus


@pytest.mark.parametrize("responsive", [range(1, 10), range(1, 7), ()])
def test_id_scan_keeps_missing_id_results_without_releasing_torque(monkeypatch, responsive):
    import lerobot.motors as motors

    script = load_script("check_servo_ids")
    port = MemoryPort(responsive)
    buses = []

    def make_bus(path, motor_map):
        bus = attach_port(SerialMotorsBus(path, motor_map), port)
        buses.append(bus)
        return bus

    monkeypatch.setattr(motors, "SerialMotorsBus", make_bus)
    assert script.scan("FAKE_ONLY") == {i: 777 for i in responsive}
    assert port.torque == dict.fromkeys(range(1, 10), True)
    assert not any(event[0] == "torque" for event in port.events)
    assert port.closed
    assert not buses[0].is_connected


def release_command(tmp_path, monkeypatch, responsive, *, device="follower", yes=True):
    import lerobot.robots.lekiwi as robots
    import lerobot.teleoperators.so_leader as leaders

    requested = range(1, 10) if device == "follower" else range(1, 7)
    port = MemoryPort(responsive, requested)
    bus = attach_port(SerialMotorsBus("FAKE_ONLY", {
        f"motor_{i}": Motor(i, "sts3215", MotorNormMode.DEGREES) for i in requested
    }), port)
    hardware = SimpleNamespace(bus=bus)
    monkeypatch.setattr(robots, "LeKiwi", lambda config: hardware)
    monkeypatch.setattr(leaders, "SO101Leader", lambda config: hardware)
    serial = tmp_path / "fake-port"
    serial.touch()
    config = tmp_path / "runtime.json"
    config.write_text(json.dumps({
        "robot_port": str(serial), "robot_id": "fake",
        "leader_port": str(serial), "leader_id": "fake", "use_base": True,
    }))
    args = ["release_arm_torque.py", "--config", str(config), "--device", device]
    if yes:
        args.append("--yes")
    monkeypatch.setattr(sys, "argv", args)
    return load_script("release_arm_torque"), bus, port


@pytest.mark.parametrize("offline", [1, 5, 9])
def test_rescue_releases_every_responsive_motor_despite_one_offline(
    tmp_path, monkeypatch, capsys, offline
):
    script, bus, port = release_command(
        tmp_path, monkeypatch, [i for i in range(1, 10) if i != offline]
    )
    assert script.main() == 1
    assert port.torque == {i: i == offline for i in range(1, 10)}
    assert [event[1] for event in port.events if event[0] == "torque"] == [
        (1,), (2,), (3,), (4,), (5,), (6,), (7,), (8,), (9,)
    ]
    output = capsys.readouterr()
    assert "8/9" in output.out
    assert f"motor_{offline}" in output.err
    assert not any(event[0] == "read" for event in port.events), "rescue must bypass global handshake"
    assert port.closed
    assert not bus.is_connected


def test_rescue_reports_no_confirmed_release_when_every_motor_is_offline(tmp_path, monkeypatch, capsys):
    script, bus, port = release_command(tmp_path, monkeypatch, [])
    assert script.main() == 1
    assert all(port.torque.values())
    output = capsys.readouterr()
    assert "0/9" in output.out
    assert "motor_1" in output.err and "motor_9" in output.err
    assert port.closed
    assert not bus.is_connected


@pytest.mark.parametrize("device,count", [("follower", 9), ("leader", 6)])
def test_rescue_reports_complete_success_only_after_all_motors_acknowledge(
    tmp_path, monkeypatch, capsys, device, count
):
    script, bus, port = release_command(tmp_path, monkeypatch, range(1, count + 1), device=device)
    assert script.main() == 0
    assert not any(port.torque.values())
    assert capsys.readouterr().err == ""
    assert not any(event[0] == "read" for event in port.events)
    assert port.closed
    assert not bus.is_connected


def test_rescue_cancel_does_not_open_or_mutate_the_bus(tmp_path, monkeypatch):
    script, bus, port = release_command(tmp_path, monkeypatch, range(1, 10), yes=False)
    monkeypatch.setattr("builtins.input", lambda prompt: "n")
    assert script.main() == 0
    assert port.events == []
    assert all(port.torque.values())
    assert not bus.is_connected
