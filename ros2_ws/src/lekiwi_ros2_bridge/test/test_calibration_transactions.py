"""Calibration scripts run against register banks and temporary files only."""

from dataclasses import asdict, replace
import json
from pathlib import Path
import runpy
import sys
from types import SimpleNamespace

import pytest

from lerobot.motors import MotorCalibration

SCRIPTS = Path(__file__).parents[3] / "scripts"
MOTOR = "arm_shoulder_pan"


class CalibrationBus:
    def __init__(self, calibration, directory):
        self.calibration = dict(calibration)
        self.actual = dict(calibration)
        self.motors = dict.fromkeys(calibration)
        self.directory = directory
        self.events = []
        self.is_connected = False
        self.torque = 1
        self.lock = 1
        self.goal = 850
        self.fail_stage = None
        self.error = RuntimeError
        self.rollback_failure = False
        self.written = False

    def fault(self, stage):
        if self.fail_stage == stage:
            self.fail_stage = None
            raise self.error("injected " + stage)

    def connect(self):
        self.is_connected = True

    def disconnect(self, disable_torque=True):
        self.events.append(("disconnect", disable_torque))
        if disable_torque:
            self.disable_torque()
        self.is_connected = False

    def _definition(self, motor):
        return SimpleNamespace(homing_offset_sign=-1)

    def disable_torque(self, motors=None, **kwargs):
        self.events.append(("torque", motors))
        self.torque = self.lock = 0
        self.fault("torque")

    def read(self, register, motor, **kwargs):
        return {"Goal_Position": self.goal, "Torque_Enable": self.torque, "Lock": self.lock}[register]

    def sync_read(self, register, motors=None, *, normalize=True, **kwargs):
        assert register == "Present_Position"
        if MOTOR not in self.actual:
            return {"shoulder_pan": 0.0}
        # Physical angle is fixed; reported position shifts inversely to homing offset.
        return {MOTOR: (1250 - self.actual[MOTOR].homing_offset) % 4096}

    def read_calibration(self):
        actual = dict(self.actual)
        if self.written and self.fail_stage == "verify":
            self.fail_stage = None
            actual[MOTOR] = replace(actual[MOTOR], range_max=4000)
        return actual

    def write_calibration(self, calibration, cache=True):
        self.events.append(("calibration", dict(calibration)))
        assert self.torque == self.lock == 0, "EEPROM write requires torque off and lock open"
        if self.rollback_failure and self.written:
            raise RuntimeError("injected rollback failure")
        self.actual.update(calibration)
        self.written = True
        self.fault("calibration")
        if cache:
            self.calibration = dict(calibration)

    def write(self, register, motor, value, **kwargs):
        assert register == "Goal_Position"
        self.goal = value
        self.events.append(("goal", value))
        self.fault("goal")

    def sync_write(self, register, values, **kwargs):
        self.write(register, next(iter(values)), next(iter(values.values())))

    def _same_calibration(self, name, actual):
        saved = self.calibration[name]
        return all(getattr(saved, f) == getattr(actual, f) for f in ("homing_offset", "range_min", "range_max"))


@pytest.fixture
def hardware(tmp_path, monkeypatch):
    import lerobot.robots.lekiwi as robots
    import lerobot.teleoperators.so_leader as leaders

    saved = {
        MOTOR: MotorCalibration(id=1, drive_mode=0, homing_offset=156, range_min=600, range_max=3400),
        "arm_gripper": MotorCalibration(id=6, drive_mode=0, homing_offset=12, range_min=900, range_max=2200),
    }
    cal_path = tmp_path / "calibration.json"
    cal_path.write_text(json.dumps({k: asdict(v) for k, v in saved.items()}))
    config = tmp_path / "runtime.json"
    port = tmp_path / "fake-port"
    port.touch()
    config.write_text(json.dumps({
        "robot_port": str(port), "leader_port": str(port), "robot_id": "fake", "leader_id": "fake",
        "use_base": False, "max_relative_target_degrees": 5,
        "follow_joint_offsets_degrees": {MOTOR + ".pos": -90, "arm_gripper.pos": 1},
    }))
    bus = CalibrationBus(saved, tmp_path)
    # EEPROM is deliberately different: rollback must restore this, not the saved file.
    bus.actual[MOTOR] = replace(saved[MOTOR], homing_offset=250, range_min=700)
    leader_bus = CalibrationBus({"shoulder_pan": saved[MOTOR]}, tmp_path)
    robot = SimpleNamespace(bus=bus, calibration=dict(saved), calibration_fpath=cal_path, base_motors=[])

    def save():
        cal_path.write_text(json.dumps({k: asdict(v) for k, v in robot.calibration.items()}))
        bus.fault("save")

    robot._save_calibration = save

    class Leader:
        bus = leader_bus

        @property
        def is_connected(self):
            return self.bus.is_connected

        def connect(self, **kwargs):
            self.bus.connect()
            self.bus.disable_torque()  # Real SOLeader.connect() calls configure().

        def get_action(self):
            return {"shoulder_pan.pos": 0.0}

        def disconnect(self):
            self.bus.disconnect()

    monkeypatch.setattr(robots, "LeKiwi", lambda cfg: robot)
    monkeypatch.setattr(leaders, "SO101Leader", lambda cfg: Leader())
    monkeypatch.setattr("builtins.input", lambda prompt: "")
    return SimpleNamespace(robot=robot, bus=bus, leader=leader_bus, config=config, cal_path=cal_path,
                           saved=dict(saved), eeprom=dict(bus.actual), config_bytes=config.read_bytes(),
                           cal_bytes=cal_path.read_bytes(), original_goal=bus.goal)


def run_script(name, hw, monkeypatch, *args):
    monkeypatch.setattr(sys, "argv", [name, "--config", str(hw.config), *args])
    module = runpy.run_path(str(SCRIPTS / name))
    return module["main"]()


def test_recenter_preview_has_no_torque_configuration_or_file_writes(hardware, monkeypatch):
    hw = hardware
    assert run_script("recenter_shoulder_pan.py", hw, monkeypatch) == 0
    assert hw.bus.events == [("disconnect", False)]
    assert hw.leader.events == [("disconnect", False)]
    assert hw.bus.actual == hw.eeprom
    assert hw.config.read_bytes() == hw.config_bytes
    assert hw.cal_path.read_bytes() == hw.cal_bytes
    assert not list(hw.config.parent.glob("*.before-recenter-*"))


def test_recenter_apply_uses_actual_offset_and_backs_up_before_torque(hardware, monkeypatch):
    hw = hardware
    disable = hw.bus.disable_torque

    def assert_backups(*args, **kwargs):
        assert list(hw.config.parent.glob("calibration.json.before-recenter-*"))
        assert list(hw.config.parent.glob("runtime.json.before-recenter-*"))
        snapshot = list(hw.config.parent.glob("*.eeprom-before-recenter-*.json"))
        assert snapshot, "persist actual EEPROM before the first mutation"
        assert json.loads(snapshot[0].read_text())["calibration"][MOTOR]["homing_offset"] == 250
        disable(*args, **kwargs)

    monkeypatch.setattr(hw.bus, "disable_torque", assert_backups)
    assert run_script("recenter_shoulder_pan.py", hw, monkeypatch, "--apply") == 0
    actual = hw.bus.actual[MOTOR]
    assert (actual.homing_offset, actual.range_min, actual.range_max) == (-798, 0, 4095)
    assert hw.robot.calibration["arm_gripper"] == hw.saved["arm_gripper"]
    assert hw.bus.actual["arm_gripper"] == hw.saved["arm_gripper"]
    cfg = json.loads(hw.config.read_text())
    assert cfg["follow_joint_offsets_degrees"] == {"arm_gripper.pos": 1}
    assert cfg["max_relative_target_degrees"] == 180
    assert hw.bus.goal == 2048
    assert hw.bus.torque == 0
    assert hw.leader.events == [("disconnect", False)]


@pytest.mark.parametrize("stage", ["torque", "calibration", "goal", "verify", "save", "runtime"])
@pytest.mark.parametrize("error", [RuntimeError, KeyboardInterrupt])
def test_recenter_rolls_back_every_mutation_failure(hardware, monkeypatch, stage, error):
    hw = hardware
    hw.bus.fail_stage, hw.bus.error = stage, error
    if stage == "runtime":
        original = Path.write_text

        def fail_runtime(path, data, *args, **kwargs):
            result = original(path, data, *args, **kwargs)
            if path == hw.config:
                hw.bus.fault("runtime")
            return result

        monkeypatch.setattr(Path, "write_text", fail_runtime)
    assert run_script("recenter_shoulder_pan.py", hw, monkeypatch, "--apply") == 1
    assert hw.bus.actual == hw.eeprom
    assert hw.bus.goal == hw.original_goal
    assert hw.robot.calibration == hw.saved
    assert hw.bus.calibration == hw.saved
    assert hw.config.read_bytes() == hw.config_bytes
    assert hw.cal_path.read_bytes() == hw.cal_bytes
    assert hw.bus.torque == 0
    assert hw.leader.events == [("disconnect", False)]


def test_recenter_reports_failed_rollback_truthfully(hardware, monkeypatch, capsys):
    hw = hardware
    hw.bus.fail_stage = "save"
    hw.bus.rollback_failure = True
    assert run_script("recenter_shoulder_pan.py", hw, monkeypatch, "--apply") == 1
    output = capsys.readouterr().out
    assert "回滚失败" in output
    assert "未提交写入" not in output
    assert hw.config.read_bytes() == hw.config_bytes
    assert hw.cal_path.read_bytes() == hw.cal_bytes


@pytest.mark.parametrize("restore", [False, True])
def test_calibration_diagnostic_only_disables_torque_when_restoring(hardware, monkeypatch, restore):
    hw = hardware
    args = ("--restore",) if restore else ()
    assert run_script("check_calibration.py", hw, monkeypatch, *args) == (0 if restore else 1)
    if restore:
        assert hw.bus.actual == hw.saved
        assert hw.bus.torque == 0
    else:
        assert hw.bus.events == [("disconnect", False)]
        assert hw.bus.actual == hw.eeprom
