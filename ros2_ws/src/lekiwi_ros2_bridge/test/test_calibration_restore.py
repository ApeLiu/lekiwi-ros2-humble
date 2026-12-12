"""Restore transactions use simulated EEPROM and temporary backup files only."""

from dataclasses import asdict, replace
import json
from pathlib import Path

import pytest

from test_calibration_transactions import MOTOR, hardware, run_script


def snapshots(hw):
    return list(hw.cal_path.parent.glob("*.eeprom-before-restore-*.json"))


def add_wheel(hw):
    name = "base_left_wheel"
    saved = replace(hw.saved[MOTOR], id=7, homing_offset=0)
    original = replace(saved, homing_offset=531)
    hw.bus.motors[name] = None
    hw.bus.calibration[name] = saved
    hw.bus.actual[name] = original
    hw.saved[name] = saved
    hw.eeprom[name] = original
    hw.robot.base_motors = [name]
    # Saved files may contain motors absent from the active bus.
    hw.bus.calibration["unused_wheel"] = replace(saved, id=9)
    return name


def assert_unchanged_files(hw):
    assert hw.cal_path.read_bytes() == hw.cal_bytes
    assert hw.config.read_bytes() == hw.config_bytes


def test_restore_saves_actual_active_eeprom_before_first_torque_change(hardware, monkeypatch):
    hw = hardware
    wheel = add_wheel(hw)
    disable = hw.bus.disable_torque

    def require_backup(*args, **kwargs):
        paths = snapshots(hw)
        assert len(paths) == 1, "save original EEPROM before torque/lock writes"
        original = json.loads(paths[0].read_text())["calibration"]
        assert original == {name: asdict(value) for name, value in hw.eeprom.items()}
        assert original[wheel]["homing_offset"] == 531
        assert "unused_wheel" not in original
        disable(*args, **kwargs)

    monkeypatch.setattr(hw.bus, "disable_torque", require_backup)
    assert run_script("check_calibration.py", hw, monkeypatch, "--restore") == 0
    assert hw.bus.actual == hw.saved
    assert hw.bus.torque == 0
    assert_unchanged_files(hw)


@pytest.mark.parametrize("error", [ConnectionError, KeyboardInterrupt])
def test_restore_rolls_back_partial_second_motor_write(hardware, monkeypatch, error):
    hw = hardware
    wheel = add_wheel(hw)
    hw.bus.actual["arm_gripper"] = replace(hw.bus.actual["arm_gripper"], homing_offset=77)
    original = dict(hw.bus.actual)
    write = hw.bus.write_calibration
    first = True

    def interrupted(calibration, cache=True):
        nonlocal first
        if first:
            first = False
            for index, (name, value) in enumerate(calibration.items()):
                if index == 1:
                    raise error("injected second-motor write failure")
                hw.bus.actual[name] = value
        else:
            write(calibration, cache=cache)

    monkeypatch.setattr(hw.bus, "write_calibration", interrupted)
    assert run_script("check_calibration.py", hw, monkeypatch, "--restore") == 1
    assert hw.bus.actual == original
    assert hw.bus.actual[wheel].homing_offset == 531
    assert hw.bus.torque == 0
    assert hw.bus.events[-1] == ("disconnect", False)
    assert len(snapshots(hw)) == 1
    assert_unchanged_files(hw)


@pytest.mark.parametrize("failure", ["mismatch", "read-error", "interrupt", "wheel-mismatch"])
def test_restore_rolls_back_failed_readback(hardware, monkeypatch, failure):
    hw = hardware
    wheel = add_wheel(hw)
    read = hw.bus.read_calibration
    reads = 0

    def failed_readback():
        nonlocal reads
        reads += 1
        if reads == 2:
            if failure == "read-error":
                raise ConnectionError("injected readback failure")
            if failure == "interrupt":
                raise KeyboardInterrupt()
            result = read()
            motor = wheel if failure == "wheel-mismatch" else MOTOR
            result[motor] = replace(result[motor], homing_offset=999)
            return result
        return read()

    monkeypatch.setattr(hw.bus, "read_calibration", failed_readback)
    assert run_script("check_calibration.py", hw, monkeypatch, "--restore") == 1
    assert hw.bus.actual == hw.eeprom
    assert hw.bus.torque == 0
    assert_unchanged_files(hw)


@pytest.mark.parametrize("error", [OSError, KeyboardInterrupt])
def test_restore_failed_backup_never_mutates_hardware(hardware, monkeypatch, error):
    hw = hardware
    original_open = Path.open

    def fail_backup(path, *args, **kwargs):
        if ".eeprom-before-restore-" in path.name:
            raise error("injected backup failure")
        return original_open(path, *args, **kwargs)

    monkeypatch.setattr(Path, "open", fail_backup)
    assert run_script("check_calibration.py", hw, monkeypatch, "--restore") == 1
    assert hw.bus.actual == hw.eeprom
    assert hw.bus.events == [("disconnect", False)]
    assert hw.bus.torque == 1
    assert_unchanged_files(hw)


def test_restore_failed_rollback_reports_failure_and_continues_other_motors(hardware, monkeypatch, capsys):
    hw = hardware
    hw.bus.actual["arm_gripper"] = replace(hw.bus.actual["arm_gripper"], homing_offset=77)
    original = dict(hw.bus.actual)
    write = hw.bus.write_calibration
    first = True
    attempts = 0

    def failed_rollback(calibration, cache=True):
        nonlocal first, attempts
        if first:
            first = False
            write(calibration, cache=cache)
            raise ConnectionError("injected write failure")
        if MOTOR in calibration:
            attempts += 1
            raise ConnectionError("injected persistent motor failure")
        write(calibration, cache=cache)

    monkeypatch.setattr(hw.bus, "write_calibration", failed_rollback)
    assert run_script("check_calibration.py", hw, monkeypatch, "--restore") == 1
    assert 1 < attempts <= 3, "retry recovery a bounded number of times"
    assert hw.bus.actual["arm_gripper"] == original["arm_gripper"]
    assert hw.bus.actual[MOTOR] != original[MOTOR]
    assert hw.bus.torque == 0
    output = capsys.readouterr().out
    assert "回滚失败" in output
    assert "恢复完成" not in output
    assert str(snapshots(hw)[0]) in output


def test_restore_retries_rollback_readback_error(hardware, monkeypatch):
    hw = hardware
    write = hw.bus.write_calibration
    read = hw.bus.read_calibration
    first = True
    reads = 0

    def fail_after_write(calibration, cache=True):
        nonlocal first
        write(calibration, cache=cache)
        if first:
            first = False
            raise ConnectionError("injected write failure")

    def transient_read_failure():
        nonlocal reads
        reads += 1
        if reads == 2:
            raise ConnectionError("injected rollback readback failure")
        return read()

    monkeypatch.setattr(hw.bus, "write_calibration", fail_after_write)
    monkeypatch.setattr(hw.bus, "read_calibration", transient_read_failure)
    assert run_script("check_calibration.py", hw, monkeypatch, "--restore") == 1
    assert reads >= 3
    assert hw.bus.actual == hw.eeprom
    assert hw.bus.torque == 0


def test_diagnostic_has_no_backups_and_preserves_real_wheel_offset(hardware, monkeypatch):
    hw = hardware
    wheel = add_wheel(hw)
    hw.bus.actual[MOTOR] = hw.saved[MOTOR]
    original = dict(hw.bus.actual)
    assert run_script("check_calibration.py", hw, monkeypatch) == 0
    assert hw.bus.actual == original
    assert hw.bus.actual[wheel].homing_offset == 531
    assert hw.bus.events == [("disconnect", False)]
    assert not snapshots(hw)
    assert_unchanged_files(hw)


@pytest.mark.parametrize("error", [OSError, KeyboardInterrupt])
def test_restore_failed_backup_flush_never_mutates_hardware(hardware, monkeypatch, error):
    import os

    hw = hardware

    def fail_flush(fd):
        raise error("injected backup persistence failure")

    monkeypatch.setattr(os, "fsync", fail_flush)
    assert run_script("check_calibration.py", hw, monkeypatch, "--restore") == 1
    assert hw.bus.actual == hw.eeprom
    assert hw.bus.events == [("disconnect", False)]
    assert hw.bus.torque == 1
    assert_unchanged_files(hw)


@pytest.mark.parametrize("error", [ConnectionError, KeyboardInterrupt])
def test_restore_rolls_back_failure_during_torque_disable(hardware, monkeypatch, error):
    hw = hardware
    hw.bus.fail_stage, hw.bus.error = "torque", error
    assert run_script("check_calibration.py", hw, monkeypatch, "--restore") == 1
    assert hw.bus.actual == hw.eeprom
    assert hw.bus.torque == 0
    assert len(snapshots(hw)) == 1
    assert_unchanged_files(hw)


def test_restore_failed_rollback_readback_is_bounded_and_not_reported_as_success(hardware, monkeypatch, capsys):
    hw = hardware
    write = hw.bus.write_calibration
    read = hw.bus.read_calibration
    first = True
    reads = 0

    def fail_after_write(calibration, cache=True):
        nonlocal first
        write(calibration, cache=cache)
        if first:
            first = False
            raise ConnectionError("injected write failure")

    def failed_rollback_readback():
        nonlocal reads
        reads += 1
        if reads > 1:
            raise ConnectionError("injected persistent rollback read failure")
        return read()

    monkeypatch.setattr(hw.bus, "write_calibration", fail_after_write)
    monkeypatch.setattr(hw.bus, "read_calibration", failed_rollback_readback)
    assert run_script("check_calibration.py", hw, monkeypatch, "--restore") == 1
    assert 2 < reads <= 4, "rollback readback must stop after bounded recovery attempts"
    assert hw.bus.torque == 0
    output = capsys.readouterr().out
    assert "回滚失败" in output
    assert "已回滚原 EEPROM" not in output
    assert "恢复完成" not in output
