"""Read real profiles and calibration limits without starting ROS or Qt."""

import argparse
import ast
import json
import math
import os
from pathlib import Path
import sys

import pytest


SCRIPT = Path(__file__).resolve().parents[3] / "scripts/keyboard_teleop.py"
JOINTS = ("shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll")


@pytest.fixture
def keyboard(tmp_path, monkeypatch):
    workspace = tmp_path / "checkout/ros2_ws"
    default = workspace / "config/runtime.json"
    default.parent.mkdir(parents=True)
    default.write_text(json.dumps({"robot_id": "default_robot"}))
    selected = tmp_path / "profiles with spaces/active robot.json"
    selected.parent.mkdir()
    selected.write_text(json.dumps({"robot_id": "active_robot"}))
    calibration = tmp_path / "calibration"
    calibration_dir = calibration / "robots/lekiwi"
    calibration_dir.mkdir(parents=True)
    for robot_id, low, high in (("default_robot", 1600, 2400), ("active_robot", 100, 3900)):
        (calibration_dir / f"{robot_id}.json").write_text(json.dumps({
            f"arm_{name}": {"id": index, "range_min": low, "range_max": high}
            for index, name in enumerate(JOINTS, 1)
        }))
    monkeypatch.setenv("HF_LEROBOT_CALIBRATION", str(calibration))
    monkeypatch.delenv("RUNTIME_CONFIG", raising=False)
    monkeypatch.delenv("DISPLAY", raising=False)
    monkeypatch.delenv("WAYLAND_DISPLAY", raising=False)
    tree = ast.parse(SCRIPT.read_text())
    nodes = [node for node in tree.body if isinstance(node, (ast.Assign, ast.FunctionDef))
             or isinstance(node, ast.ClassDef) and node.name == "KeyboardTeleop"]
    namespace = dict(argparse=argparse, json=json, math=math, os=os, Path=Path, sys=sys,
                     __doc__="keyboard control", __file__=str(workspace / "scripts/keyboard_teleop.py"),
                     JOINTS=JOINTS, Node=object)
    exec(compile(ast.Module(body=nodes, type_ignores=[]), str(SCRIPT), "exec"), namespace)
    return namespace, workspace, selected, calibration_dir


def test_selected_profile_allows_valid_outward_goal_at_45_degrees(keyboard):
    namespace, _, selected, _ = keyboard
    limits = namespace["read_arm_limits"](selected)
    node = namespace["KeyboardTeleop"].__new__(namespace["KeyboardTeleop"])
    node.targets, node.sent = {}, {}
    goal = node.track("shoulder_pan", math.radians(45), 1, math.radians(6),
                      -limits["shoulder_pan"], limits["shoulder_pan"])
    assert math.degrees(limits["shoulder_pan"]) == pytest.approx(165.03296703296704)
    assert math.degrees(goal) == pytest.approx(51.0)


@pytest.mark.parametrize("environment_value", [None, ""])
def test_default_profile_remains_available_without_options(keyboard, monkeypatch, environment_value):
    namespace, _, _, _ = keyboard
    if environment_value is not None:
        monkeypatch.setenv("RUNTIME_CONFIG", environment_value)
    limits = namespace["read_arm_limits"]()
    assert math.degrees(limits["shoulder_pan"]) == pytest.approx(33.16483516483516)


def test_runtime_config_environment_selects_profile(keyboard, monkeypatch):
    namespace, _, selected, _ = keyboard
    monkeypatch.setenv("RUNTIME_CONFIG", str(selected))
    assert math.degrees(namespace["read_arm_limits"]()["shoulder_pan"]) == pytest.approx(165.03296703296704)


@pytest.mark.parametrize("path_kind", ["relative with spaces", "home expansion"])
def test_explicit_profile_resolves_paths_and_overrides_environment(keyboard, monkeypatch, path_kind):
    namespace, workspace, selected, _ = keyboard
    monkeypatch.setenv("RUNTIME_CONFIG", str(workspace / "config/runtime.json"))
    monkeypatch.chdir(workspace)
    path = (os.path.relpath(selected, workspace) if path_kind == "relative with spaces"
            else "~/" + os.path.relpath(selected, Path.home()))
    assert math.degrees(namespace["read_arm_limits"](path)["shoulder_pan"]) == pytest.approx(165.03296703296704)


def test_missing_explicit_profile_fails_before_display_or_gui(keyboard, monkeypatch):
    namespace, _, selected, _ = keyboard
    missing = selected.parent / "missing profile.json"
    monkeypatch.setattr(sys, "argv", [str(SCRIPT), "--config", str(missing)])
    with pytest.raises(SystemExit) as error:
        namespace["main"]()
    assert "无法读取实测关节范围" in str(error.value)
    assert str(missing) in str(error.value)


def test_missing_selected_calibration_names_profile_and_robot(keyboard, monkeypatch):
    namespace, _, selected, calibration_dir = keyboard
    (calibration_dir / "active_robot.json").unlink()
    monkeypatch.setattr(sys, "argv", [str(SCRIPT), "--config", str(selected)])
    with pytest.raises(SystemExit) as error:
        namespace["main"]()
    assert str(selected) in str(error.value)
    assert "active_robot.json" in str(error.value)


def test_help_explains_profile_option_without_starting_gui(keyboard, monkeypatch, capsys):
    namespace, _, _, _ = keyboard
    monkeypatch.setattr(sys, "argv", [str(SCRIPT), "--help"])
    with pytest.raises(SystemExit) as error:
        namespace["main"]()
    assert error.value.code == 0
    help_text = capsys.readouterr().out
    assert "--config" in help_text
    assert "RUNTIME_CONFIG" in help_text
