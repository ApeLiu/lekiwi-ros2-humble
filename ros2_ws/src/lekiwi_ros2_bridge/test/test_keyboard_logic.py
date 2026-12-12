"""Exercise actual keyboard control methods without starting Qt or ROS."""

import argparse
import ast
import math
from pathlib import Path
from types import SimpleNamespace

import pytest


def logic():
    path = Path(__file__).resolve().parents[3] / "scripts/keyboard_teleop.py"
    tree = ast.parse(path.read_text())
    nodes = [node for node in tree.body if isinstance(node, ast.Assign)
             or isinstance(node, ast.FunctionDef) and node.name == "arm_speed_degrees"
             or isinstance(node, ast.ClassDef) and node.name == "KeyboardTeleop"]
    namespace = dict(math=math, argparse=argparse, Node=object, JOINTS=("wrist_roll",),
                     JointState=lambda **kw: SimpleNamespace(**kw),
                     Float64=lambda **kw: SimpleNamespace(**kw))
    exec(compile(ast.Module(body=nodes, type_ignores=[]), str(path), "exec"), namespace)
    return namespace


def test_keyboard_arm_speed_accepts_300_and_rejects_invalid_values():
    parse = logic()["arm_speed_degrees"]
    assert parse("300") == 300.0
    for value in ("301", "0", "-1", "nan", "inf"):
        with pytest.raises(argparse.ArgumentTypeError, match="300"):
            parse(value)


def test_release_cancels_target_even_when_measured_joint_is_outside_ui_range():
    cls = logic()["KeyboardTeleop"]
    node = cls.__new__(cls)
    node.targets = {"wrist_roll": [math.radians(64), -1]}
    node.positions = {"wrist_roll": math.radians(69)}
    node.limits = {"wrist_roll": math.radians(60)}
    node.sent = {"wrist_roll": math.radians(64)}
    node.capped, node.arm_speed = True, math.radians(30)
    node.gripper_position = None
    sent = []
    node.arm = SimpleNamespace(publish=sent.append)
    node.gripper = SimpleNamespace(publish=lambda message: None)
    node.move_arm({}, 0.0)
    assert len(sent) == 1
    assert sent[0].position == pytest.approx([math.radians(69)])
    assert node.targets == {}
