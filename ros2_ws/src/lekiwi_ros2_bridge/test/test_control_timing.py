"""Inspect real callback behavior without ROS or serial devices."""

import ast
import json
import math
from pathlib import Path
import runpy
import time
from types import SimpleNamespace

import cv2
import numpy as np

from lekiwi_ros2_bridge.core import Controller, KEYS, parse_header
from lekiwi_ros2_bridge.freshness import source_time, stamp

ROOT = Path(__file__).parents[3]


def load_method(name):
    source = ast.parse((Path(__file__).parents[1] / "lekiwi_ros2_bridge/bridge_node.py").read_text())
    cls = next(n for n in source.body if isinstance(n, ast.ClassDef) and n.name == "BridgeNode")
    method = next(n for n in cls.body if isinstance(n, ast.FunctionDef) and n.name == name)
    namespace = dict(source_time=source_time, time=time, math=math, json=json, cv2=cv2, np=np, parse_header=parse_header)
    exec(compile(ast.Module(body=[method], type_ignores=[]), "bridge_callback", "exec"), namespace)
    return namespace[name]


def run_tick(monkeypatch, raw_subscribers):
    events = []
    jpeg = cv2.imencode(".jpg", np.zeros((4, 4, 3), np.uint8))[1].tobytes()
    frames = [json.dumps(dict.fromkeys(KEYS, 0.0) | {"_cams": ["wrist"], "_lekiwi": stamp()}).encode(), jpeg]
    controller = Controller()
    controller.observe(dict.fromkeys(KEYS, 0.0), time.monotonic())
    controller.select("follow", time.monotonic())
    actual_observe, actual_external = controller.observe, controller.external
    def observe(*args):
        events.append("observe")
        return actual_observe(*args)
    def external(*args, **kwargs):
        events.append("external")
        return actual_external(*args, **kwargs)
    controller.observe, controller.external = observe, external
    transport = SimpleNamespace(
        receive_observation=lambda: frames,
        relay_observation=lambda *a: None,
        external_commands=lambda: [("record", {}, time.monotonic(), time.monotonic() + .3)],
        send_action=lambda *a, **kw: events.append("send"),
    )
    actual_decode = cv2.imdecode
    def decode(*a):
        events.append("decode")
        return actual_decode(*a)
    monkeypatch.setattr(cv2, "imdecode", decode)
    node = SimpleNamespace(
        controller=controller, transport=transport, tasks=None, expected_cameras={"wrist"},
        image_pubs={"wrist": SimpleNamespace(get_subscription_count=lambda: raw_subscribers)},
        _publish_observation=lambda *a: events.append("publish"),
        get_logger=lambda: SimpleNamespace(warning=lambda *a, **kw: None),
    )
    load_method("_tick")(node)
    return events


def test_bridge_sends_latest_command_before_decoding_or_publishing_images(monkeypatch):
    events = run_tick(monkeypatch, raw_subscribers=1)
    assert events.index("send") < events.index("decode") < events.index("publish")


def test_bridge_does_not_decode_images_when_only_compressed_preview_is_needed(monkeypatch):
    events = run_tick(monkeypatch, raw_subscribers=0)
    assert "decode" not in events
    assert events.index("send") < events.index("publish")


def test_start_host_uses_independent_rates():
    module = runpy.run_path(str(ROOT / "runtime/start_host.py"))
    factory = module.get("host_config")
    assert factory is not None, "start_host needs independently configurable host and observation cadence"
    config = factory(dict(fps=30, host_duration_s=3600))
    assert config.max_loop_freq_hz == 60.0
    assert config.observation_hz == 30.0
    config = factory(dict(fps=24, host_duration_s=1, control_hz=90, observation_hz=20))
    assert config.max_loop_freq_hz == 90
    assert config.observation_hz == 20


def test_camera_json_profiles_accept_empty_and_reject_invalid_roles():
    source = ast.parse((Path(__file__).parents[1] / "lekiwi_ros2_bridge/bridge_node.py").read_text())
    helper = next((n for n in source.body if isinstance(n, ast.FunctionDef) and n.name == "camera_roles"), None)
    assert helper is not None, "JSON profile cameras need validation before creating the bridge"
    namespace = dict(json=json)
    exec(compile(ast.Module(body=[helper], type_ignores=[]), "camera_roles", "exec"), namespace)
    parse = namespace["camera_roles"]
    assert parse(["front", "wrist"], "[]") == set()
    assert parse(["front", "wrist"], '["wrist"]') == {"wrist"}
    assert parse(["front"], "") == {"front"}
    import pytest
    for invalid in ('{}', 'null', '["wrist","wrist"]', '["unknown"]', '[1]'):
        with pytest.raises(ValueError):
            parse([], invalid)
