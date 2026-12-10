"""Camera defaults exercise real configuration files without importing ROS."""

import json

import pytest

from lekiwi_ros2_bridge.configuration import expected_cameras_from_config
from lekiwi_ros2_bridge.configuration import validate_expected_cameras


@pytest.mark.parametrize("config, expected", [
    ({"front_camera": "", "wrist_camera": "/dev/wrist"}, ["wrist"]),
    ({"front_camera": "/dev/front", "wrist_camera": ""}, ["front"]),
    ({"front_camera": "/dev/front", "wrist_camera": "/dev/wrist"}, ["front", "wrist"]),
    ({"front_camera": "", "wrist_camera": ""}, []),
    ({"front_camera": "", "wrist_camera": 0}, ["wrist"]),
    ({"front_camera": 0, "wrist_camera": None}, ["front"]),
    ({}, []),
])
def test_camera_defaults_follow_supplied_config_path(tmp_path, config, expected):
    config_path = tmp_path / "alternate.json"
    config_path.write_text(json.dumps(config))
    assert expected_cameras_from_config(str(config_path)) == expected


def test_camera_defaults_read_the_selected_config_not_another_file(tmp_path):
    other_path = tmp_path / "runtime.json"
    other_path.write_text(json.dumps({"front_camera": "/dev/front", "wrist_camera": "/dev/wrist"}))
    selected_path = tmp_path / "selected.json"
    selected_path.write_text(json.dumps({"front_camera": "", "wrist_camera": "/dev/wrist"}))
    assert expected_cameras_from_config(str(selected_path)) == ["wrist"]


@pytest.mark.parametrize("contents", [None, "{invalid json"])
def test_camera_defaults_keep_legacy_fallback_for_unreadable_config(tmp_path, contents):
    config_path = tmp_path / "runtime.json"
    if contents is not None:
        config_path.write_text(contents)
    assert expected_cameras_from_config(str(config_path)) == ["front", "wrist"]


@pytest.mark.parametrize("value, expected", [
    ([], set()),
    ((), set()),
    (["wrist"], {"wrist"}),
    (("front",), {"front"}),
    (["front", "wrist"], {"front", "wrist"}),
])
def test_expected_camera_names_accept_valid_string_arrays(value, expected):
    assert validate_expected_cameras(value) == expected


@pytest.mark.parametrize("value", [
    None,
    "wrist",
    b"wrist",
    0,
    False,
    {"wrist"},
    {"wrist": True},
    ["unknown"],
    ["wrist", "wrist"],
    ("front", "front"),
    [0],
    [None],
    [True],
    [["wrist"]],
])
def test_expected_camera_names_reject_wrong_types_unknowns_and_duplicates(value):
    with pytest.raises(ValueError):
        validate_expected_cameras(value)
