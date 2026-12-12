from pathlib import Path
import json
import runpy
import pytest


def test_manifest_is_valid_ament_python():
    from catkin_pkg.package import parse_package

    package = parse_package(str(Path(__file__).parents[1] / "package.xml"))
    assert package.get_build_type() == "ament_python"


@pytest.mark.parametrize("name", ["mock", "real"])
def test_launch_descriptions_load_without_starting_processes(name):
    path = Path(__file__).parents[1] / "launch" / (name + ".launch.py")
    module = runpy.run_path(str(path))
    description = module["generate_launch_description"]()
    # real.launch.py resolves machine paths from runtime.json inside an OpaqueFunction,
    # so only its launch arguments are static entities; mock.launch.py stays fully static.
    assert len(description.entities) >= 2


@pytest.mark.parametrize("roles", [["wrist"], []])
def test_real_launch_accepts_only_the_cameras_used_by_the_profile(tmp_path, monkeypatch, roles):
    from launch import LaunchContext

    setup = runpy.run_path(str(Path(__file__).parents[1] / "launch/real.launch.py"))["_launch_setup"]
    config = tmp_path / "config.json"
    config.write_text(json.dumps({"camera_roles": roles, "control_hz": 90}))
    monkeypatch.setenv("ROS_LOG_DIR", str(tmp_path / "logs"))
    context = LaunchContext()
    context.launch_configurations["config"] = str(config)
    actual_node = setup.__globals__["Node"]
    supplied = {}

    def inspect_node(**options):
        supplied.update(options["parameters"][0])
        return actual_node(**options)

    monkeypatch.setitem(setup.__globals__, "Node", inspect_node)
    setup(context)
    assert json.loads(supplied["expected_cameras_json"].evaluate(context)) == roles
    assert supplied["frequency"] == 90.0
