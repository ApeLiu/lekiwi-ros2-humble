from pathlib import Path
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
