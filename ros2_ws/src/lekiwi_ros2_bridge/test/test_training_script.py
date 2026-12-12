"""Execute training entrypoint against a harmless CLI with no network or model loading."""

import json
import os
from pathlib import Path
import shutil
import subprocess
import sys

import pytest


@pytest.fixture
def training(tmp_path):
    root = tmp_path / "project with spaces"
    scripts = root / "ros2_ws/scripts"
    scripts.mkdir(parents=True)
    source = Path(__file__).parents[3] / "scripts/train_act.sh"
    script = scripts / "train_act.sh"
    shutil.copy2(source, script)
    config = root / "ros2_ws/config/runtime.json"
    config.parent.mkdir()
    bindir = tmp_path / "bin"
    bindir.mkdir()
    capture = tmp_path / "train-argv.json"
    runner = bindir / "lerobot-train"
    runner.write_text(
        f"#!{sys.executable}\nimport json,os,sys\nfrom pathlib import Path\n"
        "Path(os.environ['TRAIN_ARGV']).write_text(json.dumps({'args':sys.argv[1:],'cwd':os.getcwd()}))\n"
    )
    runner.chmod(0o755)
    values = dict(task_python=str(bindir / "python"), dataset_repo_id="local/new_capture",
                  dataset_root=str(root / "data/new capture"))
    config.write_text(json.dumps(values))
    env = dict(os.environ, TRAIN_ARGV=str(capture))
    env["PATH"] = str(Path(sys.executable).parent) + os.pathsep + env["PATH"]
    return root, script, config, values, capture, env


def run(training, *args):
    root, script, config, values, capture, env = training
    result = subprocess.run(["bash", str(script), *args], cwd=root.parent, env=env, capture_output=True, text=True)
    return result, json.loads(capture.read_text()) if capture.exists() else None


def test_trains_the_recording_dataset_from_config(training):
    result, captured = run(training)
    root, script, config, values, capture, env = training
    assert result.returncode == 0, result.stderr
    assert captured["cwd"] == str(root)
    assert "--dataset.repo_id=local/new_capture" in captured["args"]
    assert "--dataset.root=" + values["dataset_root"] in captured["args"]
    assert "--output_dir=" + str(root / "outputs/lekiwi_act") in captured["args"]


def test_selected_config_literal_paths_and_cli_overrides(training):
    root, script, config, values, capture, env = training
    selected = root.parent / "selected config.json"
    literal = str(root / "data/$(touch SHOULD_NOT_EXIST)`ignored`")
    selected.write_text(json.dumps(values | {"dataset_repo_id": "local/selected", "dataset_root": literal}))
    env["RUNTIME_CONFIG"] = str(selected)
    result, captured = run(training, "--steps=123", "--batch_size=4")
    assert result.returncode == 0, result.stderr
    assert "--dataset.repo_id=local/selected" in captured["args"]
    assert "--dataset.root=" + literal in captured["args"]
    assert captured["args"][-2:] == ["--steps=123", "--batch_size=4"]
    assert not (root / "SHOULD_NOT_EXIST").exists()


def test_relative_dataset_is_rooted_at_project(training):
    root, script, config, values, capture, env = training
    config.write_text(json.dumps(values | {"dataset_root": "data/relative"}))
    result, captured = run(training)
    assert result.returncode == 0, result.stderr
    assert "--dataset.root=" + str(root / "data/relative") in captured["args"]


@pytest.mark.parametrize("invalid", ["", "bad\npath", None])
def test_invalid_dataset_config_stops_before_training(training, invalid):
    root, script, config, values, capture, env = training
    config.write_text(json.dumps(values | {"dataset_root": invalid}))
    result, captured = run(training)
    assert result.returncode != 0
    assert captured is None
    assert "dataset_root" in result.stderr
