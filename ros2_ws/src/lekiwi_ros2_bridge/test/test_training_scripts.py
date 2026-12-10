"""Check training launch boundaries without importing CUDA or LeRobot."""

import json
import os
from pathlib import Path
import runpy
import shutil
import subprocess
import sys

import pytest


WORKSPACE = Path(__file__).parents[3]
TRAIN_SCRIPT = WORKSPACE / "scripts/train_act.sh"
SMOKE_SCRIPT = WORKSPACE / "verification/train_smoke.py"


@pytest.fixture
def act_launcher(tmp_path):
    workspace = tmp_path / "workspace"
    (workspace / "scripts").mkdir(parents=True)
    (workspace / "config").mkdir()
    script = workspace / "scripts/train_act.sh"
    shutil.copy2(TRAIN_SCRIPT, script)
    config = workspace / "config/runtime.json"
    config.write_text(json.dumps({
        "dataset_repo_id": "local/wrist_configured",
        "dataset_root": str(tmp_path / "wrist data"),
    }))
    conda_sh = tmp_path / "conda.sh"
    conda_sh.write_text("""
conda() {
  [ "$1" = activate ] && [ "$2" = lerobot ] || return 1
  export TRAIN_TEST_CONDA_ACTIVE=1
}
cd() {
  if [ "${1:-}" = /home/liushuo/Lekiwi ]; then
    builtin cd "$TRAIN_TEST_WORKSPACE"
  else
    builtin cd "$@"
  fi
}
""")
    bin_dir = tmp_path / "bin"
    bin_dir.mkdir()
    (bin_dir / "python").symlink_to(sys.executable)
    capture = tmp_path / "launch.json"
    trainer = bin_dir / "lerobot-train"
    trainer.write_text(f"#!{sys.executable}\n" + """
import json, os, sys
from pathlib import Path
Path(os.environ['TRAIN_TEST_CAPTURE']).write_text(json.dumps({
    'args': sys.argv[1:], 'cwd': os.getcwd(),
    'conda_active': os.environ.get('TRAIN_TEST_CONDA_ACTIVE'),
}))
""")
    trainer.chmod(0o755)
    env = dict(os.environ, CONDA_SH=str(conda_sh),
               PATH=str(bin_dir) + os.pathsep + os.environ["PATH"],
               TRAIN_TEST_CAPTURE=str(capture), TRAIN_TEST_WORKSPACE=str(workspace))
    env.pop("LEKIWI_RUNTIME_CONFIG", None)
    return script, config, capture, env


def test_act_reads_runtime_configuration_and_appends_cli_overrides(act_launcher):
    script, config, capture, env = act_launcher
    result = subprocess.run([
        "bash", str(script), "--dataset.repo_id=local/override", "--steps=4",
    ], env=env, text=True, capture_output=True)

    assert result.returncode == 0, result.stderr
    launch = json.loads(capture.read_text())
    configured = json.loads(config.read_text())
    assert "--dataset.repo_id=local/wrist_configured" in launch["args"]
    assert f"--dataset.root={configured['dataset_root']}" in launch["args"]
    assert launch["args"][-2:] == ["--dataset.repo_id=local/override", "--steps=4"]
    assert launch["conda_active"] == "1"
    assert launch["cwd"] == env["TRAIN_TEST_WORKSPACE"]
    assert "--output_dir=/home/liushuo/Lekiwi/outputs/lekiwi_wrist_act" in launch["args"]
    assert "--job_name=lekiwi_wrist_act" in launch["args"]


def test_act_runtime_override_preserves_literal_argument_boundaries(act_launcher, tmp_path):
    script, _, capture, env = act_launcher
    sentinel = tmp_path / "must-not-exist"
    runtime = tmp_path / "other runtime.json"
    dataset_root = str(tmp_path / f"data $(touch {sentinel}) `literal` spaces")
    runtime.write_text(json.dumps({
        "dataset_repo_id": "local/other", "dataset_root": dataset_root,
    }))
    env["LEKIWI_RUNTIME_CONFIG"] = str(runtime)

    result = subprocess.run(["bash", str(script)], env=env, text=True, capture_output=True)

    assert result.returncode == 0, result.stderr
    args = json.loads(capture.read_text())["args"]
    assert "--dataset.repo_id=local/other" in args
    assert f"--dataset.root={dataset_root}" in args
    assert not sentinel.exists()


@pytest.mark.parametrize("contents", [
    "not json", "{}", '{"dataset_repo_id": "local/test", "dataset_root": null}',
])
def test_act_bad_runtime_does_not_start_training(act_launcher, contents):
    script, config, capture, env = act_launcher
    config.write_text(contents)

    result = subprocess.run(["bash", str(script)], env=env, text=True, capture_output=True)

    assert result.returncode != 0
    assert not capture.exists()


def test_smoke_import_is_side_effect_free(monkeypatch, tmp_path):
    def unexpected_training(*args, **kwargs):
        pytest.fail("Importing train_smoke must not start a process")

    monkeypatch.setattr(subprocess, "run", unexpected_training)
    monkeypatch.chdir(tmp_path)
    environment = dict(os.environ)

    runpy.run_path(str(SMOKE_SCRIPT))

    assert dict(os.environ) == environment
    assert list(tmp_path.iterdir()) == []


def test_smoke_builds_module_commands_with_conda_python(monkeypatch, tmp_path):
    monkeypatch.delenv("LEROBOT_PYTHON", raising=False)
    module = runpy.run_path(str(SMOKE_SCRIPT))

    train, resume = module["build_commands"](tmp_path)

    prefix = ["/home/liushuo/miniconda3/envs/lerobot/bin/python", "-m", "lerobot.scripts.lerobot_train"]
    assert train[:3] == prefix
    assert resume[:3] == prefix
    assert f"--dataset.root={tmp_path / 'output/dataset'}" in train
    assert "--policy.dim_model=32" in train
    assert "--policy.pretrained_backbone_weights=null" in train
    assert "--steps=2" in train
    assert resume[3:] == [
        f"--config_path={tmp_path / 'output/train/checkpoints/last/pretrained_model/train_config.json'}",
        "--resume=true", "--steps=3",
    ]


def test_smoke_python_environment_override(monkeypatch, tmp_path):
    monkeypatch.setenv("LEROBOT_PYTHON", "/custom/conda python")
    module = runpy.run_path(str(SMOKE_SCRIPT))

    train, resume = module["build_commands"](tmp_path)

    assert train[:3] == ["/custom/conda python", "-m", "lerobot.scripts.lerobot_train"]
    assert resume[:3] == train[:3]


@pytest.fixture
def smoke_launcher(tmp_path):
    work = tmp_path / "verification"
    work.mkdir()
    script = work / "train_smoke.py"
    shutil.copy2(SMOKE_SCRIPT, script)
    modules = tmp_path / "modules"
    package = modules / "lerobot/scripts"
    package.mkdir(parents=True)
    (package.parent / "__init__.py").write_text("")
    (package / "__init__.py").write_text("")
    (package / "lerobot_train.py").write_text("""
import json, os, sys
from pathlib import Path
args = dict(arg[2:].split('=', 1) for arg in sys.argv[1:])
capture = Path(os.environ['TRAIN_TEST_CAPTURE'])
with capture.open('a') as stream:
    stream.write(json.dumps({
        'args': sys.argv[1:], 'cwd': os.getcwd(),
        'offline': os.environ.get('HF_HUB_OFFLINE'),
        'hf_home': os.environ.get('HF_HOME'),
        'torch_home': os.environ.get('TORCH_HOME'),
    }) + '\\n')
resume = args.get('resume') == 'true'
status = int(os.environ.get('TRAIN_TEST_RESUME_EXIT' if resume else 'TRAIN_TEST_TRAIN_EXIT', '0'))
if status:
    sys.exit(status)
if resume:
    config = Path(args['config_path'])
    assert config.is_file()
    (config.parent / 'model.safetensors').write_bytes(b'fake checkpoint')
else:
    config = Path(args['output_dir']) / 'checkpoints/last/pretrained_model/train_config.json'
    config.parent.mkdir(parents=True)
    config.write_text('{}')
print('lightweight training boundary passed')
""")
    capture = tmp_path / "commands.jsonl"
    env = dict(os.environ, LEROBOT_PYTHON="/invalid/python/must-be-overridden",
               PYTHONPATH=str(modules), TRAIN_TEST_CAPTURE=str(capture))
    return script, work, capture, env


def test_smoke_cli_runs_training_and_resume_through_selected_module(smoke_launcher, tmp_path):
    script, work, capture, env = smoke_launcher

    result = subprocess.run([
        sys.executable, str(script), "--python", sys.executable,
    ], cwd=tmp_path, env=env, text=True, capture_output=True)

    assert result.returncode == 0, result.stderr
    train, resume = [json.loads(line) for line in capture.read_text().splitlines()]
    assert f"--dataset.root={work / 'output/dataset'}" in train["args"]
    assert "--steps=2" in train["args"]
    assert resume["args"] == [
        f"--config_path={work / 'output/train/checkpoints/last/pretrained_model/train_config.json'}",
        "--resume=true", "--steps=3",
    ]
    for call in (train, resume):
        assert call["cwd"] == str(work)
        assert call["offline"] == "1"
        assert call["hf_home"] == str(work / "hf-cache")
        assert call["torch_home"] == str(work / "torch-cache")
    summary = json.loads((work / "output/training-result.json").read_text())
    assert summary["command"][:3] == [sys.executable, "-m", "lerobot.scripts.lerobot_train"]
    assert (work / "output/train/checkpoints/last/pretrained_model/model.safetensors").is_file()


@pytest.mark.parametrize("phase,status", [("TRAIN", 17), ("RESUME", 19)])
def test_smoke_propagates_training_process_failure(smoke_launcher, tmp_path, phase, status):
    script, work, capture, env = smoke_launcher
    env[f"TRAIN_TEST_{phase}_EXIT"] = str(status)

    result = subprocess.run([
        sys.executable, str(script), "--python", sys.executable,
    ], cwd=tmp_path, env=env, text=True, capture_output=True)

    assert result.returncode == status, result.stderr
    assert len(capture.read_text().splitlines()) == (1 if phase == "TRAIN" else 2)
    assert not (work / "output/training-result.json").exists()
