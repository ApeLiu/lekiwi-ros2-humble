"""Run official training CLI and resume on the synthetic local dataset, offline."""

import argparse
import json
import os
import subprocess
from pathlib import Path

DEFAULT_PYTHON = "/home/liushuo/miniconda3/envs/lerobot/bin/python"
TRAIN_MODULE = "lerobot.scripts.lerobot_train"


def build_commands(work, python=None):
    """Build train/resume argv without starting a process or touching files."""
    python = python or os.environ.get("LEROBOT_PYTHON", DEFAULT_PYTHON)
    prefix = [str(python), "-m", TRAIN_MODULE]
    out = work / "output/train"
    train = prefix + [
        "--dataset.repo_id=local/lekiwi_smoke",
        f"--dataset.root={work / 'output/dataset'}",
        "--dataset.video_backend=pyav",
        "--policy.type=act",
        "--policy.device=cuda",
        "--policy.push_to_hub=false",
        "--policy.pretrained_backbone_weights=null",
        "--policy.chunk_size=4",
        "--policy.n_action_steps=4",
        "--policy.dim_model=32",
        "--policy.n_heads=4",
        "--policy.dim_feedforward=64",
        "--policy.n_encoder_layers=1",
        "--policy.n_decoder_layers=1",
        "--policy.n_vae_encoder_layers=1",
        "--policy.latent_dim=8",
        f"--output_dir={out}",
        "--job_name=lekiwi_smoke",
        "--batch_size=2",
        "--num_workers=0",
        "--persistent_workers=false",
        "--steps=2",
        "--save_freq=1",
        "--log_freq=1",
        "--env_eval_freq=0",
    ]
    config = out / "checkpoints/last/pretrained_model/train_config.json"
    resume = prefix + [f"--config_path={config}", "--resume=true", "--steps=3"]
    return train, resume


def run(args, name, *, work, env):
    log = work / "output" / (name + ".log")
    with log.open("w") as stream:
        result = subprocess.run(
            args, cwd=work, env=env, stdout=stream, stderr=subprocess.STDOUT
        )
    print(f"{name} exit={result.returncode} log={log}", flush=True)
    print("\n".join(log.read_text().splitlines()[-15:]), flush=True)
    if result.returncode:
        raise SystemExit(result.returncode)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--python", help="LeRobot Python interpreter (overrides LEROBOT_PYTHON)")
    options = parser.parse_args(argv)
    work = Path(__file__).resolve().parent
    out = work / "output/train"
    (work / "output").mkdir(parents=True, exist_ok=True)
    env = dict(
        os.environ,
        PYTHONDONTWRITEBYTECODE="1",
        HF_HUB_OFFLINE="1",
        HF_HOME=str(work / "hf-cache"),
        TORCH_HOME=str(work / "torch-cache"),
        OMP_NUM_THREADS="2",
        MKL_NUM_THREADS="2",
    )
    command, resume = build_commands(work, options.python)
    run(command, "train", work=work, env=env)
    config = out / "checkpoints/last/pretrained_model/train_config.json"
    if not config.is_file():
        raise FileNotFoundError(config)
    run(resume, "resume", work=work, env=env)
    checkpoint = out / "checkpoints/last/pretrained_model/model.safetensors"
    if not checkpoint.is_file():
        raise FileNotFoundError(checkpoint)
    (work / "output/training-result.json").write_text(
        json.dumps(
            {
                "train_cli": "passed, 2 steps",
                "resume_cli": "passed, continued to step 3",
                "command": command,
                "checkpoint": str(out / "checkpoints/last"),
            },
            indent=2,
        )
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
