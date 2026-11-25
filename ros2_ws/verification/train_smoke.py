"""Run official training CLI and resume on the synthetic local dataset, offline."""

import json
import os
import subprocess
import sys
from pathlib import Path

work = Path(__file__).parent
runtime = json.loads((work.parent / "config" / "runtime.json").read_text())
# The training CLI and the LeRobot source location come from runtime.json.
train_cli = str(Path(runtime["task_python"]).parent / "lerobot-train")
source_dir = str(work.parent.parent / "lerobot-lekiwi-act")
out = work / "output/train"
env = dict(
    os.environ,
    PYTHONDONTWRITEBYTECODE="1",
    HF_HUB_OFFLINE="1",
    HF_HOME=str(work / "hf-cache"),
    TORCH_HOME=str(work / "torch-cache"),
    OMP_NUM_THREADS="2",
    MKL_NUM_THREADS="2",
)
command = [
    train_cli,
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


def run(args, name):
    log = work / "output" / (name + ".log")
    with log.open("w") as stream:
        result = subprocess.run(
            args, cwd=source_dir, env=env, stdout=stream, stderr=subprocess.STDOUT
        )
    print(f"{name} exit={result.returncode} log={log}", flush=True)
    print("\n".join(log.read_text().splitlines()[-15:]), flush=True)
    if result.returncode:
        raise SystemExit(result.returncode)


if __name__ == "__main__":
    run(command, "train")
    config = out / "checkpoints/last/pretrained_model/train_config.json"
    assert config.is_file()
    run([command[0], f"--config_path={config}", "--resume=true", "--steps=3"], "resume")
    assert (out / "checkpoints/last/pretrained_model/model.safetensors").is_file()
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
