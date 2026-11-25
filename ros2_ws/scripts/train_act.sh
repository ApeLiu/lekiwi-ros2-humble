#!/usr/bin/env bash
set -e
workspace_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
root_dir="$workspace_dir/.."
config="$workspace_dir/config/runtime.json"
# The LeRobot environment, the dataset root and the CLI location come from runtime.json,
# the single machine-specific configuration file.
task_python="$(python3 -c 'import json,sys;print(json.load(open(sys.argv[1]))["task_python"])' "$config")"
dataset_root="$(python3 -c 'import json,sys;print(json.load(open(sys.argv[1]))["dataset_root"])' "$config")"
train_cli="$(dirname -- "$task_python")/lerobot-train"
cd "$root_dir"
exec "$train_cli" --dataset.repo_id=local/lekiwi_demo \
  --dataset.root="$dataset_root" --dataset.video_backend=pyav \
  --policy.type=act --policy.device=cuda --policy.push_to_hub=false \
  --output_dir="$root_dir/outputs/lekiwi_act" --job_name=lekiwi_act \
  --batch_size=8 --steps=100000 --env_eval_freq=0 "$@"
