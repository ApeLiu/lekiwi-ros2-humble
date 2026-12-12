#!/usr/bin/env bash
set -euo pipefail
workspace_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
root_dir="$(cd -- "$workspace_dir/.." && pwd)"
config="${RUNTIME_CONFIG:-$workspace_dir/config/runtime.json}"
# Keep the environment and dataset in the same runtime config used for recording.
config_value() {
  python3 - "$config" "$1" "$root_dir" <<'PY'
import json
from pathlib import Path
import sys

key = sys.argv[2]
value = json.loads(Path(sys.argv[1]).read_text()).get(key)
if not isinstance(value, str) or not value.strip() or any(c in value for c in "\r\n\0"):
    raise ValueError(f"{key} must be a nonempty single-line string in runtime config")
if key == "dataset_root":
    path = Path(value).expanduser()
    value = str(path if path.is_absolute() else Path(sys.argv[3]) / path)
print(value)
PY
}
task_python="$(config_value task_python)"
dataset_root="$(config_value dataset_root)"
dataset_repo_id="$(config_value dataset_repo_id)"
train_cli="$(dirname -- "$task_python")/lerobot-train"
cd "$root_dir"
exec "$train_cli" --dataset.repo_id="$dataset_repo_id" \
  --dataset.root="$dataset_root" --dataset.video_backend=pyav \
  --policy.type=act --policy.device=cuda --policy.push_to_hub=false \
  --output_dir="$root_dir/outputs/lekiwi_act" --job_name=lekiwi_act \
  --batch_size=8 --steps=100000 --env_eval_freq=0 "$@"
