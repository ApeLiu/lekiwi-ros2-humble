#!/usr/bin/env bash
set -e
SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
RUNTIME_CONFIG="${LEKIWI_RUNTIME_CONFIG:-$SCRIPT_DIR/../config/runtime.json}"
# Conda 路径按本机实际情况配置（原项目为 /home/xiao/miniconda3）
CONDA_SH="${CONDA_SH:-$HOME/miniconda3/etc/profile.d/conda.sh}"
if [ ! -f "$CONDA_SH" ]; then
  echo "错误：未找到 conda（$CONDA_SH）。ACT 训练需要 conda 环境 'lerobot' 与 CUDA GPU。" >&2
  echo "请先安装 Miniconda 并创建 lerobot 环境，或设置 CONDA_SH 指向你的 conda.sh。" >&2
  exit 1
fi
source "$CONDA_SH"
conda activate lerobot
# Assignment preserves Python's failure status under set -e. Validate before
# splitting the two lines so JSON values remain literal CLI arguments.
DATASET_VALUES="$(python - "$RUNTIME_CONFIG" <<'PY'
import json
import sys

with open(sys.argv[1], encoding="utf-8") as stream:
    config = json.load(stream)
values = [config[key] for key in ("dataset_repo_id", "dataset_root")]
for value in values:
    if not isinstance(value, str) or not value.strip() or any(c in value for c in "\n\r\0"):
        raise ValueError("dataset_repo_id and dataset_root must be nonempty single-line strings")
print("\n".join(values))
PY
)"
DATASET_REPO_ID="${DATASET_VALUES%%$'\n'*}"
DATASET_ROOT="${DATASET_VALUES#*$'\n'}"
cd /home/liushuo/Lekiwi
exec lerobot-train "--dataset.repo_id=$DATASET_REPO_ID" \
  "--dataset.root=$DATASET_ROOT" --dataset.video_backend=pyav \
  --policy.type=act --policy.device=cuda --policy.push_to_hub=false \
  --output_dir=/home/liushuo/Lekiwi/outputs/lekiwi_wrist_act --job_name=lekiwi_wrist_act \
  --batch_size=8 --steps=100000 --env_eval_freq=0 "$@"
