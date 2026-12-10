#!/usr/bin/env bash
set -e
# Conda 路径按本机实际情况配置（原项目为 /home/xiao/miniconda3）
CONDA_SH="${CONDA_SH:-$HOME/miniconda3/etc/profile.d/conda.sh}"
if [ ! -f "$CONDA_SH" ]; then
  echo "错误：未找到 conda（$CONDA_SH）。ACT 训练需要 conda 环境 'lerobot' 与 CUDA GPU。" >&2
  echo "请先安装 Miniconda 并创建 lerobot 环境，或设置 CONDA_SH 指向你的 conda.sh。" >&2
  exit 1
fi
source "$CONDA_SH"
conda activate lerobot
cd /home/liushuo/Lekiwi
exec lerobot-train --dataset.repo_id=local/lekiwi_demo \
  --dataset.root=/home/liushuo/Lekiwi/data/lekiwi_demo --dataset.video_backend=pyav \
  --policy.type=act --policy.device=cuda --policy.push_to_hub=false \
  --output_dir=/home/liushuo/Lekiwi/outputs/lekiwi_act --job_name=lekiwi_act \
  --batch_size=8 --steps=100000 --env_eval_freq=0 "$@"
