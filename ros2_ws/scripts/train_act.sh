#!/usr/bin/env bash
set -e
source /home/xiao/miniconda3/etc/profile.d/conda.sh
conda activate lerobot
cd /home/xiao/Lekiwi
exec lerobot-train --dataset.repo_id=local/lekiwi_demo \
  --dataset.root=/home/xiao/Lekiwi/data/lekiwi_demo --dataset.video_backend=pyav \
  --policy.type=act --policy.device=cuda --policy.push_to_hub=false \
  --output_dir=/home/xiao/Lekiwi/outputs/lekiwi_act --job_name=lekiwi_act \
  --batch_size=8 --steps=100000 --env_eval_freq=0 "$@"
