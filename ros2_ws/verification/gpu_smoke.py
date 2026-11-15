"""Synthetic, local-only ACT/data checks; does not connect to hardware or upload."""

import importlib
import json
import os
from pathlib import Path
import subprocess
import sys

import numpy as np
import torch

from lerobot.configs import FeatureType, PolicyFeature, PreTrainedConfig
from lerobot.configs.video import RGBEncoderConfig
from lerobot.datasets import LeRobotDataset
from lerobot.policies import ACTConfig, get_policy_class, make_pre_post_processors
from lerobot.policies.act import ACTPolicy
from lerobot.processor import DataProcessorPipeline

WORK = Path(__file__).parent / "output"
WORK.mkdir(exist_ok=True)
torch.set_num_threads(2)
torch.manual_seed(42)


def test_act():
    assert set(PreTrainedConfig.get_known_choices()) == {"act"}
    assert get_policy_class("act") is ACTPolicy
    cfg = ACTConfig(
        device="cuda",
        push_to_hub=False,
        pretrained_backbone_weights=None,
        chunk_size=4,
        n_action_steps=4,
        dim_model=32,
        n_heads=4,
        dim_feedforward=64,
        n_encoder_layers=1,
        n_decoder_layers=1,
        n_vae_encoder_layers=1,
        latent_dim=8,
        input_features={
            "observation.state": PolicyFeature(FeatureType.STATE, (9,)),
            "observation.images.front": PolicyFeature(FeatureType.VISUAL, (3, 64, 64)),
            "observation.images.wrist": PolicyFeature(FeatureType.VISUAL, (3, 64, 64)),
        },
        output_features={"action": PolicyFeature(FeatureType.ACTION, (9,))},
    )
    model = ACTPolicy(cfg).to("cuda")
    batch = {
        "observation.state": torch.randn(2, 9),
        "observation.images.front": torch.rand(2, 3, 64, 64),
        "observation.images.wrist": torch.rand(2, 3, 64, 64),
        "action": torch.randn(2, 4, 9),
        "action_is_pad": torch.zeros(2, 4, dtype=torch.bool),
    }
    batch = {key: value.to("cuda") for key, value in batch.items()}
    optimizer = cfg.get_optimizer_preset().build(model.get_optim_params())
    before = model.model.action_head.weight.detach().clone()
    model.train()
    loss, metrics = model(batch)
    assert torch.isfinite(loss)
    loss.backward()
    optimizer.step()
    assert not torch.equal(before, model.model.action_head.weight)
    model.eval()
    with torch.inference_mode():
        expected = model.predict_action_chunk(batch)
    checkpoint = WORK / "act-checkpoint"
    model.save_pretrained(checkpoint)
    stats = {
        k: {"mean": torch.zeros(f.shape), "std": torch.ones(f.shape)}
        for k, f in {**cfg.input_features, **cfg.output_features}.items()
    }
    pre, post = make_pre_post_processors(policy_cfg=cfg, dataset_stats=stats)
    pre.save_pretrained(checkpoint)
    post.save_pretrained(checkpoint)
    restored = ACTPolicy.from_pretrained(checkpoint).to("cuda")
    restored.eval()
    with torch.inference_mode():
        actual = restored.predict_action_chunk(batch)
    torch.testing.assert_close(expected, actual)
    restored_pre, restored_post = make_pre_post_processors(
        policy_cfg=restored.config, pretrained_path=checkpoint
    )
    processed = restored_pre({k: v for k, v in batch.items() if k.startswith("observation")})
    with torch.inference_mode():
        action = restored_post(restored.select_action(processed))
    assert action.shape == (2, 9)
    print(
        "PASS ACT two-camera forward/backward + AdamW update + checkpoint + processors + inference",
        flush=True,
    )
    return {"loss": loss.item(), "metrics": metrics, "inference_shape": list(action.shape)}


def test_data():
    root = WORK / "dataset"
    features = {
        "observation.state": {"dtype": "float32", "shape": (9,), "names": [f"joint_{i}" for i in range(9)]},
        "action": {"dtype": "float32", "shape": (9,), "names": [f"joint_{i}" for i in range(9)]},
        "observation.images.front": {
            "dtype": "video",
            "shape": (64, 64, 3),
            "names": ["height", "width", "channels"],
        },
        "observation.images.wrist": {
            "dtype": "video",
            "shape": (64, 64, 3),
            "names": ["height", "width", "channels"],
        },
    }
    dataset = LeRobotDataset.create(
        repo_id="local/lekiwi_smoke",
        root=root,
        fps=30,
        features=features,
        robot_type="lekiwi_client",
        use_videos=True,
        video_backend="pyav",
        rgb_encoder=RGBEncoderConfig(vcodec="h264", preset="ultrafast", crf=23),
    )
    rng = np.random.default_rng(42)
    for episode in range(2):
        for i in range(8):
            dataset.add_frame(
                {
                    "observation.state": np.full(9, i / 10, dtype=np.float32),
                    "action": np.full(9, (i + 1) / 10, dtype=np.float32),
                    "observation.images.front": rng.integers(0, 256, (64, 64, 3), dtype=np.uint8),
                    "observation.images.wrist": rng.integers(0, 256, (64, 64, 3), dtype=np.uint8),
                    "task": "Synthetic LeKiwi check",
                }
            )
        dataset.save_episode()
    dataset.finalize()
    del dataset
    readback = LeRobotDataset("local/lekiwi_smoke", root=root, video_backend="pyav")
    assert readback.num_frames == 16 and readback.num_episodes == 2
    frame = readback[0]
    assert frame["action"].shape == (9,)
    assert frame["observation.images.front"].shape == (3, 64, 64)
    torch.testing.assert_close(frame["action"], torch.full((9,), 0.1))
    print("PASS two-camera video dataset write/finalize/reload + action/video readback", flush=True)
    return {"root": str(root), "frames": readback.num_frames, "episodes": readback.num_episodes}


if __name__ == "__main__":
    assert torch.cuda.is_available(), "CUDA is unavailable"
    print("GPU:", torch.cuda.get_device_name(0), "torch:", torch.__version__, flush=True)
    with torch.device("cuda"):
        a = torch.randn(128, 128)
        assert torch.isfinite(a @ a).all()
    result = {}
    if "--data-only" not in sys.argv:
        result["act"] = test_act()
    result["dataset"] = test_data()
    (WORK / "result.json").write_text(json.dumps(result, indent=2))
