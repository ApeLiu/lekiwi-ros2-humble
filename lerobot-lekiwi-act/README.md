# LeKiwi + ACT 精简版

这是从你本机 Hugging Face LeRobot 官方源码导出的独立副本，目标是 **LeKiwi + SO-101 主臂遥操作 → 采集数据 → ACT 训练 → 模型部署**。原始 `lerobot`、两个 ROS2 仓库均保留。

来源：`huggingface/lerobot`，版本 `0.7.1`，提交 `e6ffde60312365c5452c46189a26872483943154`。本副本有明确裁剪及少量配置调整，不是上游发行包。保留 Apache-2.0 许可证。完整文件清单见 `裁剪清单.json`。

## 保留的功能

- LeKiwi 三轮底盘、车上机械臂、Feetech 电机驱动和标定。
- SO-101/SO-100 主臂、键盘遥操作、OpenCV USB 摄像头。
- LeRobot 数据集录制、视频编码、读取、回放、编辑和可视化。
- ACT 的配置、模型、预处理、训练、优化器、恢复训练、检查点保存和实机部署。
- 原版训练/部署所依赖的公共模块，包括配置、归一化、分布式工具、环境接口、通信、日志及数据处理。

已移除其他策略模型、其他实体机器人、其他相机/电机驱动、无关示例、上游完整测试/文档/CI 和 `.git` 历史。`policies/rtc` 是动作块执行的公共代码，不是额外训练模型。`robots/sim_robot`、`envs`、`sim` 等是上游训练/部署入口导入的共享接口，因此保留其依赖；这不表示复现小车需要安装模拟器、雷达或 ROS2。奖励模型实现已移除。

## 1. 安装

本次下载的源码要求 **Python 3.12 或以上**，建议 Python 3.12。不要把旧教程的 Python 3.10 / ROS2 Humble Python 环境直接混入此环境。安装 FFmpeg，用于视频编码/解码；Ubuntu 可用 `sudo apt install ffmpeg`，macOS 可用 `brew install ffmpeg`。

在本目录建立独立环境：

```bash
uv venv --python 3.12
source .venv/bin/activate
uv pip install -e ".[lekiwi,core_scripts,training]"
```

也可以使用 Python 3.12 的 `venv` 和 `python -m pip install -e ".[lekiwi,core_scripts,training]"`。安装 CUDA 版本 PyTorch 时按你的训练电脑/GPU 配置选择对应 wheel。本副本没有沿用上游 `uv.lock`，因为裁剪后它已不匹配；不要使用 `--locked` 安装。

## 2. 电脑直接当主控

接线：小车的舵机总线转 USB 板接电脑，主臂接另一块转 USB 板，摄像头接电脑。主控程序也在这台电脑运行，通过 `127.0.0.1` 与遥操作/采集客户端通信。保留 host/client 结构就可以不买树莓派。电机仍需合适的独立电源，USB 主要负责通信。

先查看端口和摄像头：

```bash
lerobot-find-port
lerobot-find-cameras opencv
```

电机 ID 设置和标定入口均保留：`lerobot-setup-motors`、`lerobot-calibrate`。先按官方 LeKiwi 的电机接线、ID 和安装要求完成设置，再运行遥操作。主臂应使用 `--teleop.type=so101_leader`；车体使用 `--robot.type=lekiwi`。`--help` 可以查看配置项。

启动主控的示意命令（把串口改成实际值）：

```bash
python -m lerobot.robots.lekiwi.lekiwi_host \
  --robot.id=lekiwi \
  --robot.port=/dev/ttyACM0 \
  --host.connection_time_s=3600
```

`src/lerobot/robots/lekiwi/config_lekiwi.py` 中的摄像头默认为 Linux 的 `/dev/video0` 和 `/dev/video2`。如果用 Mac，要改成实际摄像头索引，例如 `index_or_path=0` 和 `index_or_path=1`，并确认分辨率/旋转参数。不要照搬 Linux 串口名到 Mac。上面的 host 默认只运行 30 秒，因此示例显式延长到一小时。

## 3. 遥操作和采集

编辑 `examples/lekiwi/teleoperate.py`、`record.py` 内的主臂串口，使用标定时相同的 ID。客户端默认已改为 `127.0.0.1`；将来买树莓派时可改为它的 IP。

```bash
python examples/lekiwi/teleoperate.py
python examples/lekiwi/record.py
```

这两条命令应分别运行，采集程序本身已经包含遥操作。键盘控制底盘，SO-101 主臂控制车上的机械臂。录制前修改任务描述、时长、episode 数量；录制示例默认只保存到本地，`PUSH_TO_HUB=False`。如果再次录制到同一个已存在目录，请换一个数据目录/名称，或使用支持 resume 的正式录制入口。

## 4. ACT 训练

数据集示例使用 `local/lekiwi_demo` 和 `data/lekiwi_demo`，两者要与录制脚本一致。以下命令使用本地数据，关闭 Hub 上传和模拟环境评估：

```bash
lerobot-train \
  --dataset.repo_id=local/lekiwi_demo \
  --dataset.root=data/lekiwi_demo \
  --policy.type=act \
  --policy.device=cpu \
  --policy.push_to_hub=false \
  --output_dir=outputs/train/lekiwi_act \
  --job_name=lekiwi_act \
  --batch_size=8 \
  --steps=100000 \
  --env_eval_freq=0
```

CPU 可用于确认流程；正式训练通常使用有 NVIDIA GPU 的电脑，把 `--policy.device=cpu` 改为 `cuda`。Mac 可根据 PyTorch 支持情况尝试 `mps`。默认 ACT 视觉骨干可能下载 ImageNet 权重，离线或只验证流程时可加 `--policy.pretrained_backbone_weights=null`。不要为了示例而把训练步数当作效果保证。

恢复训练示意：

```bash
lerobot-train \
  --config_path=outputs/train/lekiwi_act/checkpoints/last/pretrained_model/train_config.json \
  --resume=true
```

以你实际生成的 `train_config.json` 路径为准，恢复时需要保留完整检查点目录，包括优化器等训练状态。

## 5. 回放和部署

回放数据：编辑 `examples/lekiwi/replay.py` 的数据路径和 episode 后运行：

```bash
python examples/lekiwi/replay.py
```

部署 ACT：先启动 host，编辑 `examples/lekiwi/rollout.py` 的模型路径、任务、运行时间，然后运行：

```bash
python examples/lekiwi/rollout.py
```

模型路径指向训练输出里的 `pretrained_model` 目录。正式 `lerobot-rollout` 入口也已保留，示例采用同步推理；推理期间电脑通过 host 控制小车。回放和部署都会产生真实动作，先完成接线、标定和摄像头配置。

## 文件怎么找

| 位置 | 用途 |
|---|---|
| `examples/lekiwi/` | 最先看的遥操作、录制、回放、部署示例 |
| `src/lerobot/robots/lekiwi/` | 小车控制、三轮运动学、host/client |
| `src/lerobot/teleoperators/so_leader/` | SO-101/SO-100 主臂 |
| `src/lerobot/policies/act/` | 原版 ACT 模型、配置和预处理 |
| `src/lerobot/scripts/lerobot_train.py` | 训练入口 |
| `src/lerobot/datasets/` | 数据集读写、视频及统计 |
| `src/lerobot/motors/motors_bus.py` | 舵机总线和 rustypot 驱动接口 |

其余公共目录是这些入口的依赖，不应继续按名称直接删除。验证结果和未验证项目见 `验证说明.md`。
