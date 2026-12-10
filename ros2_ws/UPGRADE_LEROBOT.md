# LeRobot 源码升级说明

## 本次更新

- 上游：<https://github.com/huggingface/lerobot>。
- 分支与固定版本：`main`，`7317d6a0d3891c3d338e7287a504b279045e3846`。
- 包版本号：`0.7.1`；版本号相同不代表源码相同，以 `lerobot-lekiwi-act/UPSTREAM_REVISION.json` 中的完整编号为准。
- 原先的裁剪副本已替换为完整官方源码归档，包括源码、安装元数据、示例、文档和上游测试；没有嵌套 `.git` 历史。归档中的 Git LFS 指针仍是指针，需要相应测试资产时另行下载。
- 上游文件保持原样；本项目的机器人配置、仲裁端口、`/home/liushuo/...` 路径、现有标定与历史数据保持不动。当前单腕部相机的新数据默认保存到 `/home/liushuo/Lekiwi/data/lekiwi_wrist_demo`，训练从 `runtime.json` 读取同一目录。

这份版本提供 `CompositeTeleoperator`、`KeyboardToBaseActionProcessorStep` 和接受 `teleop=` / `robot=` 的 `make_default_processors()`，与 `runtime/task_runner.py` 的新遥操作调用相匹配。

## 在真机电脑更新安装

源码同步到 `/home/liushuo/Lekiwi` 后，使用现有的 LeRobot Conda 解释器重新安装。不要装入 ROS2 Humble 的 Python3.10 环境；LeRobot 要求 Python3.12 或以上。下面的操作只针对 `lerobot` 环境，保留本项目的 CUDA 12.8 与 CPU TorchCodec 版本约束。

```bash
LEROBOT_PYTHON=/home/liushuo/miniconda3/envs/lerobot/bin/python
CONSTRAINTS=/home/liushuo/Lekiwi/ros2_ws/config/constraints.txt

"$LEROBOT_PYTHON" --version
"$LEROBOT_PYTHON" -m pip install -c "$CONSTRAINTS" \
  --index-url https://download.pytorch.org/whl/cu128 torch torchvision
"$LEROBOT_PYTHON" -m pip install -c "$CONSTRAINTS" \
  --index-url https://download.pytorch.org/whl/cpu torchcodec

cd /home/liushuo/Lekiwi/lerobot-lekiwi-act
"$LEROBOT_PYTHON" -m pip install -c "$CONSTRAINTS" \
  -e '.[lekiwi,core_scripts,training]'
"$LEROBOT_PYTHON" -m pip check
```

`pip` 不读取 `pyproject.toml` 的 uv 索引配置，因此上面分别指定 PyTorch CUDA 索引与 TorchCodec CPU 索引。已有的三项约束为 `torch==2.11.0+cu128`、`torchvision==0.26.0+cu128`、`torchcodec==0.17.0+cpu`。

原 `config/tested-linux-environment.txt` 是旧快照的冻结记录，不要将它作为本次新版的完整安装清单回装。新版可视化依赖要求更新的 `rerun-sdk`，旧清单中的 `0.33.1` 不满足新版范围。新版完整环境需要在真机重新验证后再导出。

## 检查实际导入的源码和接口

以下检查只导入类和查看签名，不连接电机或摄像头。

```bash
"$LEROBOT_PYTHON" - <<'PY_CHECK'
import inspect
from pathlib import Path
import lerobot
from lerobot.processor import KeyboardToBaseActionProcessorStep, make_default_processors
from lerobot.teleoperators.composite import CompositeTeleoperator

expected = Path('/home/liushuo/Lekiwi/lerobot-lekiwi-act/src/lerobot').resolve()
actual = Path(lerobot.__file__).resolve()
assert actual.is_relative_to(expected), f'加载了另一份 LeRobot: {actual}'
inspect.signature(make_default_processors).bind(teleop=None, robot=None)
print('源码路径:', actual)
print('处理器接口:', inspect.signature(make_default_processors))
print('组合遥操作:', CompositeTeleoperator.__name__)
print('键盘映射:', KeyboardToBaseActionProcessorStep.__name__)
PY_CHECK
```

## 与 ROS2 的关系

- 继续使用本项目 `ros2_ws/scripts/start.sh`、ROS 服务及 `runtime/task_runner.py`。
- `examples/lekiwi/` 已恢复官方示例，含上游的示例 IP、串口和数据集占位值；它们不是本项目的开箱即用 ROS 启动入口。直接连接主控默认端口的示例会绕过本项目的控制仲裁。
- 本机源码检查与无硬件测试不能代替 Linux/ROS2 Humble、真实串口与摄像头、CUDA 训练以及 ACT 部署验证。升级前的验证报告只记录旧环境。
