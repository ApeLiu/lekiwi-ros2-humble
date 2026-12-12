# LSX 软件修复验证记录（2026-12-12）

保留 front+wrist 双相机、YUYV、设备固定名称、现有实机绝对路径和夹爪保护。未连接相机、串口或机器人，未运行标定、真实训练或策略推理。

## 已完成的验证

- 216 项本地测试通过，另有 18 个子测试通过；1 个依赖 ROS/Qt 的测试模块跳过。
- 305 个 Python 文件通过 AST 语法检查，8 个 Shell 文件通过 bash -n，runtime.json 解析通过。
- git diff --check 通过。
- 测试覆盖采集 N/R/Q/Esc、信号退出、丢弃和部分保存、模型相机及九维状态/动作检查、训练脚本路径、六关节回位、首帧直接跟随、无启动插值、初始反馈缺失/过期时拒绝发送、编码阻塞时继续控制、停机顺序与部分连接清理、夹爪保护、速度寄存器回读重试、标定只读预览与异常/中断回滚。
- 新增覆盖：60 Hz 控制/30 FPS 保存及非整数频率比、采样时观测与动作配对、过期/损坏相机拒绝刷新缓存、真实推理循环观测故障退出并跳过回位、断流后必须重启任务、急停断流及恢复保持、轮子零速写入回读与丢包重试、启动力矩前清零、标定恢复备份/部分写入/Ctrl+C/回滚失败、两套 Python 测试入口分流。
- 真实双相机 H.264 数据写入和读取验证通过：虚拟时钟下 0.2 秒发送 12 次控制指令、保存 6 帧，读取两路视频并验证九维动作的采样值。设备为模拟对象，编码器、数据集 writer/reader 为实际实现；该结果不代表实机已达到 60 Hz。

独立环境中运行（需要项目的 Python 测试依赖）：

```bash
export PYTHONPATH="$PWD/ros2_ws/src/lekiwi_ros2_bridge:$PWD/lerobot-lekiwi-act/src"
PYTHONDONTWRITEBYTECODE=1 PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 PYNPUT_BACKEND=dummy \
python -m pytest -p no:cacheprovider \
  ros2_ws/src/lekiwi_ros2_bridge/test lerobot-lekiwi-act/tests \
  --ignore=ros2_ws/src/lekiwi_ros2_bridge/test/test_ros_integration.py \
  --ignore=ros2_ws/src/lekiwi_ros2_bridge/test/test_launch_files.py \
  --ignore=ros2_ws/src/lekiwi_ros2_bridge/test/test_transport.py \
  --ignore=ros2_ws/src/lekiwi_ros2_bridge/test/test_workbench_shutdown.py -q
```

## 本机无法完成的验证

完整 pytest 已尝试：test_ros_integration.py 因缺少 rclpy 在收集阶段失败；launch 测试需要 ROS 的 launch/launch_ros；真实 Qt/ROS 窗口测试缺少运行环境。test_transport.py 的本地 TCP 绑定被沙箱拒绝，test_workbench_shutdown.py 的进程查询受沙箱限制，无法观察模拟孤儿进程退出。这些测试需在机器人 Linux ROS2 Humble 环境重跑：`bash ros2_ws/scripts/test.sh`。

`test.sh` 已分开使用 ROS Python 3.10 和 runtime.json 中的 LeRobot Python ≥3.12；两套解释器的分流已用隔离脚本测试验证，实际 ROS 测试仍未运行。

60 Hz 为控制调度目标，不是实测物理跟随频率。需要在实机查看 Host cadence、跟随 CycleTimer 和 Recording cadence 日志，验证串口、相机和电机负载下的频率及跟随误差。零速回读验证目标寄存器，实际制动距离未测；断电或强制杀进程无法执行软件回滚，但写入前已保存 EEPROM 备份。真实 CUDA 训练、模型动作效果和电机速度/限扭效果也仍需实机验证。
