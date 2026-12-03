# LeKiwi ROS2 Humble 封装

位置：`/home/liushixun/Projects/lekiwi-ros2-humble/ros2_ws`。原始源码保留在 `/home/liushixun/Projects/lekiwi-ros2-humble/lerobot-lekiwi-act`，本工作空间新增 ROS2 接口、Python3.12 任务入口和启动脚本，不改 ACT 算法。

## 两个环境如何运行

| 环境 | 路径 | 用途 |
|---|---|---|
| ROS2 / Python3.10 | `/home/liushixun/Projects/lekiwi-ros2-humble/.venvs/ros2` | ROS2 节点、消息、图像和控制仲裁 |
| LeRobot / Python3.12 | conda 环境 `lekiwi_act`（`~/miniconda3/envs/lekiwi_act`，见 `config/runtime.json` 的 `task_python`） | 官方主控、SO101 采集、ACT 训练和推理 |

ROS2 环境保留系统 numpy/OpenCV/rclpy 的二进制兼容性，只额外安装 pyzmq。LeRobot 使用独立 PyTorch/CUDA 依赖，不替换系统 Python，不修改现有 Conda 环境。

运行链路：ROS2 节点连接官方主控 `5555/5556`；录制客户端走 `5565/5566`；ACT 客户端走 `5575/5576`。桥接层复制观测，使 ROS2 与当前 LeRobot 任务同时获得图像；控制来源一次只选一个。使用这套封装时不要再直接运行连接 `5555/5556` 的旧 examples 脚本，否则会绕过仲裁并争抢主控观测。

## 先运行模拟模式

```bash
bash /home/liushixun/Projects/lekiwi-ros2-humble/ros2_ws/scripts/start.sh
```

不加参数默认 mock。它只启动合成图像/状态主控，使用独立的 `5655/5656` 端口，不导入舵机驱动。任务启动服务默认禁用。mock 启动固定在 `ROS_DOMAIN_ID=92`、`ROS_LOCALHOST_ONLY=1`（可用环境变量覆盖），与真实硬件和其他 ROS 工作隔离。

另一个终端（先退出 conda 环境；用 `client-env.sh` 进入同一个域，否则看不到话题、发的指令也不会被接收）：

```bash
conda deactivate
source /home/liushixun/Projects/lekiwi-ros2-humble/ros2_ws/scripts/client-env.sh mock
ros2 topic list
ros2 topic echo /joint_states
ros2 topic echo /lekiwi/status
```

测试底盘指令（模拟模式下不会产生真实动作）：

```bash
ros2 topic pub --rate 10 /cmd_vel geometry_msgs/msg/Twist \
  '{linear: {x: 0.1, y: 0.0}, angular: {z: 0.0}}'
```

停止发布后约 0.3 秒底盘目标归零。节点启动/主控重连时不会自动恢复旧指令。

## 键盘遥控

`scripts/keyboard_teleop.py` 用键盘同时控制底盘和从臂，不需要主臂，按键和 Ekumen 仿真一致：

| 底盘 | 按住 |
|---|---|
| W / S | 前进 / 后退 |
| A / D | 左移 / 右移 |
| Z / X | 左转 / 右转 |
| 空格 | 停车 |

| 从臂 | 按住（前一个增大，后一个减小） |
|---|---|
| T / G | 肩摆 |
| Y / H | 肩抬 |
| U / J | 肘部 |
| I / K | 腕俯仰 |
| O / L | 腕拧转 |
| P / ; | 夹爪 |

按住才动，松开就停。终端只知道键被按下、不知道何时松开，所以按键由一个小窗口接收，窗口要先点一下拿到焦点；焦点离开窗口（或主控掉线、急停）时底盘立即停。从臂按住时以固定速度连续移动：目标每 25 毫秒前进一小步，并且始终领先实测位置不超过 6°，所以舵机跟不上或被挡住时目标不会跑远，松开后最多再走完剩下的 6° 就停。目标不超出整车标定范围（留 2° 余量），所以要先完成整车标定；实测位置已经在范围外的关节只能往回走，窗口里会标红提示。Esc、Q 或 Ctrl+C 退出。

```bash
source /home/liushixun/Projects/lekiwi-ros2-humble/ros2_ws/scripts/client-env.sh mock   # 或 real，和启动主控的终端在同一个域
python /home/liushixun/Projects/lekiwi-ros2-humble/ros2_ws/scripts/keyboard_teleop.py
```

默认底盘 0.05 米/秒、转向 0.2 弧度/秒、从臂 30 度/秒。`--base-speed 0.07 --turn-speed 0.45` 是仿真的默认速度，`--arm-speed` 调从臂速度。实车上某个关节的方向和仿真相反时，用 `--invert shoulder_pan,wrist_roll` 这样的参数把它反过来。

## 接真实硬件

编辑 `config/runtime.json`：实际车体/主臂串口、摄像头路径和旋转方向、与标定时相同的 ID、数据目录、任务描述、模型目录，以及 `task_python`（LeRobot 环境的 Python 解释器，桥接层和启动脚本都从这里解析任务环境）。串口和相机用固定名字（见下一节），其余按实际填写。标定走官方命令，环境是 conda `lekiwi_act`，ID 必须和 `runtime.json` 一致（主臂 `so101_leader`，车体 `lekiwi`）。车体标定只需要接了 9 个舵机的那块板（`/dev/lekiwi_base`），先确认板子没认反：

```bash
python ros2_ws/scripts/check_servo_ids.py   # /dev/lekiwi_base 应答 ID 1~9，/dev/lekiwi_leader 应答 ID 1~6
lerobot-calibrate --robot.type=lekiwi --robot.port=/dev/lekiwi_base --robot.id=lekiwi --robot.cameras={}
```

`--robot.cameras={}` 不能省：官方默认的相机配置是 `/dev/video0`（笔记本自带摄像头）加相机不支持的 MJPG 格式，标定会在连接相机时失败。相机没有标定步骤，方向由 `runtime.json` 的 `front_rotation`、`wrist_rotation` 决定，装好后看画面正不正再改。舵机 ID 设置用 `lerobot-setup-motors`。

### 固定设备名

串口和相机的编号（`/dev/ttyACM0`、`/dev/video2`）由系统按插入顺序分配，插拔顺序一变就可能互换。`config/udev/99-lekiwi.rules` 给四个设备各起一个固定名字，`runtime.json` 的 `robot_port`、`leader_port`、`front_camera`、`wrist_camera` 填这些名字：

| 固定名字 | 设备 | 怎么认 |
|---|---|---|
| `/dev/lekiwi_base` | 底盘板 | USB 序列号，插任意口都认得 |
| `/dev/lekiwi_leader` | 主臂板 | USB 序列号，插任意口都认得 |
| `/dev/lekiwi_front` | 前视相机 | 所插的 USB 口，换口要改规则 |
| `/dev/lekiwi_wrist` | 腕部相机 | 所插的 USB 口，换口要改规则 |

安装一次即可，改了规则文件后重装：

```bash
bash /home/liushixun/Projects/lekiwi-ros2-humble/ros2_ws/scripts/install-udev-rules.sh
```

笔记本自带摄像头也会出现在 `/dev/video*` 里，配置里不要使用它。

```bash
bash /home/liushixun/Projects/lekiwi-ros2-humble/ros2_ws/scripts/start.sh real
```

这条命令会连接真实硬件。主控运行时长默认一小时，指令看门狗保留官方 0.5 秒超时。夹爪保持原始 0～100 标定值；机械臂旋转关节统一使用角度配置，ROS2 侧转换为弧度。`max_relative_target_degrees` 默认 10 度，限制每次机械臂目标与当前位置的差值，不代替按实际安装设置关节范围。

## ROS2 接口

| 接口 | 类型 / 单位 |
|---|---|
| `/cmd_vel` | `geometry_msgs/Twist`，x/y 为 m/s，z 为 rad/s |
| `/arm/joint_commands` | `sensor_msgs/JointState`，指定 name/position，五个旋转关节使用 rad；不是轨迹执行 action |
| `/joint_states` | 五个旋转关节状态，rad；不把归一化夹爪伪装为旋转关节 |
| `/lekiwi/gripper/command`、`/lekiwi/gripper/state` | `std_msgs/Float64`，范围 0～100，与官方标定一致 |
| `/camera/front/image_raw`、`/camera/wrist/image_raw` | `sensor_msgs/Image`，rgb8，传感器 QoS |
| `/lekiwi/base_velocity` | `geometry_msgs/TwistStamped`，轮速换算的底盘速度，不是定位或里程计 |
| `/lekiwi/status` | JSON 字符串，连接状态、控制模式、急停、任务 PID/退出码和日志路径 |
| `/lekiwi/use_ros`、`use_record`、`use_policy` | `std_srvs/Trigger`，切换控制来源并清空旧指令；后两者仅切换来源，不自动启动任务 |
| `/lekiwi/start_recording`、`stop_recording` | `std_srvs/Trigger`，启动/停止受管理的采集进程 |
| `/lekiwi/start_policy`、`stop_policy` | `std_srvs/Trigger`，启动/停止受管理的 ACT 部署进程 |
| `/lekiwi/estop` | `std_srvs/SetBool`，true 锁定停止，false 释放并回到 ROS 模式，等待新指令 |

关节名称依次为 `shoulder_pan`、`shoulder_lift`、`elbow_flex`、`wrist_flex`、`wrist_roll`。名字和目标数量必须对应，可只更新其中几个。默认底盘合成平移速度上限 0.3m/s，旋转速度上限 90°/s。

急停：

```bash
ros2 service call /lekiwi/estop std_srvs/srv/SetBool '{data: true}'
```

急停锁定后会拒绝控制指令并请求停止受管理任务。释放急停不会自动恢复运动。服务只在桥接层生效；主控进程失联时由官方看门狗停止底盘。没有发布虚构的 `/odom`、地图、TF 或相机内参；这份封装不包含导航或 MoveIt。

## 采集与 ACT

配置好主臂、标定、有效任务描述和一个未使用的数据目录后：

```bash
ros2 service call /lekiwi/start_recording std_srvs/srv/Trigger '{}'
ros2 service call /lekiwi/stop_recording std_srvs/srv/Trigger '{}'
```

采集进程使用 SO101 主臂控制机械臂、键盘控制底盘；需要本机可用的桌面键盘会话。通过纯 SSH 启动时，可能还需要按实际桌面会话配置 DISPLAY/XAUTHORITY。数据只保存到本地，不自动上传。中途停止会保存当前已经采集的部分 episode。停止请求立即切回 ROS/零速，后台进程可能还需时间编码和 finalize；等待状态显示任务退出，再开始新任务。

训练无需占用机器人或 ROS2：

```bash
bash /home/liushixun/Projects/lekiwi-ros2-humble/ros2_ws/scripts/train_act.sh
```

脚本的默认数据路径取自 `runtime.json`，训练环境与输出目录（`outputs/lekiwi_act`）由脚本按工作空间位置解析。默认 ACT 视觉骨干首次训练可能下载 ImageNet 权重。恢复示例：

```bash
conda activate lekiwi_act
lerobot-train --config_path=/home/liushixun/Projects/lekiwi-ros2-humble/outputs/lekiwi_act/checkpoints/last/pretrained_model/train_config.json --resume=true
```

把 `runtime.json` 中的 `policy_path` 填为实际 `pretrained_model` 目录，确认数据关节/图像与实机一致后：

```bash
ros2 service call /lekiwi/start_policy std_srvs/srv/Trigger '{}'
ros2 service call /lekiwi/stop_policy std_srvs/srv/Trigger '{}'
```

任务服务返回“启动”表示子进程已创建；加载模型、设备连接和后续退出情况以 `/lekiwi/status` 及 `/home/liushixun/Projects/lekiwi-ros2-humble/logs/tasks/` 的日志为准。不会同时启动采集和 ACT；待旧任务退出后再启动新任务。

## 构建与验证

```bash
bash /home/liushixun/Projects/lekiwi-ros2-humble/ros2_ws/scripts/build.sh
bash /home/liushixun/Projects/lekiwi-ros2-humble/ros2_ws/scripts/test.sh
```

测试使用独立 ROS_DOMAIN_ID=91 和临时端口，不连接真实设备。图像/状态时间戳是主控观测到达桥接节点的时间，官方协议不提供硬件采集时间；目前没有相机标定和传感器时间同步。
