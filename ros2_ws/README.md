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

这条命令会连接真实硬件。主控运行时长默认一小时，指令看门狗保留官方 0.5 秒超时。夹爪保持原始 0～100 标定值；机械臂旋转关节统一使用角度配置，ROS2 侧转换为弧度。`max_relative_target_degrees`（在 `runtime.json` 中配置，跟随调试时为 30 度，肩摆重定零后为 180 度）限制每次机械臂目标与当前位置的差值，不代替按实际安装设置关节范围。

`camera_roles` 同时决定 host 连接哪些相机、以及桥接层期望的相机列表（`expected_cameras`），两边读同一份配置、必须一致。某路相机临时读不出帧时，可设为 `["wrist"]`（或 `["front"]`）只挂一路，或设为 `[]` 完全不挂相机（纯控制模式）；host 会只发送状态帧，桥接层照常发布关节/夹爪/速度。跟随和键盘底盘本身不需要相机，只有采集数据集才需要双相机。恢复双相机时改回 `["front", "wrist"]`，并先修好对应相机。

## 从臂夹爪限扭和接触检测

`config/runtime.json` 的 `gripper` 配置只作用于从臂 ID 6。主控在使能力矩前写入并回读运行时 `Torque_Limit`，上限不会高于舵机里的 `Max_Torque_Limit`。主臂遥操、键盘、采集和 ACT 共用该驱动，标定文件和舵机 EEPROM 中的限扭配置不变。修改参数后重启实机主控。

| 参数 | 默认值和含义 |
|---|---|
| `torque_limit_percent` / `hold_torque_limit_percent` | `20` / `10`，普通开合及夹住后两种运行时上限，单位是寄存器百分比 |
| `contact_current_ma` / `contact_load_percent` | `300` / `15`，相电流 mA 和负载百分比，达到任一项才进入接触判断 |
| `contact_time_s` / `stationary_tolerance` | `0.2` 秒内开度变化不超过 `0.5` 个百分点 |
| `closing_error` / `hold_offset` | 请求开度比实际开度小至少 `2.0` 个百分点才可能判为接触。接触后以实测开度再收 `1.2` 个百分点作为保持目标。张开请求超过接触位置约 `2.0` 个百分点或请求全开时解除保持 |

开度 `0` 为闭合、`100` 为张开。实车首次使用先确认开合方向。主控大约每秒输出一次 `Gripper ID 6` 的开度、目标、相电流、负载和保持状态，并在确认接触时输出 `contact`。负载反馈和电流需要用实物验证，无法直接换算成夹爪指尖的力。反馈异常时阻止继续加压，有新鲜开度时仍可张开。观察到 `feedback/limit error` 或启动时 `Torque_Limit` 回读失败时，先排查接线、型号或固件。

先用实机模式单独测试夹爪，保持主臂跟随和底盘遥操关闭。在连接同一 ROS 域的终端运行：

```bash
ros2 topic pub --once /lekiwi/gripper/command std_msgs/msg/Float64 '{data: 75.0}'
ros2 topic pub --once /lekiwi/gripper/command std_msgs/msg/Float64 '{data: 0.0}'
```

先空夹，确认实测开度随指令变化，接近闭合目标时通常不会判为接触。再张开，将轻质积木放在桌面上，手离开夹爪后发闭合命令。主控应出现 `contact`，保持状态变为 `holding=True`，随后发张开指令应松开。如果空夹就提前触发、实际夹住却检测不到，或保持时物体滑落，先保留两组开度、电流和负载日志，再调整阈值或保持上限。底盘静止，物体留在桌面上完成首轮验证。

离线测试使用 LeRobot Python 和模拟舵机总线。在仓库根目录执行：

```bash
/home/liushixun/miniconda3/envs/lekiwi_act/bin/python -m unittest discover -s lerobot-lekiwi-act/tests -p test_lekiwi_gripper.py -v
```

## ROS2 接口

| 接口 | 类型 / 单位 |
|---|---|
| `/cmd_vel` | `geometry_msgs/Twist`，x/y 为 m/s，z 为 rad/s |
| `/arm/joint_commands` | `sensor_msgs/JointState`，指定 name/position，五个旋转关节使用 rad；不是轨迹执行 action |
| `/joint_states` | 五个旋转关节状态，rad；不把归一化夹爪伪装为旋转关节 |
| `/lekiwi/gripper/command`、`/lekiwi/gripper/state` | `std_msgs/Float64`，范围 0～100，与官方标定一致 |
| `/camera/front/image_raw`、`/camera/wrist/image_raw` | `sensor_msgs/Image`，rgb8，传感器 QoS |
| `/camera/front/image_raw/compressed`、`/camera/wrist/image_raw/compressed` | `sensor_msgs/CompressedImage`，转发主控的 JPEG，只保留最新一帧 |
| `/lekiwi/base_velocity` | `geometry_msgs/TwistStamped`，轮速换算的底盘速度，不是定位或里程计 |
| `/lekiwi/status` | JSON 字符串，连接状态、控制模式、急停、任务 PID/退出码和日志路径 |
| `/lekiwi/use_ros`、`use_record`、`use_policy` | `std_srvs/Trigger`，切换控制来源并清空旧指令；后两者仅切换来源，不自动启动任务 |
| `/lekiwi/start_follow`、`stop_follow` | `std_srvs/Trigger`，启动或停止主臂持续跟随 |
| `/lekiwi/start_recording`、`stop_recording` | `std_srvs/Trigger`，启动/停止受管理的采集进程 |
| `/lekiwi/start_policy`、`stop_policy` | `std_srvs/Trigger`，启动/停止受管理的 ACT 部署进程 |
| `/lekiwi/estop` | `std_srvs/SetBool`，true 锁定停止，false 释放并回到 ROS 模式，等待新指令 |

关节名称依次为 `shoulder_pan`、`shoulder_lift`、`elbow_flex`、`wrist_flex`、`wrist_roll`。名字和目标数量必须对应，可只更新其中几个。默认底盘合成平移速度上限 0.3m/s，旋转速度上限 90°/s。

急停：

```bash
ros2 service call /lekiwi/estop std_srvs/srv/SetBool '{data: true}'
```

急停锁定后会拒绝控制指令并请求停止受管理任务。释放急停不会自动恢复运动。服务只在桥接层生效；主控进程失联时由官方看门狗停止底盘。没有发布虚构的 `/odom`、地图、TF 或相机内参；这份封装不包含导航或 MoveIt。

## 主臂持续跟随

在实机主控运行、两臂已标定、键盘遥操窗口已关闭时，主臂摆在任何姿势都可以直接启动：

```bash
ros2 service call /lekiwi/start_follow std_srvs/srv/Trigger '{}'
ros2 service call /lekiwi/stop_follow std_srvs/srv/Trigger '{}'
```

第一条开始跟随，第二条在操作结束时退出跟随。启动后从臂以有限速度（`runtime.json` 的 `follow_catchup_speed`，默认 60°/s，夹爪按 0~100 开度计）从当前姿势自动追上主臂，日志先打印 `Follow catch-up from` 列出各关节起点，追上后打印 `Follow ready` 并直通跟随（主臂读数直接下发，不再逐周期等观测包）。注意：追赶阶段从臂会自己动，启动前确认从臂行程范围内没有障碍物、线缆。`follow_keyboard_base` 为 `false` 时此模式只驱动从臂、底盘保持静止；为 `true` 时键盘同时控制底盘——桥接层会放行底盘速度，仍受 0.3 m/s / 90°/s 限幅和 0.3 s 命令看门狗保护，跟随进程停止发命令后底盘自动归零。host 侧目标钳位由 `runtime.json` 的 `max_relative_target_degrees` 控制（肩摆重定零后为 180°）。**直通阶段不再给舵机加全局速度帽**：`runtime.json` 的 `follow_arm_speed` 默认 `0`，即解除 `Goal_Speed` 限速，各关节按自身最大速度追主臂；该值由 launch 传给桥接层参数 `follow_arm_speed` 再交给 `core.Controller`。之前固定 60°/s 会让带整条手臂、行程又长的肩抬（ID 2）明显滞后；若觉得动作太猛，把 `follow_arm_speed` 设成 120~200°/s 可重新限速。启动追赶阶段仍受 `follow_catchup_speed` 的每周期步长限制，不会突然甩动，但解除限速后实车测试仍建议先从小幅动作开始。持续到手动停止、急停或通信中断。测试跟随不创建数据集。启动服务返回的日志路径可用 `tail -f` 查看。

主从臂某个关节的机械零位固定不一致时，可用 `runtime.json` 的 `follow_joint_offsets_degrees` 做单关节补偿，键是完整的从臂动作名，正值表示增大从臂目标角度。例如 `"arm_shoulder_pan.pos": 10.0` 表示肩摆目标增加 10°。先停掉跟随再修改，重新启动跟随才生效；首次标定方向时只用 ±10° 小步测试，确认后再设为实测偏差，避免反向补偿造成大角度误动。该配置只影响主臂跟随，不改舵机标定，也不影响键盘遥操和数据采集。

需要同时用键盘控制底盘时，把 `follow_keyboard_base` 设为 `true` 再启动跟随，不要另开独立键盘遥操窗口。主臂继续控制从臂；按住 W/S 前进/后退、A/D 左/右横移、Z/X 左/右旋转，松开即零速。轻点 R/F 升/降速度档，三档分别为 0.1/0.2/0.3 m/s 和 30/60/90°/s，默认最低档。按 Q 会先发送底盘零速再退出跟随。该功能使用 pynput 全局键盘监听，需要可用的 X11 桌面会话；Wayland 或无桌面环境会明确报错而不是假装已启用。

本机 `runtime.json` 的 `keyboard_invert_strafe` 校正工作台和录制时 `A/D` 的横移方向。修改后重新启动跟随或录制任务即可生效。

### 肩摆（ID 1）零位差约 90° 的根治

用 `follow_joint_offsets_degrees` 给肩摆加固定 -90° 虽然能对齐中位，但会把从臂目标推到原标定量程（约 ±119.5°）之外；主臂往一个方向转时，从臂会在仍有机械余量的位置被软件限位卡住，host 同时打印 `Relative goal position magnitude had to be clamped to be safe`。根治方式是只给从臂 ID 1 重新定零并放开整圈量程，而不是永久依赖软件偏移：

1. 停止所有跟随/录制任务，并停止终端 A 的 `start.sh real`。
2. 把主臂肩摆摆到标定中位（约 0°），手动把从臂肩摆摆到相同物理朝向。
3. 在 conda `lekiwi_act` 环境先预览：

```bash
python ros2_ws/scripts/recenter_shoulder_pan.py
```

确认主臂角度接近 0°、两臂物理对齐，再加 `--apply`：

```bash
python ros2_ws/scripts/recenter_shoulder_pan.py --apply
```

脚本会备份并更新从臂标定文件、EEPROM 和 `runtime.json`：把当前对齐姿态设为肩摆 0°，量程改为 0–4095（约 ±180°），移除 `-90°` 软件补偿，并把 `max_relative_target_degrees` 提高到 180°，避免 host 每秒步钳位造成 ID 2/4 跟随迟缓。完成后重启 `start.sh real`，再启动跟随。写入过程中肩摆力矩保持关闭，不会自己转动；**确认线缆不会绕圈**后再测试整圈范围。

## 一键工作台：遥操 + 键盘底盘 + 双相机画面

三件事可以同时跑：主臂控制从臂、键盘控制底盘、一个窗口显示前视与腕部画面。链路是
`主臂 / 键盘 → follow 子进程 → ZMQ → 桥接层 → host → 舵机`，图像走另一条
`host → ZMQ 观测 → 桥接层 → /camera/{front,wrist}/image_raw/compressed → 查看器`。
查看器默认接收主控生成的 JPEG，桥接层在有原图订阅者时才发送 `image_raw`。查看器只订阅 ROS 话题，因此不会和 host 抢相机。

### 一键启动

```bash
cd ~/Projects/lekiwi-ros2-humble
bash ros2_ws/scripts/teleop_workbench.sh
```

脚本依次完成：检查四个固定设备名与配置 → 只读核对主臂标定 → 恢复从臂标定到舵机 EEPROM
→ **双相机出帧自检** → 后台启动 `start.sh real` → 等 `Bridge ready` 后**重试** `/lekiwi/start_follow`
直到 host 观测新鲜 → 打开双画面窗口。按 `Ctrl+C` 会依次停止跟随、画面窗口和实机链路。
日志在 `logs/workbench/`。

主臂标定与舵机存储不一致时，工作台会停止在标定检查，详情见 `logs/workbench/leader-calibration.log`。确认主臂装配未变、原标定文件有效后，在 `lekiwi_act` 环境执行 `lerobot-calibrate --teleop.type=so101_leader --teleop.port=/dev/lekiwi_leader --teleop.id=so101_leader`，提示时直接回车复用文件。恢复前先停止占用主臂串口的跟随或录制任务。

**为什么需要重试**：`Bridge ready` 只表示桥接节点起来了，此时 host 还在连接两路相机
（每路 warmup 最长 5 秒），尚未发送观测；`/lekiwi/start_follow` 会返回
`Release emergency stop and establish a fresh host connection first`。脚本最多重试 30 次、
每 2 秒一次，失败时才打印 `/lekiwi/status` 和 host 日志诊断（若 `estop=true` 需先释放急停）。
手动流程遇到同样提示时，等 host 日志出现 `Waiting for commands...` 后再调用即可。

**相机自检失败会自动复位**：上次 host 被强杀时相机来不及 `disconnect()`，内核会留下
`select() timeout` 的坏状态。脚本自检失败时会提示输入 sudo 密码，自动执行
`modprobe -r uvcvideo && modprobe uvcvideo` + `udevadm trigger` 并复测一次；仍失败才要求重启笔记本。
因此**结束工作台请用 `Ctrl+C`**，脚本只给 launch 主进程发 SIGINT 让 host 优雅退出；
直接 `kill` 整个进程组会再次把相机状态弄坏。

常用选项：`--no-restore`（确认 EEPROM 已一致时跳过）、`--no-camera-check`（不推荐）、
`--no-camera-reset`（禁止自动复位 UVC）、`--no-view`（只要控制链路）、
`--no-close-check`（查看器不判断关窗、只能用 ESC 退出）、
`--no-clean-stale`（残留进程只报告不自动清理）、`--layout vertical`、
`--width 640`、`--domain 93`。

**残留进程自动清理**：脚本 [1/6] 会列出本工作区的 host、bridge、follow 和查看器进程，再逐个发 `SIGINT`。等 20 秒仍存在的进程会收到 `SIGTERM`。清理结束后等待串口和相机释放，再进入自检。加 `--no-clean-stale` 时只打印清单并退出。

**画面窗口诊断**：查看器启动后有 3 秒宽限期，不会把「窗口还没被 X 映射出来」误判成用户关窗（旧版会一启动就退出，日志只有两行）。`logs/workbench/viewer.log` 会打印 OpenCV 版本、`DISPLAY`、启动时的窗口可见属性和退出原因（`ESC pressed` / `window closed` / `ROS shutdown`）。**OpenCV 4.5 的 GTK 后端不实现 `WND_PROP_VISIBLE`（实测恒返回 -1），窗口其实已经显示**；查看器检测到负值会自动禁用关窗检测并打印 `does not report WND_PROP_VISIBLE`，此时请用 **ESC** 退出，工作台只给一条提示，不再误报「窗口未出来」。只有属性 >= 0 且宽限期后仍不可见才会打印真正的警告；也可加 `--no-close-check` 完全禁用检测。

**退出后关节锁死**：启动器退出后，实机主控有时仍持有从臂串口，手动卸力脚本会打不开设备。工作台收尾会检查本次启动会话里的主控及桥接进程，逐个请求正常退出，然后确认它们已结束。主控处理退出信号时会释放舵机力矩、关闭相机和 ZeroMQ。若控制进程仍在，工作台会列出 PID，可以用 `fuser -v /dev/lekiwi_base` 核对串口占用。

若仍锁死（例如进程被强杀、或用了旧 host），先**用手托住从臂**（松力矩后肩抬会带着整条手臂因重力下垂、并确认行程内无障碍），再在 conda `lekiwi_act` 环境运行：

```bash
python ros2_ws/scripts/release_arm_torque.py            # 从臂 + 底盘，输入 y 确认
python ros2_ws/scripts/release_arm_torque.py --yes      # 跳过确认
python ros2_ws/scripts/release_arm_torque.py --device leader
```

脚本只写 `Torque_Enable=0`，不改标定、不改目标位置、不重新上电；运行前确认 `start.sh real` 已停止、串口没被占用。

手动复位相机（不走脚本时）：

```bash
sudo modprobe -r uvcvideo && sudo modprobe uvcvideo
bash ros2_ws/scripts/install-udev-rules.sh
```

### 手动等价流程（不用一键脚本时）

终端 A 启动实机链路、终端 B 触发跟随，与「主臂持续跟随」一节相同；画面单独开一个终端：

```bash
cd ~/Projects/lekiwi-ros2-humble
export ROS_DOMAIN_ID=93 ROS_LOCALHOST_ONLY=1
source ros2_ws/scripts/client-env.sh real
python ros2_ws/scripts/dual_camera_view.py          # --layout vertical 可竖排
```

窗口里每路显示实时帧率，某路断流会显示 `NO SIGNAL`。退出按 **ESC 或关闭窗口**，
不要用 `Q`——`Q` 是跟随任务里「发零速并退出」的按键。若颜色不对加 `--no-swap`。
需要对照原图链路时给查看器加 `--raw`，或用 `ros2 run rqt_image_view rqt_image_view` 选择单路原图。查看器默认使用 JPEG，可用 `ros2 topic hz /camera/front/image_raw/compressed` 检查前视预览消息频率。

**注意**：键盘底盘是 pynput 全局监听，遥操期间在别的窗口敲 `W/S/A/D/Z/X` 也会驱动底盘；
需要敲命令时先按 `Q` 退出跟随。不要同时打开独立的键盘遥操窗口。`camera_roles` 为 `[]`
或单相机时，查看器把未启用的相机显示为 `NO SIGNAL`。采集双相机数据集前恢复
`["front", "wrist"]`。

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
