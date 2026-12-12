# LeKiwi ROS2 Humble 封装

[失联保持、启动反馈和推理停止修复](../docs/remaining-runtime-fixes-2026-12-12.md)

[采集顺序与按键：先保存，再复位](../docs/record-save-reset-2026-12-12.md)

[录制就绪、调速与配置选择修复](../docs/record-readiness-fixes-2026-12-12.md)

[本轮六项审查修复](../docs/audit-fixes-2026-12-12.md)

本版采集和 ACT 的 `observation.state`、`action` 均为 6 维机械臂/夹爪位置，另保存当前配置的相机图像。底盘由键盘独立控制，三轴速度不进入数据或模型输入输出。旧 9 维数据与模型不自动转换，新采集请选择新的 `dataset_root` 并训练 6 维模型。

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

按住才动，松开时取消尚未到达的目标。终端只知道键被按下、不知道何时松开，所以按键由一个小窗口接收，窗口要先点一下拿到焦点；焦点离开窗口时会发送停车及关节保持指令。从臂默认按 30°/s 请求舵机限速，目标领先量按速度计算，限制在 4–10°，默认 6°；未启用舵机限速时目标按时间递增、领先量不超过 6°。松键后以新鲜实测位置替换旧目标，实际停止仍受通信和电机响应影响。主动移动目标保留标定范围的 2° 余量；超范围时只能往回走，松键仍会取消残余目标。主控断线或急停时由桥接层和 host 的看门狗停车。Esc、Q 或 Ctrl+C 退出。

```bash
source /home/liushixun/Projects/lekiwi-ros2-humble/ros2_ws/scripts/client-env.sh mock   # 或 real，和启动主控的终端在同一个域
python /home/liushixun/Projects/lekiwi-ros2-humble/ros2_ws/scripts/keyboard_teleop.py
```

主控若用 `start.sh real /实际路径/experiment.json` 启动，键盘窗口也加 `--config /实际路径/experiment.json`，以读取同一 `robot_id` 的标定限位。也可设置 `RUNTIME_CONFIG`；显式 `--config` 优先，未指定则沿用项目默认配置。

默认底盘 0.05 米/秒、转向 0.2 弧度/秒、从臂 30 度/秒。`--base-speed 0.07 --turn-speed 0.45` 是仿真的默认速度，`--arm-speed` 调从臂速度，合法范围为大于 0 且不超过 **300°/s**，例如 `--arm-speed 120`。这是请求的速度上限，实际速度由舵机和负载决定。实车上某个关节的方向和仿真相反时，用 `--invert shoulder_pan,wrist_roll` 这样的参数把它反过来。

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

这条命令会连接真实硬件。主控运行时长默认一小时，host 看门狗上限默认 0.5 秒，本封装控制包的有效期最长 0.3 秒，以更早期限为准；到期停车并保持机械臂当前实测姿态。夹爪保持原始 0～100 标定值；机械臂旋转关节统一使用角度配置，ROS2 侧转换为弧度。`max_relative_target_degrees`（在 `runtime.json` 中配置，跟随调试时为 30 度，肩摆重定零后为 180 度）限制每次机械臂目标与当前位置的差值，不代替按实际安装设置关节范围。

`camera_roles` 同时决定 host、桥接层、采集与推理的相机列表。默认 `["front", "wrist"]`；也支持 `["wrist"]`、`["front"]` 或 `[]` 纯控制模式。相机采用实机使用的 YUYV，front 默认旋转后 640×480、wrist 默认旋转后 480×640；名称、尺寸和旋转从同一配置读取。推理前会核对模型需要的相机名称和形状，以及状态/动作维度；切换相机数量后要使用对应配置训练的模型。一键工作台面向双相机，单/无相机使用手动启动流程。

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

急停锁定后会拒绝控制指令并请求停止受管理任务。即使观测过期也发送底盘零速，不使用旧机械臂位置产生目标；收到新鲜反馈后锁存关节保持位置，急停状态继续保留。释放急停不会自动恢复运动。

host 在串口连接后、相机预热前确认轮子目标速度为零，并在使能力矩前再次确认。停车使用逐轮写入和回读，有限次重试后仍失败会报错并阻止后续运动；空闲看门狗每 0.25 秒继续确认零速。退出时如停车确认失败，会尝试关闭轮子力矩再等待图像线程清理。回读确认的是舵机目标寄存器为零，实际停止距离仍需真机测量。没有发布虚构的 `/odom`、地图、TF 或相机内参；这份封装不包含导航或 MoveIt。

## 主臂持续跟随

在实机主控运行、两臂已标定、键盘遥操窗口已关闭时，主臂摆在任何姿势都可以直接启动：

```bash
ros2 service call /lekiwi/start_follow std_srvs/srv/Trigger '{}'
ros2 service call /lekiwi/stop_follow std_srvs/srv/Trigger '{}'
```

第一条开始跟随，第二条在操作结束时退出跟随。主臂、客户端和键盘连接完成、取得一份有效的新鲜从臂反馈后，从**第一帧**开始直接发送主臂的完整关节目标（加上已配置的关节零位补偿），默认 60 Hz。没有启动缓慢追赶、插值或到位等待，后续也不逐周期等待图像/从臂观测。首帧成功发送后打印 `Follow ready`；这个标志表示连接和指令发送就绪，不表示两臂物理姿态已经一致。

`follow_arm_speed` 默认 `0`，不额外施加舵机速度上限；可以设为 `300` 等正值请求限速。直接跟随时首个目标可能与从臂当前位置相差较大，启动前尽量让两臂姿态接近。host 仍保留实际标定范围、`max_relative_target_degrees`、夹爪保护和超时停车。

`follow_keyboard_base` 为 `false` 时底盘保持零速；为 `true` 时键盘同时控制底盘，仍受 0.3 m/s、90°/s 和 0.3 s 命令看门狗约束。任务持续到手动停止、急停或通信中断；测试跟随不创建数据集，启动服务返回的日志路径可用 `tail -f` 查看。

主从臂某个关节的机械零位固定不一致时，可用 `runtime.json` 的 `follow_joint_offsets_degrees` 做单关节补偿，键是完整的从臂动作名，正值表示增大从臂目标角度。例如 `"arm_shoulder_pan.pos": 10.0` 表示肩摆目标增加 10°。先停掉跟随再修改，重新启动跟随才生效；首次标定方向时只用 ±10° 小步测试，确认后再设为实测偏差，避免反向补偿造成大角度误动。该配置只影响主臂跟随，不改舵机标定，也不影响键盘遥操和数据采集。

需要同时用键盘控制底盘时，把 `follow_keyboard_base` 设为 `true` 再启动跟随，不要另开独立键盘遥操窗口。主臂继续控制从臂；按住 W/S 前进/后退、A/D 左/右横移、Z/X 左/右旋转，松开即零速。轻点 +（或 =）/- 升/降速度档，每次按下只切换一档，三档分别为 0.1/0.2/0.3 m/s 和 30/60/90°/s，默认最低档。按 Q 会先发送底盘零速再退出跟随。该功能使用 pynput 全局键盘监听，需要可用的 X11 桌面会话；Wayland 或无桌面环境会明确报错而不是假装已启用。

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

## 低延迟主从跟随参数

更新代码后，在机器人 Linux 电脑的项目根目录确认 LeRobot 环境加载的是本目录源码，再构建桥接：

```bash
conda activate lekiwi_act
python -m pip install -e ./lerobot-lekiwi-act --no-deps
python -c 'import lerobot; print(lerobot.__file__)'  # 应指向本项目下的 lerobot-lekiwi-act/src
conda deactivate
bash ros2_ws/scripts/build.sh
bash ros2_ws/scripts/teleop_workbench.sh
```

在 `config/runtime.json` 修改以下字段，再重启实机主控和跟随。相机/数据集帧率与控制频率分开：

| 字段 | 默认值 | 含义 |
|---|---|---|
| `control_hz` | `60` | host 串口控制与桥接转发的目标频率 |
| `follow_hz` | `60` | 独立跟随及采集时主臂采样和目标发送频率，必须不低于 `fps` |
| `observation_hz` | `30` | 状态/图像观测发送频率；保持不高于控制频率 |
| `fps` | `30` | 相机和录制数据集帧率；训练/推理保持与采集时间尺度一致 |
| `follow_arm_speed` | `0` | 正常跟随时额外舵机速度上限；`0` 不额外限速，设 `300` 表示请求上限 300°/s |
| `observation_timeout_s` | `0.5` | 客户端完整观测及桥接层反馈的超时秒数；缺失或损坏的已配置相机帧不能刷新有效时间 |

设备连接和初始反馈检查完成后，首帧直接发送最新主臂目标，不额外插值、不等待从臂追到相同姿态。`Follow ready` 在首帧目标成功发送后出现。JPEG 编码从串口控制循环移出；桥接层先处理控制，再按订阅需要解码原图。队列优先保留最新值，避免旧指令积压。

跟随日志会报告实际循环频率及超时情况，用它判断机器人电脑是否达到配置值。60 Hz 是调度目标，不能保证物理零延迟；如果实测明显低于目标，先检查日志中的串口重试、CPU/USB 负载和舵机负载，再调整频率。单独提高 `fps` 会增加相机和采集负担。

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
直到 host 观测新鲜 → 等待存活的跟随任务报告 `Follow ready`、主臂和键盘连接完成且首帧目标已发送 → 打开双画面窗口。按 `Ctrl+C` 会依次停止跟随、画面窗口和实机链路。
日志在 `logs/workbench/`。

主臂标定与舵机存储不一致时，工作台会停止在标定检查，详情见 `logs/workbench/leader-calibration.log`。确认主臂装配未变、原标定文件有效后，在 `lekiwi_act` 环境执行 `lerobot-calibrate --teleop.type=so101_leader --teleop.port=/dev/lekiwi_leader --teleop.id=so101_leader`，提示时直接回车复用文件。恢复前先停止占用主臂串口的跟随或录制任务。

`check_calibration.py --restore` 会先把所选电机的真实 EEPROM 保存为标定文件旁的 `.eeprom-before-restore-日期时间.json`，再关闭力矩并写入。写入中断、回读不一致或 Ctrl+C 会尝试逐个回滚并复核，结束后保持力矩关闭；通信失败无法完成回滚时会明确列出失败电机并保留备份。默认不带 `--restore` 的检查仍只读。强制杀进程或断电无法执行软件回滚。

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

采集进程使用 SO101 主臂控制机械臂、键盘控制底盘。底盘连续按键需要可用的 X11 键盘会话；无可用监听时底盘发送零速，机械臂仍可采集。后台任务在无桌面、无交互终端时按定时参数运行，可用停止服务结束。数据只保存到本地，不自动上传。中途停止会保存当前时序有效的部分 episode；主动按 R 丢弃或采样时序无效的片段不保存。停止服务立即切回 ROS/零速，后台可能还需编码和 finalize；等待状态显示任务退出，再开始新任务。

采集控制与数据保存已分开调度：同一线程按 `follow_hz`（默认 60 Hz）读取主臂、发送完整目标，按 `fps`（默认 30 FPS）取得观测并写入图像/动作样本；复位期间继续控制但不保存。每个保存时刻都读取观测并与该时刻的主臂动作配对，期间按需检查流的新鲜度。日志 `Recording cadence` 分别列出指令和样本的实际频率；硬件或编码导致遗漏整帧时间槽时，会清空当前条并报错结束，不补写旧帧；已保存的其他条保留，检查日志后重采。

采集中来源冻结、漏采样或超时导致时序无效时，当前条会丢弃；复位报错时，上一条已保存的数据保留。推理将观测丢失或已配置相机损坏记录为硬件观测故障，退出时不再发起回位运动。桥接层停止当前任务并返回 ROS 控制，恢复数据流不会自动恢复旧任务，需要重新调用启动服务。超时以内允许使用最近一份完整数据度过短暂的包间隔。

| 采集时的按键 | 作用 |
|---|---|
| N / 右箭头 | 结束当前录制，先保存再复位；复位时按则跳过剩余复位时间 |
| R / 左箭头 | 丢弃尚未保存的当前片段，复位后重录；复位期间忽略 R，不撤销已保存条目 |
| Q / Esc | 保存当前有效片段并结束；如果该片段已主动标为丢弃，则不保存 |
| +（或 =）/ - | 底盘升/降速度档，不占用 R 重录键 |
| W/S、A/D、Z/X | 底盘前后、横移、旋转，松开停车 |

键盘为全局监听时，在其他窗口输入这些字母也会触发操作。无可用监听时使用定时器和停止服务。

采集参数均在 `config/runtime.json`：

| 字段 | 当前默认值 | 含义 |
|---|---|---|
| `episodes` | `2` | 最多保存的有效条数；丢弃重录不占条数 |
| `episode_time_s` | `30` | 每条录制的最长秒数 |
| `reset_time_s` | `10` | 条目之间整理场景的秒数，不录入数据 |
| `fps` | `30` | 每秒采样帧数，不是遥操控制频率 |
| `task` | 待填写 | 实际任务描述，录制前必须修改占位内容 |
| `dataset_repo_id` | `local/lekiwi_demo` | 数据集标识；训练脚本同步读取，不自动上传 |
| `dataset_root` | 配置中的实机路径 | 本地保存目录；每次新采集换一个未存在的目录 |

例如最多 10 条、每条 45 秒、复位 15 秒，改为 `episodes: 10`、`episode_time_s: 45`、`reset_time_s: 15`。已有数据目录不能直接覆盖；相对目录统一相对于项目根目录解析。

训练无需占用机器人或 ROS2：

```bash
bash /home/liushixun/Projects/lekiwi-ros2-humble/ros2_ws/scripts/train_act.sh
```

脚本读取 `runtime.json` 的数据目录、数据集 ID 和训练 Python。默认输出目录为项目根目录的 `outputs/lekiwi_act`。参数在命令后覆盖，例如：

```bash
bash ros2_ws/scripts/train_act.sh \
  --steps=50000 --batch_size=8 --save_freq=5000 \
  --policy.optimizer_lr=0.00001 \
  --output_dir=outputs/lekiwi_act_run2
```

| 训练参数 | 默认值 | 含义 |
|---|---|---|
| `--steps` | `100000` | 优化器更新次数，**不是完整遍历数据集的轮数** |
| `--batch_size` | `8` | 每次更新采样的样本数；显存不足时减小 |
| `--save_freq` | `20000` | 每隔多少训练步保存检查点，结束时也保存 |
| `--policy.optimizer_lr` | `0.00001` | ACT 优化器学习率 |
| `--policy.chunk_size` | `100` | 每次预测的动作序列长度 |
| `--policy.n_action_steps` | `100` | 每次预测后执行多少步，不能大于 chunk_size |
| `--policy.device` | `cuda` | 训练设备 |
| `--env_eval_freq` | `0`（脚本指定） | 禁用训练期间仿真环境评估 |

粗略遍历次数约等于 `steps × batch_size ÷ 可训练样本数`；动作序列采样、裁尾和数据划分会影响精确值。新实验使用新输出目录。默认 ACT 视觉骨干首次训练可能下载 ImageNet 权重。恢复训练示例：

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

测试使用独立 ROS_DOMAIN_ID=91 和临时端口，不连接真实设备。消息时效检查使用 host 记录的源头采样时间；ROS 消息时间戳使用节点的 ROS 时钟。它们不等于相机硬件曝光时间，目前没有相机标定和传感器硬件时间同步。此次软件修复的本地验证范围和未验证部分见 [验证记录](../docs/verification-2026-12-12.md)。

`test.sh` 分两轮执行：ROS/Qt/传输测试使用 ROS Python 3.10，LeRobot 与其他离线测试使用 `runtime.json` 的 `task_python`（Python ≥3.12）。两个环境都需要 pytest；不把 LeRobot/PyTorch 安装进 ROS 环境。可用 `TASK_PYTHON` 覆盖离线测试解释器，用 `RUNTIME_CONFIG` 指定配置文件。

本次跨项目统一修复的行为、数据格式和配置兼容要求见 [统一修复说明](../docs/unified-repair-2026-12-12.md)。
