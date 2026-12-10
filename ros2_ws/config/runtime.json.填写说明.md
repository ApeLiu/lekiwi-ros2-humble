# runtime.json 填写说明：腕部单摄

配置本体是本目录的 `runtime.json`。JSON 不允许注释，修改时保留引号和逗号。真机运行路径继续使用 `/home/liushuo/Lekiwi`。

## 相机与设备

| 字段 | 当前值 | 含义 |
|---|---|---|
| `robot_port` | `/dev/ttyACM0` | 车体机械臂和底盘电机串口 |
| `leader_port` | `/dev/ttyACM1` | SO101 示教臂串口 |
| `front_camera` | 空字符串 | 前置相机关闭 |
| `wrist_camera` | `/dev/v4l/by-path/pci-0000:00:14.0-usb-0:4.3:1.0-video-index0` | 唯一腕部相机设备路径 |
| `wrist_rotation` | `180` | 沿用原来这台相机的旋转方向；画面不正时按实际调整 |
| `camera_warmup_s` | `20` | 相机预热秒数 |
| `fps` | `25` | 采集与主控帧率 |

主控、采集与模型部署共用 `runtime/lekiwi_runtime_config.py` 构造相机参数，当前图像输出为 320×240、YUYV 采集。允许的旋转角度是 0、90、180、270。只用腕部相机时不需要填 `front_camera`。

在 `lerobot` Conda 环境中用 `lerobot-find-port`、`lerobot-find-cameras opencv` 和 `ls -l /dev/v4l/by-path/` 核实本机串口与摄像头路径。车体和示教臂都需要先完成电机设置与标定；标定 ID 与 `robot_id` / `leader_id` 保持一致。

## 采集条数与按键

| 字段 | 当前值 | 含义 |
|---|---|---|
| `episodes` | `10` | 每次最多保存的有效演示条数 |
| `episode_time_s` | `30.0` | 每条最长秒数 |
| `reset_time_s` | `10.0` | 条间复位秒数，期间不录制 |
| `task` | `实时遥操演示` | 应改成实际任务，如夹取方块 |

N/右箭头结束当前阶段并进入下一阶段；R/左箭头丢弃当前条重录，复位期间也有效；Q/Esc 结束会话并保存未丢弃的有效数据。重录与空段不计入条数。桌面键盘监听不可用的后台环境仍按时间自动分段，可用 ROS 停止服务结束。

## 数据与训练

| 字段 | 当前值 | 含义 |
|---|---|---|
| `dataset_repo_id` | `local/lekiwi_wrist_demo` | 新腕部数据集标识 |
| `dataset_root` | `/home/liushuo/Lekiwi/data/lekiwi_wrist_demo` | 新数据目录，开始采集前应不存在 |

旧 `front` 数据保留不动。新采集使用 `observation.images.wrist`，不要直接把旧模型配置中的相机名称改掉后当作新模型使用。训练脚本从这份配置读取数据 ID 和目录，训练命令为：

```bash
bash /home/liushuo/Lekiwi/ros2_ws/scripts/train_act.sh
```

如使用自定义配置，设置 `LEKIWI_RUNTIME_CONFIG=/配置文件路径.json`；`--dataset.root` 和其他训练 CLI 参数仍可在命令后覆盖。默认模型输出 `/home/liushuo/Lekiwi/outputs/lekiwi_wrist_act`。训练总步数看 `--steps`，每批样本数看 `--batch_size`，它们与采集条数是不同参数。

## 部署与回位

将 `policy_path` 填为真实训练结果的 `pretrained_model` 目录；`policy_device` 当前为 `cuda`，`policy_duration_s` 当前为 `60` 秒。模型的相机名称与尺寸必须与当前 `wrist` 配置一致。

正常到时结束只回机械臂/夹爪初始姿态，底盘三轴速度为 0；这表示停车，不会把底盘开回原来的位置。完整的采集/策略动作仍可包含非零底盘速度。急停、停止策略服务或切换控制来源会优先停止控制，不继续后台回位。
