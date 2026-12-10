# runtime.json 填写说明（接线后照着填）

> 本文件只是**说明**，不是配置本体。真正生效的是同目录下的 `runtime.json`。
> **为什么不能直接在 json 里写注释**：`runtime.json` 是标准 JSON，`start_host.py` 用 `json.loads` 读取，
> 一旦加 `//` 或 `#` 注释就会解析失败、程序崩溃。所以这里单独说明。
>
> 接好线、按下面 6 步测出实际值后，告诉我「接好了」，我帮你写回 `runtime.json`。

---

## 第 1 步：查车上串口（从臂+底盘那块板）

```bash
conda activate lerobot
unset PYTHONPATH
lerobot-find-port        # 提示时只拔插【车上】这块板，别动主臂那块
```

记下端口，例如 `/dev/ttyACM1`。

- 要填的字段：`robot_port`
- 当前值：`/dev/ttyACM0`  ← 改成实测值

---

## 第 2 步：查桌面主臂串口

```bash
lerobot-find-port        # 这次只拔插【主臂】那块板
```

记下端口，例如 `/dev/ttyACM0`。

- 要填的字段：`leader_port`
- 当前值：`/dev/ttyACM1`  ← 改成实测值

---

## 第 3 步：标定车上 9 个电机（必须做，否则起不来）

```bash
ls -l "$car_port"        # car_port 是第 1 步测出的车体端口
lerobot-calibrate --robot.type=lekiwi --robot.port="$car_port" \
  --robot.id=lekiwi --robot.cameras='{}'
```

- 标定成功标志：`Calibration saved to`
- 生成的标定文件：`~/.cache/huggingface/lerobot/calibration/robots/lekiwi/`
- 这一项**不涉及 json 字段**，但 `start_host.py` 会检查标定是否存在，缺了直接退出。

---

## 第 4 步：查两路摄像头

```bash
ls -l /dev/v4l/by-id /dev/v4l/by-path
lerobot-find-cameras opencv    # 依次插车头、腕部，看抓图辨认
```

| 摄像头 | 字段 | 当前值 | 改成实测值 |
| --- | --- | --- | --- |
| 车头（front） | `front_camera` | `/dev/video0` | 实测 `/dev/videoN` |
| 腕部（wrist） | `wrist_camera` | `/dev/video2` | 实测 `/dev/videoN` |

> 一个 USB 摄像头可能暴露多个 `/dev/videoN` 节点，以能产出正确画面的那个为准。

---

## 第 5 步：改任务名和录制目录

| 字段 | 当前值 | 改成 |
| --- | --- | --- |
| `task` | `请修改为实际演示任务` | 真实任务名，如 `夹取红方块`（不填真名会报错退出） |
| `dataset_root` | `/home/liushuo/Lekiwi/data/lekiwi_demo` | 每次录制换一个新目录（脚本要求该目录**不存在**） |

---

## 第 6 步：其它字段（一般不用动，仅说明用途）

| 字段 | 当前值 | 用途 / 什么时候改 |
| --- | --- | --- |
| `robot_id` | `lekiwi` | 车体标定身份，与第 3 步 `--robot.id` 保持一致即可 |
| `leader_id` | `so101_leader` | 主臂标定身份，第 7 节已标定，保持不动 |
| `front_rotation` | `180` | 车头画面旋转角度，若画面倒了再调 |
| `wrist_rotation` | `90` | 腕部画面旋转角度，同上 |
| `host_duration_s` | `3600` | host 连接时长（1 小时），够用 |
| `max_relative_target_degrees` | `10.0` | 单步最大相对目标角（安全限幅） |
| `fps` | `30` | 帧率 |
| `episodes` | `2` | 录制条数 |
| `episode_time_s` | `30.0` | 每条时长 |
| `reset_time_s` | `10.0` | 复位间隔 |
| `dataset_repo_id` | `local/lekiwi_demo` | 数据集标识 |
| `policy_path` | `""` | ACT 模型路径（实时遥操用不到，先留空） |
| `policy_device` | `cuda` | 策略推理设备 |
| `policy_duration_s` | `60` | 策略运行时长 |

---

## 接好线后怎么继续

告诉我「接好了」，并把第 1、2、4 步测出的**串口号和摄像头号**发我，
我帮你一次性写回 `runtime.json`，然后按下面的顺序往下走：

1. 起实物链路：`ros2 launch lekiwi_ros2_bridge real.launch.py`
2. 验收：`ros2 topic echo /lekiwi/status std_msgs/msg/String --once --no-daemon` 看 `host_connected: true`
3. 遥操：`ros2 service call /lekiwi/use_record trigger` + `ros2 service call /lekiwi/start_recording trigger`
