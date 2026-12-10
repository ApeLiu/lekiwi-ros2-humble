# lekiwi_ros2_bridge 静态代码 Review

> 审查对象：`ros2_ws/src/lekiwi_ros2_bridge/` + `ros2_ws/runtime/`
> 审查时间：2026-11-24
> 性质：无真机的静态分析，聚焦真机上可能暴露的问题

## 总体评价

代码质量**相当高**，工程化程度好：
- 核心逻辑（`core.py`）纯函数化、无硬件/ROS 依赖，单元测试覆盖充分（`test_core.py` 覆盖了单位换算、限幅、状态机、急停、原子性、非法输入）
- 控制仲裁（单一控制源、看门狗、急停锁存）设计严谨
- 传输层对恶意/异常帧做了防御（大小上限、去重、有限循环次数）
- 进程管理（`tasks.py`）不阻塞 ROS 回调，优雅处理子进程退出

以下是发现的问题，按严重程度分级。

---

## 一、高优先级（建议真机前确认或修复）

### 1. `arm()` 没有相对目标限幅（`core.py`）
- 底盘的 `twist` 有 `max_linear`/`max_angular_deg` 限幅，但机械臂的 `arm()` 直接把用户给定的绝对角度写进 goals，**没有 `max_relative_target_degrees` 的钳制**。
- `runtime.json` 里配置了 `max_relative_target_degrees: 10.0`，README 也说"限制每次机械臂目标与当前位置的差值"，但这个限制只作用在 `start_host.py` 的官方 `LeKiwiConfig(max_relative_target=...)` 上，**ROS2 侧 `/arm/joint_commands` 这条路径没有实现限幅**。
- 真机风险：如果上层（比如未来接策略）发一个跳跃的关节目标，机械臂会直接冲过去，可能撞机。
- 建议：在 `Controller.arm()` 或 `action()` 里对 `goals` 相对 `state` 的差值做钳制，与 `max_relative_target_degrees` 对齐。

### 2. 急停释放后的"位置回读"语义需确认（`core.py` `estop`/`action`）
- 急停锁定时 `action()` 返回 `positions = self.state`（回读当前状态，保持机械臂不动），这合理。
- 但释放急停（`estop(False)`）会调 `select("ros")`，此时 `select` 里 `goals = {k: self.state[k]...}` 会把目标重置为当前状态，同时 `armed = False`。
- 之后 `action()` 因 `not self.armed` 返回 None，**不会下发任何指令**，直到收到新的 ROS 命令。这个设计是"安全优先"，但意味着释放急停后机械臂是"冻结"而非"回中/伺服"，需要使用者明确知道。
- 这不是 bug，但 README 对"释放急停后机械臂处于什么状态"描述不足，真机调试时容易困惑。建议补充文档。

### 3. `tasks.py` 的 `finished()` 里 SIGKILL 阈值逻辑
```python
os.killpg(self.proc.pid, signal.SIGKILL if age > 35.0 else signal.SIGTERM)
```
- 30 秒后开始发信号，`age > 35.0` 才 SIGKILL。但 `stop()` 里已经发过一次 SIGINT，`finished()` 里 30s 发 SIGTERM、35s 发 SIGKILL。
- 语义上没问题，但 `age > 35.0` 这个边界：如果 `finished()` 每 20ms 被轮询（`close()` 里 sleep 0.02），35s 阈值能正常触发。真机上若记录进程因编码视频迟迟不退出，最多等 35 秒，可接受。
- 低风险，仅提示：SIGKILL 会导致 LeRobot 数据集 `finalize()` 不执行，视频文件可能不完整。`task_runner.py` 的 `finally: dataset.finalize()` 在 SIGKILL 下**不会执行**，需在真机测试时留意中途强杀导致的损坏数据集。

---

## 二、中优先级（健壮性/一致性）

### 4. 端口硬编码与 mock 端口不一致
- `bridge_node.py` 默认端口是 `5555/5556`（真实主控）、`5655/5656` 是 mock。
- `mock.launch.py` 用 mock 端口，`real.launch.py` 用真实端口，这个分离是对的。
- 但 `bridge_node.py` 的 `defaults` 里写的是真实端口，若有人直接 `ros2 run lekiwi_ros2_bridge bridge` 不经过 launch 文件，会去连 `5555/5556` 而 mock_host 在 `5655/5656`，连不上。属于"用法陷阱"，README 已提示要经过 launch 文件，风险低。

### 5. `parse_header` 对相机顺序的严格性
- `expected_cameras = {"front", "wrist"}` 用 set 比较，但 `bridge_node._tick` 里 `zip(names, frames[1:])` 依赖 names 顺序与 frames 顺序一致。
- mock_host 固定发 `["front", "wrist"]`，真实主控 `lekiwi_host.py` 的顺序需与之一致，否则 front/wrist 图像会互换。这是真机上**必须核对**的点（摄像头 `front_rotation`/`wrist_rotation` 也依赖正确对应）。

### 6. `runtime.json` 缺 schema 校验
- `tasks.py`/`start_host.py` 直接 `cfg["xxx"]` 取值，键缺失会 KeyError。虽被 try/except 部分包裹，但 `start_host.py` 的 `main()` 里 `cfg["robot_port"]`、`cfg["fps"]` 等未被包裹，配置写错会直接 traceback。
- 建议加一个轻量配置校验，或至少 README 给出一份完整字段说明 + 示例值。

---

## 三、低优先级 / 观察项

### 7. `mock_host.py` 的停止条件
- `stopped` 由 SIGINT/SIGTERM 触发，但 `while not stopped` 循环里没有其他退出条件。若 launch 文件里 mock_host 进程没被正确终止，会一直占着 5655/5656 端口。
- `mock.launch.py` 里是否有 on_exit 处理需确认（`real.launch.py` 有 RegisterEventHandler，mock 未读）。

### 8. `tasks.py` 的 `cwd` 计算
```python
cwd=str(Path(self.config).parent.parent)
```
- config 是 `ros2_ws/config/runtime.json`，`parent.parent` = `ros2_ws`。但 `task_runner.py` 在 `ros2_ws/runtime/`，且它 import `lerobot.*`（在 `lerobot-lekiwi-act`），依赖 `PYTHONPATH` 或已安装的 lerobot 包。
- 真机环境里 lerobot 是通过 `-e file:///...lerobot-lekiwi-act` 装进 conda 环境的，所以 cwd 不影响 import，但 `task_runner.py` 里 `from lerobot...` 能否找到，取决于 conda 环境是否装好 lerobot。这已由 `tasks.py` 的 `Path(self.python).is_file()` 检查部分兜底，但 lerobot 包本身没检查。

---

## 四、建议的真机验证清单（给有硬件的人）

1. **相机顺序**：确认 front/wrist 图像在 ROS2 topic 上没互换（问题 5）
2. **关节相对限幅**：发一个大幅 `/arm/joint_commands`，确认机械臂不会暴冲（问题 1）
3. **急停全链路**：真实急停 → 确认电机立刻停；释放 → 确认机械臂保持冻结而非自行运动（问题 2）
4. **中途停止采集**：录制中强杀，确认数据集不损坏、`finalize` 能正常收尾（问题 3）
5. **底盘看门狗**：停止发 `/cmd_vel` 后 0.5s 内底盘归零（README 声称 0.3s）
6. **串口/摄像头路径**：`/dev/ttyACM*`、`/dev/video*` 的编号与实际接线一致

---

## 五、结论

软件层（编译、15 个测试、mock、ROS 交互）全部通过，架构扎实。**真机前最值得优先处理的是问题 1（机械臂相对限幅缺失）和问题 5（相机顺序核对）**，这两个直接关系安全与数据正确性。其余多为文档/健壮性层面。
