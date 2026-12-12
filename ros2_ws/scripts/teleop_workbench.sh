#!/usr/bin/env bash
# 一键工作台：主臂遥操 + 键盘底盘 + 双相机画面，同时跑起来。
#
#   bash ros2_ws/scripts/teleop_workbench.sh
#
# 顺序：前置检查 -> 检查主臂、恢复从臂标定 -> 双相机出帧自检 -> 启动 host/bridge
#       -> 启动 follow -> 打开双画面窗口。按 Ctrl+C 全部收尾。
# 可选参数见 --help。这个脚本不替代手动流程，只是把屡次踩到的前置步骤固化。
set -Eeuo pipefail

WS="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
ROOT="$(cd -- "$WS/.." && pwd)"
CONFIG="$WS/config/runtime.json"
LOG_DIR="$ROOT/logs/workbench"
DOMAIN=93
DO_RESTORE=1
DO_CAMERA_CHECK=1
DO_CAMERA_RESET=1
DO_VIEW=1
DO_CLEAN_STALE=1
VIEW_ARGS=()

usage() {
    cat <<'EOF'
用法: bash ros2_ws/scripts/teleop_workbench.sh [选项]

  --no-restore        跳过从臂标定恢复（确认 EEPROM 与文件一致时才用）
  --no-camera-check   跳过双相机出帧自检（不推荐，host 会因此启动失败）
  --no-camera-reset   自检失败时不自动复位 UVC 驱动
  --no-view           不打开双画面窗口（只要控制链路）
  --no-close-check    查看器禁用窗口关闭检测，只能用 ESC 退出（窗口显示异常时用）
  --no-clean-stale    检测到残留进程时只报告、不自动优雅停止（默认会自动清理）
  --layout horizontal|vertical   画面横排/竖排，传给查看器
  --width N           每路画面宽度，传给查看器
  --domain N          ROS_DOMAIN_ID，默认 93
  -h, --help          显示本帮助

操作键（follow 进程内）：主臂控制从臂；W/S 前后、A/D 横移、Z/X 旋转，
+/- 调速（= 也可升档），松开即停，Q 发零速并退出跟随（但工作台仍在，Ctrl+C 才全退出）。
EOF
}

while [[ $# -gt 0 ]]; do
    case "$1" in
        --no-restore) DO_RESTORE=0 ;;
        --no-camera-check) DO_CAMERA_CHECK=0 ;;
        --no-camera-reset) DO_CAMERA_RESET=0 ;;
        --no-view) DO_VIEW=0 ;;
        --no-close-check) VIEW_ARGS+=(--no-close-check) ;;
        --no-clean-stale) DO_CLEAN_STALE=0 ;;
        --layout) VIEW_ARGS+=(--layout "$2"); shift ;;
        --width) VIEW_ARGS+=(--width "$2"); shift ;;
        --domain) DOMAIN="$2"; shift ;;
        -h|--help) usage; exit 0 ;;
        *) echo "未知参数: $1" >&2; usage >&2; exit 2 ;;
    esac
    shift
done

say() { printf '\n\033[1m[%s]\033[0m %s\n' "$1" "$2"; }
die() { printf '\n\033[1m错误：\033[0m %s\n' "$1" >&2; exit 1; }

mkdir -p "$LOG_DIR"

# ---- 1. 配置与设备前置检查 -------------------------------------------------
say 1/6 "检查配置与设备"
[[ -f "$CONFIG" ]] || die "找不到 $CONFIG"

mapfile -t CFG < <(/usr/bin/python3 - "$CONFIG" <<'PY'
import json, sys
cfg = json.load(open(sys.argv[1]))
print(cfg.get("task_python", ""))
print(1 if set(cfg.get("camera_roles", [])) == {"front", "wrist"} else 0)
print(1 if cfg.get("follow_keyboard_base") else 0)
PY
)
TASK_PY="${CFG[0]:-}"
DUAL_CAM="${CFG[1]:-0}"
KEYBOARD="${CFG[2]:-0}"
[[ -x "$TASK_PY" ]] || die "runtime.json 的 task_python 不可用：$TASK_PY"
[[ "$DUAL_CAM" == 1 ]] || die "runtime.json 的 camera_roles 必须是 [\"front\", \"wrist\"]（当前不是双相机）"
[[ "$KEYBOARD" == 1 ]] || die "runtime.json 的 follow_keyboard_base 必须为 true（键盘底盘未开启）"

for dev in lekiwi_base lekiwi_leader lekiwi_front lekiwi_wrist; do
    [[ -e "/dev/$dev" ]] || die "/dev/$dev 不存在；先运行 bash ros2_ws/scripts/install-udev-rules.sh"
done
echo "四个固定设备名齐全，配置为双相机 + 键盘底盘。"

# 上一轮工作台用 setsid 在后台起 host/bridge，换个终端按 Ctrl+C 停不掉它们。
# pgrep -f 也会把"命令行里恰好带这些关键字"的进程算进来（含诊断命令自己），
# 所以先列出并过滤，再优雅收尾：逐个发 SIGINT 让 host/bridge/follow 自行断开；
# 绝不 kill 整个进程组，避免重演"强杀 host → 相机 select() timeout"。
STALE_PATTERN='(start_host\.py|task_runner\.py|dual_camera_view\.py|ros2 launch lekiwi_ros2_bridge|lekiwi_ros2_bridge/bridge)'
list_stale() {
    local line pid cmd
    while IFS= read -r line; do
        pid="${line%% *}"
        cmd="${line#* }"
        if [[ ! "$pid" =~ ^[0-9]+$ ]]; then continue; fi
        if [[ "$pid" == "$$" || "$pid" == "$PPID" ]]; then continue; fi
        if [[ "$cmd" == *"pgrep -"* || "$cmd" == *"list_stale"* ]]; then continue; fi
        if [[ "$cmd" != *"$WS/"* ]]; then continue; fi
        printf '%s\t%s\n' "$pid" "$cmd"
    done < <(pgrep -af "$STALE_PATTERN" 2>/dev/null || true)
}
show_stale() {
    local line
    while IFS= read -r line; do
        printf '    %s\n' "${line/$'\t'/  |  }"
    done <<<"$1"
}

stale="$(list_stale)"
if [[ -n "$stale" ]]; then
    echo "检测到上一轮残留的 LeKiwi 进程："
    show_stale "$stale"
    if [[ "$DO_CLEAN_STALE" == 0 ]]; then
        echo "已指定 --no-clean-stale：请在原终端按 Ctrl+C、或 ros2 service call /lekiwi/stop_follow，" >&2
        echo "再结束上面列出的 PID 后重跑；去掉该选项重跑则会自动优雅清理。" >&2
        exit 1
    fi
    echo "正在优雅停止（逐个 SIGINT → 等最多 20s → 仍存活才 TERM，不发整组信号）……"
    while IFS=$'\t' read -r pid cmd; do
        kill -INT "$pid" >/dev/null 2>&1 || true
    done <<<"$stale"
    for _ in $(seq 1 40); do
        if [[ -z "$(list_stale)" ]]; then break; fi
        sleep 0.5
    done
    stale="$(list_stale)"
    if [[ -n "$stale" ]]; then
        while IFS=$'\t' read -r pid cmd; do
            kill -TERM "$pid" >/dev/null 2>&1 || true
        done <<<"$stale"
        sleep 2
        stale="$(list_stale)"
    fi
    if [[ -n "$stale" ]]; then
        echo "以下进程未能停止，请手动结束 PID 后重跑：" >&2
        show_stale "$stale" >&2
        die "残留进程清理失败"
    fi
    echo "残留进程已清理，等待设备释放……"
    sleep 1
fi
if [[ "$DO_VIEW" == 1 && -z "${DISPLAY:-}" ]]; then
    die "没有 DISPLAY，无法打开画面窗口。请在本机桌面终端运行，或加 --no-view 只启动控制链路。"
fi

# ---- 2. 检查主臂，恢复从臂标定 --------------------------------------------
say 2/6 "核对主臂标定"
if ! "$TASK_PY" "$WS/scripts/check_calibration.py" --config "$CONFIG" --device leader \
    | tee "$LOG_DIR/leader-calibration.log"; then
    die "主臂标定检查失败，遥操未启动。查看 $LOG_DIR/leader-calibration.log。主臂装配未变时，可恢复已保存的主臂标定。"
fi

if [[ "$DO_RESTORE" == 1 ]]; then
    say 2/6 "恢复从臂标定到舵机 EEPROM"
    "$TASK_PY" "$WS/scripts/check_calibration.py" --config "$CONFIG" --restore \
        | tee "$LOG_DIR/restore.log"
    grep -q "恢复完成" "$LOG_DIR/restore.log" || die "标定恢复未确认成功，见 $LOG_DIR/restore.log"
else
    say 2/6 "跳过标定恢复（--no-restore）"
fi

# ---- 3. 双相机出帧自检（host 会独占相机，必须先确认能出帧）----------------
# 上次 host 被强杀时相机可能没干净释放，内核会留下 select() timeout 的坏状态。
# 自检失败时自动复位 UVC 驱动再测一次，避免每次都要手动敲命令或重启笔记本。
camera_check() {
    local rc=0
    "$TASK_PY" - <<'PY' | tee "$LOG_DIR/camera-check.log" || rc=1
import sys
import cv2
ok = True
for name in ("/dev/lekiwi_front", "/dev/lekiwi_wrist"):
    cap = cv2.VideoCapture(name, cv2.CAP_V4L2)
    cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"YUYV"))
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
    cap.set(cv2.CAP_PROP_FPS, 30)
    ret, frame = cap.read()
    print(f"{name}: frame={ret} shape={None if frame is None else frame.shape}")
    ok = ok and ret
    cap.release()
print("相机自检通过" if ok else "相机自检失败")
sys.exit(0 if ok else 1)
PY
    grep -q "相机自检通过" "$LOG_DIR/camera-check.log" || rc=1
    return "$rc"
}

if [[ "$DO_CAMERA_CHECK" == 1 ]]; then
    say 3/6 "双相机出帧自检"
    if ! camera_check; then
        if [[ "$DO_CAMERA_RESET" == 0 ]]; then
            die "有相机读不出帧（已指定 --no-camera-reset）。手动执行 sudo modprobe -r uvcvideo && sudo modprobe uvcvideo 或重启笔记本后重跑。"
        fi
        say 3/6 "自检失败，复位 UVC 驱动后重试（需要 sudo，会提示输入密码）"
        echo "  执行：sudo modprobe -r uvcvideo && sudo modprobe uvcvideo"
        if ! sudo modprobe -r uvcvideo || ! sudo modprobe uvcvideo; then
            die "UVC 驱动复位失败（模块可能被占用）。请重启笔记本后重跑本脚本。"
        fi
        sudo udevadm trigger --subsystem-match=video4linux || \
            die "udevadm trigger 失败；运行 bash ros2_ws/scripts/install-udev-rules.sh 后重跑。"
        links_ok=0
        for _ in $(seq 1 12); do
            if [[ -e /dev/lekiwi_front && -e /dev/lekiwi_wrist ]]; then links_ok=1; break; fi
            sleep 1
        done
        [[ "$links_ok" == 1 ]] || \
            die "复位后 /dev/lekiwi_front 或 /dev/lekiwi_wrist 未重建；运行 bash ros2_ws/scripts/install-udev-rules.sh 后重跑。"
        if ! camera_check; then
            die "复位 UVC 后仍有相机读不出帧。请重启笔记本再重跑本脚本；详见 README。"
        fi
    fi
    sleep 1  # 让 V4L2 设备完全释放，避免 host 打开时抢占
else
    say 3/6 "跳过相机自检（--no-camera-check）"
fi

# ---- 4. 启动 ROS2 实机链路 -------------------------------------------------
say 4/6 "启动 host + bridge（后台）"
# ROS 的 setup.bash 会引用若干未定义变量、个别命令返回非零，临时放宽严格模式。
set +eu
# shellcheck disable=SC1091
source "$WS/scripts/client-env.sh" real
set -eu
export ROS_DOMAIN_ID="$DOMAIN" ROS_LOCALHOST_ONLY=1
HOST_LOG="$LOG_DIR/host-$(date +%Y%m%d-%H%M%S).log"
setsid bash "$WS/scripts/start.sh" real >"$HOST_LOG" 2>&1 &
HOST_PID=$!
echo "host 日志：$HOST_LOG"

VIEWER_PID=""
workbench_session_pids() {
    local pid state command
    # setsid gives this launch its own session. The serial-owner process can survive its launcher.
    while read -r pid state command; do
        [[ "$state" != Z* ]] || continue
        if [[ "$pid" == "$HOST_PID" || "$command" == *"$WS/runtime/start_host.py"* ||
            "$command" == *"$WS/install/lekiwi_ros2_bridge/lib/lekiwi_ros2_bridge/bridge"* ]]; then
            printf '%s\n' "$pid"
        fi
    done < <(ps -s "$HOST_PID" -o pid=,stat=,args= 2>/dev/null || true)
}

cleanup() {
    trap - INT TERM EXIT
    printf '\n\033[1m[收尾]\033[0m 停止跟随、画面窗口与实机链路……\n'
    timeout 8 ros2 service call /lekiwi/stop_follow std_srvs/srv/Trigger '{}' >/dev/null 2>&1 || true
    if [[ -n "$VIEWER_PID" ]]; then kill "$VIEWER_PID" >/dev/null 2>&1 || true; fi
    if [[ -n "${HOST_PID:-}" ]]; then
        local remaining pid
        kill -INT "$HOST_PID" >/dev/null 2>&1 || true
        for _ in $(seq 1 60); do
            kill -0 "$HOST_PID" >/dev/null 2>&1 || break
            sleep 0.5
        done
        remaining="$(workbench_session_pids)"
        if [[ -n "$remaining" ]]; then
            # A graceful TERM goes to each remaining owner, even if launch already exited.
            while read -r pid; do
                kill -TERM "$pid" >/dev/null 2>&1 || true
            done <<<"$remaining"
            for _ in $(seq 1 20); do
                remaining="$(workbench_session_pids)"
                [[ -z "$remaining" ]] && break
                sleep 0.5
            done
            remaining="$(workbench_session_pids)"
            if [[ -n "$remaining" ]]; then
                echo "实机进程仍存活（PID ${remaining//$'\n'/ }），请检查 $HOST_LOG，等串口空闲再手动卸力。" >&2
                return 1
            fi
        fi
    fi
    echo "已退出。host 日志保留在 $HOST_LOG"
    echo "若从臂关节仍锁死：先用手托住手臂，再跑 python ros2_ws/scripts/release_arm_torque.py"
}
trap cleanup INT TERM EXIT

# Bridge ready 只说明桥接节点起来了；host 还在连两路相机（每路 warmup 最长 5s），
# 此阶段没有观测包，start_follow 会报 "establish a fresh host connection first"。
ready=0
for _ in $(seq 1 80); do
    if grep -q "Bridge ready" "$HOST_LOG" 2>/dev/null; then ready=1; break; fi
    if ! kill -0 "$HOST_PID" >/dev/null 2>&1; then break; fi
    sleep 0.5
done
[[ "$ready" == 1 ]] || die "桥接节点未就绪（可能相机或标定报错），查看 $HOST_LOG"
echo "Bridge ready，等待 host 完成相机连接并开始发送观测……"

# ---- 5. 启动跟随（主臂 + 键盘底盘），重试到观测真正新鲜 --------------------
say 5/6 "启动主臂跟随 + 键盘底盘"
# _start_task 要求 controller 非急停且 host 观测在 0.5s 内新鲜；失败时无副作用，可安全重试。
follow_ok=0
FOLLOW_REPLY=""
for attempt in $(seq 1 30); do
    FOLLOW_REPLY="$(timeout 15 ros2 service call /lekiwi/start_follow std_srvs/srv/Trigger '{}' 2>&1 || true)"
    if grep -q "success=True" <<<"$FOLLOW_REPLY"; then follow_ok=1; break; fi
    if (( attempt == 1 || attempt % 5 == 0 )); then
        printf '  等待 host 观测就绪（%d/30）：%s\n' "$attempt" \
            "$(grep -o "message='[^']*'" <<<"$FOLLOW_REPLY" | head -1 || true)"
    fi
    if ! kill -0 "$HOST_PID" >/dev/null 2>&1; then break; fi
    sleep 2
done
echo "$FOLLOW_REPLY"
if [[ "$follow_ok" != 1 ]]; then
    echo "--- /lekiwi/status（estop=true 需先释放急停）---"
    timeout 12 ros2 topic echo /lekiwi/status std_msgs/msg/String --once --no-daemon --full-length 2>&1 || true
    echo "--- host 日志尾部 ---"
    tail -25 "$HOST_LOG"
    die "start_follow 未成功，见上方诊断与 $HOST_LOG"
fi

# Service success only means Popen succeeded. Wait for the live worker's ready marker and fresh host.
say 5/6 "等待主臂、键盘连接及首帧跟随目标发送"
if ! python "$WS/scripts/wait_follow_ready.py" --timeout 90; then
    tail -25 "$HOST_LOG"
    die "跟随未真正就绪；检查 /lekiwi/status 中的任务日志，工作台正在收尾"
fi

# ---- 6. 打开双画面窗口 -----------------------------------------------------
if [[ "$DO_VIEW" == 1 ]]; then
    say 6/6 "打开双相机画面窗口"
    python "$WS/scripts/dual_camera_view.py" "${VIEW_ARGS[@]}" >"$LOG_DIR/viewer.log" 2>&1 &
    VIEWER_PID=$!
    # 查看器有 3s 启动宽限期（等窗口被 X 映射出来），等过了再判断进程是否存活。
    sleep 4
    if ! kill -0 "$VIEWER_PID" >/dev/null 2>&1; then
        echo "画面窗口启动失败，查看器日志：" >&2
        cat "$LOG_DIR/viewer.log" >&2
        echo "可在此终端手动重试：source ros2_ws/scripts/client-env.sh real && python ros2_ws/scripts/dual_camera_view.py" >&2
    else
        echo "查看器日志：$LOG_DIR/viewer.log（ESC 或关窗口可只关画面）"
        # 某些 OpenCV GUI 后端（GTK）不实现 WND_PROP_VISIBLE，窗口其实已显示；
        # 查看器会自行禁用关窗检测，这里只提示改用 ESC 退出。
        if grep -q "does not report WND_PROP_VISIBLE" "$LOG_DIR/viewer.log"; then
            echo "提示：该 OpenCV 后端不报告窗口可见性，关窗检测已禁用；请用 ESC 关闭画面窗口。" >&2
        fi
    fi
else
    say 6/6 "跳过画面窗口（--no-view）"
fi

cat <<'EOF'

全部就绪：
  - 主臂  -> 从臂（已确认 Follow ready，从首帧直接跟随）
  - 键盘  -> 底盘：W/S 前后、A/D 横移、Z/X 旋转、+/- 调速、松开即停
  - 窗口  -> 前视 + 腕部双画面（每路显示实时帧率 / NO SIGNAL）
  - Q     -> 发零速并退出跟随；Ctrl+C -> 停止全部并收尾

注意：键盘是全局监听，遥操期间在别的窗口敲 W/S/A/D/Z/X 也会驱动底盘。
EOF
while kill -0 "$HOST_PID" >/dev/null 2>&1; do sleep 1; done
echo "host 已退出。"
