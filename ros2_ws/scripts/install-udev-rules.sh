#!/usr/bin/env bash
# 把固定设备名的 udev 规则装进系统，需要输入一次 sudo 密码。改了规则文件后重新运行即可。
#
# 装好后四个设备各有一个固定名字，不随 /dev/ttyACM*、/dev/video* 的编号变化：
#   /dev/lekiwi_leader  主臂板
#   /dev/lekiwi_base    底盘板
#   /dev/lekiwi_front   前视相机
#   /dev/lekiwi_wrist   腕部相机
set -euo pipefail

here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
rules="$here/../config/udev/99-lekiwi.rules"

sudo cp "$rules" /etc/udev/rules.d/99-lekiwi.rules
sudo udevadm control --reload-rules
sudo udevadm trigger --subsystem-match=tty --subsystem-match=video4linux
sleep 1

echo "固定后的设备名："
ls -l /dev/lekiwi_* 2>/dev/null || echo "没有找到 /dev/lekiwi_*：规则没有匹配上，或者有设备没插。"
