#!/usr/bin/env bash
set -eu
cd -- "$(dirname -- "$0")"
mode=${1:?缺少模式}
round=${2:?缺少轮次}
session=${3:?缺少会话名}
[[ $mode =~ ^(check|round|validation|depth|point)$ && $round =~ ^[123]$ && $session =~ ^[[:alnum:]_-]+$ ]] || exit 2
host=openarm-jetson
opts=(-o BatchMode=yes -o StrictHostKeyChecking=yes -o ConnectTimeout=6 -o ServerAliveInterval=3 -o ServerAliveCountMax=3)
files=(README.md config.json run.sh collect.py camera.py ros_reader.py)
digest=$(sha256sum -- "${files[@]}" | sha256sum | cut -d' ' -f1)
remote="dev/openarm_calibration_capture/versions/$digest"
echo "连接 Jetson 并核对独立程序目录……"
ssh -n "${opts[@]}" "$host" "mkdir -p '$remote'"
rsync -rt --checksum -e 'ssh -o BatchMode=yes -o StrictHostKeyChecking=yes -o ConnectTimeout=6' -- "${files[@]}" "$host:$remote/"
echo "本次会话保存在 Jetson 的 ~/openarm_calibration/$session"
exec ssh -T "${opts[@]}" "$host" "cd '$remote' && PYTHONUNBUFFERED=1 bash run.sh --desktop --mode '$mode' --round '$round' --session \"\$HOME/openarm_calibration/$session\""
