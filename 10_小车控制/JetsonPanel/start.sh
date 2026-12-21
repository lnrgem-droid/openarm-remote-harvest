#!/bin/bash
set -e
cd "$(dirname "$0")"
case "${1-all}" in
  check) exec bash check_ros.sh ;;
  all|1|lift|2|drive) ;;
  *) echo '用法：bash start.sh [all|lift|drive|check]'; exit 2 ;;
esac
for tool in ssh python3; do
  command -v "$tool" >/dev/null || { echo 'sudo apt install openssh-client python3-tk'; exit 1; }
done
[ -n "$DISPLAY" ] || { echo '请在 Ubuntu 图形桌面终端运行'; exit 1; }
opts=(-o ControlPersist=no -o ConnectTimeout=6 -o ServerAliveInterval=3 -o ServerAliveCountMax=2 -o HostKeyAlias=jetson-panel -o StrictHostKeyChecking=yes -o UserKnownHostsFile=./known_hosts)
host="nvidia@${JETSON_IP:-openarm-jetson}"
python3 -c 'import tkinter' || { echo '请安装 python3-tk'; exit 1; }
exec python3 -B panel_client.py "$host" "${opts[@]}"
