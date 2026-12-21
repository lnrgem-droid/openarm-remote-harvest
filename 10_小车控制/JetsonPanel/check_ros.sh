#!/bin/bash
echo "当前终端 ROS_DISTRO=${ROS_DISTRO:-未设置}"
command -v ros2 || command -v roscore || echo '当前 PATH 未找到 ros2 或 roscore'
for setup in /opt/ros/*/setup.bash "$HOME"/*/install/setup.bash; do
  [ -f "$setup" ] || continue
  echo "发现 $setup"
  (
    source "$setup" || exit 1
    echo "版本 ${ROS_DISTRO:-未知}  ROS_VERSION=${ROS_VERSION:-未知}"
    if command -v ros2; then
      ros2 --help >/dev/null && echo 'ROS 2 CLI 正常'
      ros2 pkg prefix rc_chassis_control || echo '此环境未找到底盘包'
    elif command -v rosversion; then rosversion -d; fi
  )
done
