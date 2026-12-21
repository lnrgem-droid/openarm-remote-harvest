#!/usr/bin/env bash
set -eo pipefail

cd /home/nvidia/nav_ws
source /opt/ros/humble/setup.bash
source /home/nvidia/nav_ws/install/setup.bash

# systemd creates this directory for user nvidia before executing this script.
exec 9>/run/rc-chassis-control/launch.lock
flock -n 9 || { echo 'Another service launcher holds the lock' >&2; exit 75; }

deadline=$((SECONDS + 90))
while [[ ! -c /dev/ucan401 || ! -r /dev/ucan401 || ! -w /dev/ucan401 ||
         ! -c /dev/rc485 || ! -r /dev/rc485 || ! -w /dev/rc485 ]]; do
    if (( SECONDS >= deadline )); then
        echo 'USB-CAN or RC receiver is not ready after 90 seconds' >&2
        exit 75
    fi
    sleep 1
done
sleep 2
if fuser -s /dev/ucan401 /dev/rc485; then
    echo 'USB-CAN or RC receiver is already in use; refusing duplicate launch' >&2
    exit 75
fi

exec /opt/ros/humble/bin/ros2 launch rc_chassis_control rc_chassis_control.launch.py
