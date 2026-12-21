#!/usr/bin/env bash
set -eo pipefail
root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
if [[ "${1:-}" != "--help" && "${1:-}" != "-h" && "${1:-}" != "" ]]; then
    export ROS_LOCALHOST_ONLY="${ROS_LOCALHOST_ONLY:-1}"
    source "${CALIB_ROS_SETUP:-/opt/ros/humble/setup.bash}"
    if [[ -n "${CALIB_ROS_OVERLAY:-}" ]]; then
        source "$CALIB_ROS_OVERLAY"
    fi
fi
exec "${CALIB_TRACKING_PYTHON:-/usr/bin/python3}" -B "$root/tracking.py" "$@"
