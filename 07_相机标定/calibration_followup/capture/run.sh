#!/usr/bin/env bash
set -euo pipefail
root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
camera_python="${CALIB_CAMERA_PYTHON:-/home/nvidia/miniconda3/envs/lerobot/bin/python}"
# On the site Jetson, CPUs 0-2 serve the bilateral control loop.
runner=()
if [[ -r /proc/device-tree/compatible ]] && grep -aq 'nvidia,p3767-0001' /proc/device-tree/compatible; then
    runner=(taskset --cpu-list "${CALIB_CAPTURE_CPUSET:-3-7}")
fi
exec "${runner[@]}" "$camera_python" -B "$root/collect.py" "$@"
