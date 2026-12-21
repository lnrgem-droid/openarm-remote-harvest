#!/usr/bin/env bash
set -euo pipefail
root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
camera_python="${CALIB_CAMERA_PYTHON:-/home/nvidia/miniconda3/envs/lerobot/bin/python}"
exec "$camera_python" -B "$root/collect.py" "$@"
