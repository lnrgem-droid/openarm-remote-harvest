#!/usr/bin/env bash
set -euo pipefail
ROOT_DIR="${OPENARM_RGBD_ROOT:-/home/nvidia/dev/openarm-rgbd-preview}"
RGBD_CPUSET="${RGBD_CPUSET:-3-7}"
# Reserve bandwidth for teleoperation on a 10 Mbps link to the console.
preview_args=()
console_dev=$(ip -o route get "${OPENARM_CONSOLE_IP:-192.0.2.1}" 2>/dev/null | awk '{for (i=1;i<NF;i++) if ($i=="dev") {print $(i+1); exit}}') || console_dev=""
if [[ -n "$console_dev" && $(cat "/sys/class/net/$console_dev/speed" 2>/dev/null) == 10 ]]; then
  preview_args=(--preview-half-size --quality 40)
fi
exec taskset --cpu-list "$RGBD_CPUSET" \
  /home/nvidia/miniconda3/envs/lerobot/bin/python "$ROOT_DIR/scripts/jetson_orbbec_rgbd_service.py" \
  --config "$ROOT_DIR/config/orbbec_rgbd_jetson.yaml" --ipc ipc:///tmp/openarm_rgbd_raw.ipc --preview-port 5556 "${preview_args[@]}"
