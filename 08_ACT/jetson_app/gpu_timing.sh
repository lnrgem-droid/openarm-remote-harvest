#!/usr/bin/env bash
# Short, read-only model benchmark at the current Jetson power mode's GPU limit.
set -euo pipefail
[[ ( $# == 2 || ( $# == 3 && $3 == --direct-sensors ) ) && $2 =~ ^[0-9a-f]{64}$ ]]
cd -- "$(dirname -- "$0")"
reader_args=()
if [[ $# == 3 ]]; then
    binary=$(bash sensor_reader/build.sh)
    reader_args=(--direct-reader "$binary")
fi
gpu=/sys/class/devfreq/17000000.gpu
exec 9>"$HOME/openarm-act-eval/gpu-timing.lock"
flock -n 9 || { echo '已有 GPU 加速测试正在运行' >&2; exit 1; }
original=$(cat "$gpu/min_freq")
maximum=$(cat "$gpu/max_freq")
set_frequency() { printf '%s\n' "$1" | sudo -n tee "$gpu/min_freq" >/dev/null; }
restore() {
    set_frequency "$original" && [[ $(cat "$gpu/min_freq") == "$original" ]] || {
        echo 'GPU 最低频率未确认恢复' >&2
        exit 2
    }
}
trap restore EXIT
trap 'exit 1' HUP TERM INT
set_frequency "$maximum"
[[ $(cat "$gpu/min_freq") == "$maximum" ]]
OPENBLAS_NUM_THREADS=1 timeout 120 "$1" profile_live.py "$2" --boost-diagnostic "${reader_args[@]}"
