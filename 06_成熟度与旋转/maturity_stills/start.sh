#!/usr/bin/env bash
set -u
port=8768
url="http://127.0.0.1:$port/"

open_when_ready() {
    local attempt
    for ((attempt = 0; attempt < 80; attempt++)); do
        if [[ $(curl --noproxy '*' -fs --max-time 1 "${url}ready") == maturity-stills ]]; then
            xdg-open "$url"
            return
        fi
        sleep 0.25
    done
    printf '拍照网页暂未就绪，请查看上方提示。\n' >&2
    return 1
}

show_error() {
    printf '%s\n' "$1" >&2
    if [[ -t 0 ]]; then
        read -r -p '按 Enter 关闭窗口。' _
    fi
}

exec 9>"${XDG_RUNTIME_DIR:-$HOME/.cache}/openarm-maturity-stills.lock" || exit 1
if ! flock -n 9; then
    open_when_ready 9>&-
    exit
fi
if [[ -n $(ss -H -ltn "sport = :$port") ]]; then
    show_error "本机 $port 端口已被占用，请检查已有拍照窗口。"
    exit 1
fi

printf '正在连接 Jetson，拍照网页为 %s\n拍完请等待保存成功，然后在此窗口按 Ctrl+C。\n' "$url"
(sleep 2.5; open_when_ready) 9>&- &
waiter=$!
cleanup_waiter() {
    if jobs -pr | grep -qx "$waiter"; then
        kill "$waiter" 2>/dev/null || true
    fi
    wait "$waiter" 2>/dev/null || true
}
trap cleanup_waiter EXIT
ssh -tt -o BatchMode=yes -o ControlPath=none -o ConnectTimeout=8 \
    -o ExitOnForwardFailure=yes -o ServerAliveInterval=5 -o ServerAliveCountMax=3 \
    -L "127.0.0.1:$port:127.0.0.1:$port" openarm-jetson \
    'cd ~/dev/maturity_stills && exec taskset -c 3-7 nice -n 5 /home/nvidia/miniconda3/envs/lerobot/bin/python -B photos.py'
status=$?
if ((status != 0 && status != 130)); then
    show_error '拍照服务已退出。请检查 Jetson 连接及相机占用情况。'
fi
exit "$status"
