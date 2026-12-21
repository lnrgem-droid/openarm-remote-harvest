#!/usr/bin/env bash
set -u
cd -- "$(dirname -- "$0")" || exit 1

port=8766
url="http://127.0.0.1:$port/"

open_when_ready() {
    local attempt
    for ((attempt = 0; attempt < 100; attempt++)); do
        if curl --noproxy '*' --max-time 5 --fail --silent "$url" > /dev/null; then
            xdg-open "$url"
            return
        fi
        sleep 0.2
    done
    printf '网页还未就绪，请查看此终端的启动信息。\n' >&2
    return 1
}

show_error() {
    printf '%s\n' "$1" >&2
    if [[ -t 0 ]]; then
        read -r -p '按 Enter 关闭窗口。' _
    fi
}

exec 9>"${XDG_RUNTIME_DIR:-$HOME/.cache}/openarm-mushroom-photos.lock" || exit 1
if ! flock -n 9; then
    open_when_ready 9>&-
    exit
fi
if [[ -n $(ss -H -ltn "sport = :$port") ]]; then
    show_error "本机 $port 端口已被占用。关闭占用此端口的程序后重新打开。"
    exit 1
fi

printf '正在连接 Jetson。网页地址为 %s\n请先在网页点「结束并保存」，确认保存后再在此窗口按 Ctrl+C 退出。\n' "$url"
session_dir=$(mktemp -d "${XDG_RUNTIME_DIR:-/tmp}/openarm-photo.XXXXXX") || exit 1
/usr/bin/python3 -B local_web.py "$session_dir/camera.sock" "$port" 9>&- &
web_pid=$!
(sleep 1.5; open_when_ready) 9>&- &
browser_waiter=$!
cleanup() {
    kill "$browser_waiter" "$web_pid" 2>/dev/null || true
    wait "$browser_waiter" "$web_pid" 2>/dev/null || true
    if [[ -S "$session_dir/camera.sock" ]]; then
        unlink "$session_dir/camera.sock"
    fi
    rmdir -- "$session_dir"
}
trap cleanup EXIT

ssh -tt -o BatchMode=yes -o ControlPath=none -o ConnectTimeout=8 \
    -o ExitOnForwardFailure=yes -o ServerAliveInterval=10 -o ServerAliveCountMax=3 \
    -L "$session_dir/camera.sock:127.0.0.1:$port" openarm-jetson \
    'cd ~/dev/mushroom_photos && test -f recording.py && exec taskset -c 3-7 nice -n 5 /home/nvidia/miniconda3/envs/lerobot/bin/python -B photos.py'
status=$?
if ((status != 0 && status != 130)); then
    kill "$browser_waiter" 2>/dev/null || true
    show_error '录像服务已退出。若提示 uvc_open failed，请关闭占用相机的程序后重新打开。其他情况请检查上方的 Jetson 连接或相机提示。'
fi
exit "$status"
