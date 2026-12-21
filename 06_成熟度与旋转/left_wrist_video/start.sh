#!/usr/bin/env bash
set -euo pipefail

/usr/bin/python3 -B "$(dirname "$0")/wrist_console.py" "$@" || {
    status=$?
    if [[ ${1:-} == --open && -t 0 ]]; then
        read -r -p '按回车关闭窗口。' || true
    fi
    exit "$status"
}
