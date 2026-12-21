"""Bring up the recorder status endpoint only on a confirmed Jetson start."""
import subprocess

RECORDER_CHECK = r"""
set -e
if ss -H -ltn 'sport = :5557' | grep -q LISTEN; then exit 0; fi
runtime="$HOME/openarm-rgbd-runtime"
mkdir -p "$runtime"
exec 9>"$runtime/startup.lock"
flock -w 15 9
if ss -H -ltn 'sport = :5557' | grep -q LISTEN; then exit 0; fi
if pgrep -f '^/home/nvidia/miniconda3/envs/lerobot/bin/python .*/[j]etson_record_manager.py( |$)' >/dev/null; then
    echo '录制管理进程存在，但 5557 端口未就绪。请查看原采集台。' >&2
    exit 1
fi
nohup bash "$HOME/dev/openarm-rgbd-preview/scripts/start_jetson_record_manager.sh" \
    >>"$runtime/record-manager.log" 2>&1 </dev/null 9>&- &
echo $! >"$runtime/record-manager.pid"
for attempt in {1..40}; do
    if ss -H -ltn 'sport = :5557' | grep -q LISTEN; then exit 0; fi
    sleep 0.25
done
echo '录制管理服务未就绪，请查看 Jetson 的 openarm-rgbd-runtime/record-manager.log。' >&2
exit 1
"""


def ensure_recorder(config, check_cancel):
    if config['profile'] != 'jetson' or config['peer'] != 'openarm-jetson':
        return
    check_cancel()
    result = subprocess.run(
        ["ssh", "-T", "-o", "BatchMode=yes", "-o", "ConnectTimeout=4",
         "-o", "ServerAliveInterval=3", "-o", "ServerAliveCountMax=2", config['peer'], "bash -s"],
        input=RECORDER_CHECK, capture_output=True, text=True, timeout=32)
    check_cancel()
    if result.returncode:
        detail = result.stderr.strip().splitlines()
        raise RuntimeError(detail[-1][:250] if detail else "Jetson 录制管理服务未就绪")
