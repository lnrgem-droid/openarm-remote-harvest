"""Open the Jetson calibration workbench over loopback-only SSH forwarding."""
import json
import socket
import subprocess
import sys
import time
from urllib.error import URLError
from urllib.request import urlopen

URL = "http://127.0.0.1:8765"
SESSION = "/home/nvidia/openarm_calibration/calib_02"
SSH = ["ssh", "-o", "BatchMode=yes", "-o", "ConnectTimeout=5"]
HOST = "openarm-jetson"


def ready():
    try:
        with urlopen(URL + "/api/state", timeout=2) as response:
            return json.load(response).get("session") == SESSION
    except (OSError, URLError, ValueError):
        return False


def main():
    if not ready():
        subprocess.run([*SSH, HOST, """
            set -e
            cd ~/dev/calibration_followup
            if ! ss -lntH 'sport = :8765' | grep -q .; then
                mkdir -p ~/openarm_calibration/calib_02/workbench
                nohup ./run_workbench.sh --session ~/openarm_calibration/calib_02 \
                  >> ~/openarm_calibration/calib_02/workbench/server.log 2>&1 </dev/null &
            fi
        """], check=True)
        with socket.socket() as sock:
            has_listener = sock.connect_ex(("127.0.0.1", 8765)) == 0
        if not has_listener:
            subprocess.run([*SSH, "-o", "ExitOnForwardFailure=yes", "-o", "ServerAliveInterval=15",
                            "-o", "ServerAliveCountMax=3", "-S", "none", "-fNT", "-L",
                            "127.0.0.1:8765:127.0.0.1:8765", HOST], check=True)
        for _ in range(20):
            if ready():
                break
            time.sleep(0.4)
        else:
            raise RuntimeError("本机 8765 端口未返回 calib_02 工作台，请检查 SSH 转发和工作台日志。")
    if "--check-link" not in sys.argv:
        subprocess.run(["xdg-open", URL], check=True)
    print(URL)


if __name__ == "__main__":
    try:
        main()
    except (OSError, RuntimeError, subprocess.CalledProcessError) as exc:
        print(f"工作台连接失败 {exc}", file=sys.stderr)
        if sys.stdin.isatty():
            input("按回车关闭窗口。")
        sys.exit(1)
