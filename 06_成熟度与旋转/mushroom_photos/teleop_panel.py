"""Photo station window for the existing OpenArm start and power-down coordinators."""

import fcntl
import os
from pathlib import Path
import queue
import subprocess
import sys
import threading
import tkinter as tk
from tkinter import messagebox, ttk
from types import SimpleNamespace


CONSOLE = Path.home() / "dev/openarm-rgbd-preview/scripts"
sys.path.insert(0, str(CONSOLE))
from mushroom_collection_console import PowerDownClient, TeleopMonitor, TeleopStartClient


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


def prepare_recorder(peer):
    """Reuse or start the recorder status service without opening a capture session."""
    result = subprocess.run(
        ["ssh", "-T", "-o", "BatchMode=yes", "-o", "ConnectTimeout=4",
         "-o", "ServerAliveInterval=3", "-o", "ServerAliveCountMax=2", peer, "bash -s"],
        input=RECORDER_CHECK, capture_output=True, text=True, timeout=32,
    )
    if result.returncode:
        detail = result.stderr.strip().splitlines()
        raise RuntimeError(detail[-1] if detail else "Jetson 录制管理服务未就绪")


class Panel:
    def __init__(self, root):
        self.root = root
        args = SimpleNamespace(jetson_ssh="openarm-jetson", jetson="192.0.2.2",
                               record_port=5557, teleop_profile="jetson")
        self.peer = args.jetson_ssh
        self.monitor = TeleopMonitor(self.peer)
        self.start_client = TeleopStartClient(args)
        self.stop_client = PowerDownClient(args)
        self.preflight_results = queue.Queue()
        self.preparing = False
        self.stop_queued = False

        root.title("OpenArm 主从遥操")
        root.protocol("WM_DELETE_WINDOW", self.close)
        frame = ttk.Frame(root, padding=18)
        frame.pack(fill="both", expand=True)
        self.status = tk.StringVar(value="正在读取遥操状态…")
        self.detail = tk.StringVar(value="开始前请清空四臂运动范围，确认急停可用。")
        ttk.Label(frame, textvariable=self.status, wraplength=480).pack(anchor="w", pady=(0, 8))
        ttk.Label(frame, textvariable=self.detail, wraplength=480).pack(anchor="w", fill="x", pady=(0, 14))
        row = ttk.Frame(frame)
        row.pack(anchor="w")
        self.start_button = ttk.Button(row, text="开始主从遥操…", command=self.start, state="disabled")
        self.start_button.pack(side="left", padx=(0, 10))
        self.stop_button = ttk.Button(row, text="停止遥操并失能…", command=self.stop)
        self.stop_button.pack(side="left")

        self.monitor.start()
        self.poll()

    def start(self):
        if self.busy() or self.monitor.snapshot().get("teleop_ready") is True:
            return
        if not messagebox.askyesno(
            "开始主从遥操",
            "启动会先核验两端 32 个电机，再使能四臂、归位并对齐。"
            "若有可恢复的旧会话，可能需要先停止并失能。\n\n"
            "请确认左右 CAN 接线与原配置一致、夹爪无物、四臂已安置且失能时有支撑，"
            "运动路径无人且无障碍，急停可用并有人监护。"
            "自动归位时请勿手扶机械臂。\n\n确认开始？",
            default="no", parent=self.root,
        ):
            return
        if self.busy() or self.monitor.snapshot().get("teleop_ready") is True:
            return
        self.preparing = True
        self.detail.set("正在检查 Jetson 录制管理服务…")
        threading.Thread(target=self.prepare, daemon=True).start()

    def prepare(self):
        try:
            prepare_recorder(self.peer)
        except (OSError, RuntimeError, subprocess.SubprocessError) as exc:
            self.preflight_results.put(str(exc))
        else:
            self.preflight_results.put(None)

    def stop(self):
        if self.stop_queued or self.stop_client.pending:
            return
        if not messagebox.askyesno(
            "停止遥操并失能",
            "四臂和夹爪将失去驱动力。请先放下夹持物并稳固支撑四臂。"
            "若原采集台正在录制，系统会先处理该条录制。\n\n确认停止并失能？",
            default="no", parent=self.root,
        ):
            return
        self.stop_queued = True
        self.start_client.cancel_for_stop()
        self.detail.set("已请求停止，正在等待启停程序交还控制权…")

    def busy(self):
        return self.preparing or self.start_client.pending or self.stop_queued or self.stop_client.pending

    def poll(self):
        try:
            result = self.preflight_results.get_nowait()
        except queue.Empty:
            pass
        else:
            self.preparing = False
            if not self.stop_queued:
                if result is None:
                    self.detail.set("正在启动遥操，等待归位和状态核验。")
                    self.start_client.start()
                else:
                    self.detail.set("启动预检未通过。 " + result)

        for client in (self.start_client, self.stop_client):
            while True:
                try:
                    event = client.events.get_nowait()
                except queue.Empty:
                    break
                if event["event"] in ("progress", "complete") and not self.stop_queued:
                    detail = event.get("message", "操作结果待确认")
                    for side, device in (event.get("devices") or {}).items():
                        label = "主端双臂" if side == "host" else "从端双臂"
                        verified = device.get("ok") is True and device.get("verified") is True
                        result = "已核验失能" if verified else device.get("error") or "待核验"
                        detail += f"\n{label} · {result}"
                    self.detail.set(detail)
        if self.stop_queued and not self.preparing and not self.start_client.pending:
            self.stop_queued = False
            self.detail.set("正在停止遥操并核验两端失能…")
            self.stop_client.start()

        snapshot = self.monitor.snapshot()
        ready = snapshot.get("teleop_ready") is True
        if self.busy():
            self.status.set("遥操启停处理中")
        elif ready:
            self.status.set("主从遥操就绪")
        else:
            if snapshot.get("connected"):
                reason = snapshot.get("readiness_reason") or snapshot.get("state") or "等待核验"
            else:
                reason = "等待从端状态反馈"
            self.status.set("遥操状态 · " + reason)
        self.start_button.configure(state="disabled" if self.busy() or ready else "normal")
        self.stop_button.configure(state="disabled" if self.stop_queued or self.stop_client.pending else "normal")
        self.root.after(200, self.poll)

    def close(self):
        if self.busy():
            messagebox.showinfo("遥操操作进行中", "请等待启停操作结束后再关闭窗口。", parent=self.root)
            return
        if not messagebox.askyesno(
            "关闭遥操窗口",
            "关闭窗口后，已启动的遥操会继续运行。收工请先用「停止遥操并失能…」。\n\n仅关闭窗口？",
            default="no", parent=self.root,
        ):
            return
        self.monitor.stop.set()
        self.root.destroy()


def main():
    runtime = Path(os.environ.get("XDG_RUNTIME_DIR", Path.home() / ".cache"))
    with (runtime / "openarm-photo-teleop-panel.lock").open("a") as lock:
        try:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            return
        root = tk.Tk()
        Panel(root)
        root.mainloop()


if __name__ == "__main__":
    main()
