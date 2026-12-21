#!/usr/bin/python3
"""Standalone panel for the existing OpenArm start and power-down coordinators."""

import fcntl
import os
from pathlib import Path
import queue
import sys
import tkinter as tk
from tkinter import messagebox, ttk
from types import SimpleNamespace


DEV = Path(__file__).resolve().parent
if not (DEV / "openarm-remote-harvest/scripts").is_dir():
    DEV = Path.home() / "dev"
sys.path.insert(0, str(DEV / "openarm-remote-harvest/scripts"))
from teleop_clients import (PowerDownClient, TeleopStartClient, TeleopStatusClient,
                            ReadOnlyMonitor as TeleopMonitor, arm_teleop_label)
from teleop_lifecycle import stop_verified


def stop_report(event):
    devices = event.get("devices") or {}
    verified = stop_verified(event)
    lines = [event.get("message") or "未收到完整停止结果"]
    if not verified and event.get("ok") is True:
        lines = ["双端停止回执不完整，请保持支撑并重新核验。"]
    for side, label in (("host", "主端双臂"), ("follower", "从端双臂")):
        device = devices.get(side) or {}
        disabled = device.get("ok") is True and device.get("verified") is True
        result = "已核验失能" if disabled else device.get("error") or "失能待核验"
        lines.append(f"{label} · {result}")
    return verified, "\n".join(lines)


class Panel:
    def __init__(self, root):
        self.root = root
        args = SimpleNamespace(jetson_ssh="openarm-jetson", jetson="192.0.2.2",
                               record_port=5557, teleop_profile="jetson")
        self.peer = args.jetson_ssh
        self.monitor = TeleopMonitor(self.peer)
        self.start_client = TeleopStartClient(args)
        self.stop_client = PowerDownClient(args)
        self.status_client = TeleopStatusClient(args)
        self.confirming_start = False
        self.confirming_stop = False
        self.stop_queued = False
        self.acted = False
        self.stopped = False
        self.stop_uncertain = False
        self.stopped_session = None
        self.timeout_shown = None

        root.title("OpenArm 主从遥操启停")
        root.minsize(540, 236)
        root.protocol("WM_DELETE_WINDOW", self.close)
        frame = ttk.Frame(root, padding=18)
        frame.pack(fill="both", expand=True)
        self.status = tk.StringVar(value="正在读取遥操状态…")
        self.detail = tk.StringVar(value="开始前请清空四臂运动范围，确认急停可用。停止前先放下夹持物，支撑好四臂。")
        ttk.Label(frame, textvariable=self.status, font=("Sans", 14, "bold"),
                  wraplength=500).pack(anchor="w", pady=(0, 10))
        ttk.Label(frame, textvariable=self.detail, justify="left", wraplength=500).pack(
            anchor="w", fill="x", expand=True, pady=(0, 14))
        row = ttk.Frame(frame)
        row.pack(fill="x")
        self.start_button = ttk.Button(row, text="启动主从遥操…", command=self.start,
                                       state="disabled", padding=10)
        self.start_button.pack(side="left", padx=(0, 10), expand=True, fill="x")
        self.stop_button = ttk.Button(row, text="停止遥操并失能…", command=self.stop, padding=10)
        self.stop_button.pack(side="left", expand=True, fill="x")
        ttk.Label(frame, text="仅关闭窗口不会停止遥操。", foreground="#805121").pack(
            anchor="w", pady=(12, 0))

        self.monitor.start()
        self.status_client.start()  # --status only, never --confirm
        self.poll()

    def start(self):
        if self.busy() or self.status_client.pending or self.monitor.snapshot().get("teleop_ready") is True:
            return
        self.confirming_start = True
        try:
            confirmed = self.confirm_start()
        finally:
            self.confirming_start = False
        if not confirmed or self.busy() or self.monitor.snapshot().get("teleop_ready") is True:
            return
        self.acted = True
        self.detail.set("正在检查直连网络、录制状态和控制会话…")
        if not self.start_client.start():
            self.detail.set("启动请求未提交，请检查当前状态。")

    def confirm_start(self):
        return messagebox.askyesno(
            "开始主从遥操",
            "启动会先核验两端 32 个电机，再使能四臂、归位至标准自然垂落位置并对齐。"
            "若之前因断网超时，程序将先核实通信恢复，再停止旧会话、失能并重新归位。\n\n"
            "请确认左右 CAN 接线与原配置一致、夹爪无物、四臂已安置且失能时有支撑，"
            "运动路径无人且无障碍，急停可用并有人监护。"
            "自动归位时请勿手扶机械臂。\n\n确认开始？",
            default="no", parent=self.root,
        )

    def stop(self):
        if self.confirming_start or self.confirming_stop or self.stop_queued or self.stop_client.pending:
            return
        self.confirming_stop = True
        try:
            confirmed = messagebox.askyesno(
                "停止遥操并失能",
                "四臂和夹爪将失去驱动力。请先放下夹持物并稳固支撑四臂。"
                "原采集台正在录制的条目将中止并保存。若一端断线，可能只停止可连接的一端，"
                "请查看双端核验结果。\n\n确认停止并失能？",
                default="no", parent=self.root,
            )
        finally:
            self.confirming_stop = False
        if not confirmed:
            return
        self.acted = self.stop_queued = True
        self.stopped = False
        self.stopped_session = self.monitor.snapshot().get("leader_session_id")
        self.start_client.cancel_for_stop()
        self.detail.set("已请求停止，正在等待启停程序交还控制权…")

    def busy(self):
        return self.confirming_start or self.confirming_stop or self.start_client.pending or self.stop_queued or self.stop_client.pending

    def poll(self):
        # Tk confirmation dialogs run a nested event loop.
        if self.confirming_stop:
            self.root.after(200, self.poll)
            return
        while not self.status_client.events.empty():
            result = self.status_client.events.get_nowait()
            if (not self.acted and result["event"] == "complete" and result.get("ok") is True
                    and (result.get("stopped") or result.get("verification_pending"))):
                self.stop_uncertain = result.get("verification_pending") is True
                self.stopped = result.get("stopped") is True and not self.stop_uncertain
                self.stopped_session = result.get("leader_session_id")
                self.detail.set(result["message"])
        for client in (self.start_client, self.stop_client):
            while True:
                try:
                    event = client.events.get_nowait()
                except queue.Empty:
                    break
                if event["event"] in ("progress", "complete") and not self.stop_queued:
                    detail = event.get("message", "操作结果待确认")
                    if client is self.stop_client and event["event"] == "complete":
                        self.stopped, detail = stop_report(event)
                        self.stop_uncertain = not self.stopped
                        self.stopped_session = event.get("leader_session_id") or self.stopped_session
                    elif event["event"] == "complete":
                        self.stopped = False
                        if event.get("ok") is True:
                            self.stop_uncertain = False
                        else:
                            detail += "\n启动未确认，电机可能仍已使能。"
                    self.detail.set(detail)
        if self.stop_queued and not self.start_client.pending:
            self.stop_queued = False
            self.detail.set("正在停止遥操并核验两端失能…")
            if not self.stop_client.start():
                self.detail.set("已有停止操作，请等待核验结果。")

        snapshot = self.monitor.snapshot()
        ready = snapshot.get("teleop_ready") is True
        if ((self.stopped or (self.stop_uncertain and self.stopped_session is not None))
                and ready and snapshot.get("leader_session_id")
                not in (None, self.stopped_session)):
            self.stopped = self.stop_uncertain = False
            self.detail.set("检测到新的主从遥操会话。")
        if self.busy():
            self.status.set("正在停止并核验失能" if self.stop_queued or self.stop_client.pending else "正在启动遥操")
        elif self.stop_uncertain:
            self.status.set("停止结果待核验，请保持支撑")
        elif self.stopped:
            self.status.set("遥操已停止 · 双端失能已核验")
        elif ready:
            if self.timeout_shown is not None:
                self.timeout_shown = None
                self.detail.set("已检测到新的主从遥操会话。")
            self.status.set("  ·  ".join(arm_teleop_label(snapshot, side) for side in ("left", "right")))
        else:
            if (snapshot.get("connected") and snapshot.get("state") == "FAULT"
                    and snapshot.get("fault_bits") == 1
                    and snapshot.get("reason") == "leader action receive timeout"):
                reason = "主臂指令超时，跟随已停止"
                session = snapshot.get("leader_session_id")
                if session and self.timeout_shown != session:
                    self.timeout_shown = session
                    self.detail.set("电机可能仍带电。检查网线和现场条件后，点击「启动主从遥操」确认恢复。"
                                    "程序会核验通信和电机状态，先失能再归位。重新连接不会自动运动。")
            elif snapshot.get("connected") and snapshot.get("state") == "FAULT" and snapshot.get("fault_bits") in (2, 3):
                reason = "从端报告 CAN 故障，请先停止并核验"
            elif snapshot.get("connected"):
                reason = snapshot.get("readiness_reason") or snapshot.get("state") or "等待核验"
            else:
                reason = "等待从端状态反馈"
            self.status.set("遥操状态 · " + reason)
        self.stop_button.configure(text="停止遥操并失能（复核）…" if self.stop_uncertain else "停止遥操并失能…")
        self.start_button.configure(state="disabled" if self.busy() or ready or self.status_client.pending else "normal")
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
            messagebox.showinfo("OpenArm 主从遥操", "已有遥操窗口，请切换到该窗口操作。")
            return
        root = tk.Tk()
        Panel(root)
        root.mainloop()


if __name__ == "__main__":
    main()
