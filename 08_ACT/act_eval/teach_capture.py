"""Record a manual empty demonstration and summarize its observed motion."""
import datetime
import fcntl
import json
from pathlib import Path
import queue
import shlex
import subprocess
import threading
import tkinter as tk
from tkinter import ttk
import uuid

import numpy as np

from geometry import Chain
from experiment import save
from teach_readonly_ros import MAX_FEEDBACK_AGE_NS, NAMES, TOPIC
from teach_stop import (STILL_GRIP_M, STILL_JOINT_RAD, STILL_SPEED_RAD_S, WINDOW_NS,
                        chains_from_draft, stop_metrics)

HERE = Path(__file__).resolve().parent
RESULTS = HERE / "results" / "teach"
DRAFT = HERE / "验收记录" / "空载配置-待写入草稿-20261206.json"
ARM_AXES = [*range(7), *range(8, 15)]
GRIP_AXES = [7, 15]


def nominal_tcp(positions, draft):
    """Use the draft's installation coordinates and leave unchecked geometry labeled."""
    reference = draft["calculated_references_pending_review"]["urdf_base_and_tool_design_transforms"]
    geometry = draft["device_autoread"]["scene"]
    chain = Chain({**geometry["right"], **reference["right"], **draft["scene"]["right"]})
    points = np.asarray([chain.points(row[8:15])[-1] for row in positions])
    return dict(tcp_min_m=points.min(axis=0).tolist(), tcp_max_m=points.max(axis=0).tolist(),
                tool_m=float(np.max(np.linalg.norm(points - points[0], axis=1))),
                frame=draft["scene"]["frame"], draft_base_xyz_m=chain.base.tolist())


def summarize(rows, draft=None):
    out = dict(topic=TOPIC, channels=list(NAMES), samples=len(rows),
               units=dict(position="关节 rad，夹爪 m", velocity="关节 rad/s，夹爪由开度差分计算",
                          effort="原始驱动反馈，按通道记录"))
    if len(rows) < 2:
        return out | {"note": "有效反馈不足两帧，未计算运动范围。"}

    q = np.asarray([r["position"] for r in rows])
    vel = np.asarray([r["velocity"] for r in rows])
    effort = np.asarray([r["effort"] for r in rows])
    frames = np.asarray([r["drive_sample_ns"] for r in rows], dtype=np.int64)
    arrival = np.asarray([r["received_monotonic_ns"] for r in rows], dtype=np.int64)
    gap = np.diff(frames, axis=0)
    contiguous = np.all((gap > 0) & (gap <= MAX_FEEDBACK_AGE_NS), axis=1)
    max_gap = int(gap.max())
    grippers = q[:, GRIP_AXES] / .044
    out["sampling"] = dict(
        seconds=(int(frames[-1].min()) - int(frames[0].min())) / 1e9,
        max_gap_ms=max_gap / 1e6, intervals_over_100_ms=int((gap.max(axis=1) > MAX_FEEDBACK_AGE_NS).sum()),
        max_feedback_age_ms=float(np.max(arrival[:, None] - frames) / 1e6))
    out["observed"] = dict(
        start_position=q[0].tolist(), end_position=q[-1].tolist(),
        joint_position_min_rad=q[:, ARM_AXES].min(axis=0).tolist(),
        joint_position_max_rad=q[:, ARM_AXES].max(axis=0).tolist(),
        joint_travel_from_start_rad=np.max(np.abs(q[:, ARM_AXES] - q[0, ARM_AXES]), axis=0).tolist(),
        grip_opening_fraction_min=grippers.min(axis=0).tolist(),
        grip_opening_fraction_max=grippers.max(axis=0).tolist(),
        effort_abs_max=np.max(np.abs(effort), axis=0).tolist(),
        effort_abs_p99=np.percentile(np.abs(effort), 99, axis=0).tolist())
    candidates = dict(total_rad=float(np.max(np.abs(q[:, 8:15] - q[0, 8:15]))),
                      speed_rad_s=float(np.max(np.abs(vel[:, 8:15]))))
    if contiguous.any():
        grip_delta = np.abs(np.diff(grippers, axis=0)[contiguous])
        grip_dt = gap[contiguous] / 1e9
        candidates["grip_speed_s"] = float(np.max(grip_delta[:, 1] / grip_dt[:, 1]))
    if draft is not None:
        try:
            out["nominal_tcp_on_unverified_draft"] = nominal_tcp(q, draft)
        except (KeyError, TypeError, ValueError) as exc:
            out["nominal_tcp_unavailable"] = str(exc)
    out["observed_references"] = candidates
    out["interpretation"] = (
        "人工示教的观测值，供核定同名字段。关节速度、夹爪速度和力矩读数是本次观测，"
        "需要现场复核才能作为限值。工作区、净空、停距、急停、防坠和签核应使用对应现场资料。"
        "本工具未对 ACT 动作块做预测，记录间隔不可直接用作 ACT 抖动阈值。")
    return out


def remote_command():
    source = HERE.joinpath("teach_readonly_ros.py").read_text(encoding="utf-8")
    script = ("source /opt/ros/humble/setup.bash && "
              "exec taskset -c 3-7 nice -n 10 env ROS_LOCALHOST_ONLY=1 /usr/bin/python3 -u -c "
              + shlex.quote(source))
    return ["ssh", "-T", "-o", "BatchMode=yes", "-o", "StrictHostKeyChecking=yes",
            "-o", "ConnectTimeout=5", "-o", "ServerAliveInterval=2", "-o",
            "ServerAliveCountMax=2", "openarm-jetson", shlex.join(["bash", "-c", script])]


def update_draft(draft_path, summary_file, result):
    """Save observations in the review section, leaving approved-limit inputs intact."""
    if result["status"] != "saved" or not draft_path.is_file():
        return False
    candidates = dict(result["observed_references"])
    tcp = result.get("nominal_tcp_on_unverified_draft", {})
    for field in ("tool_m", "tcp_min_m", "tcp_max_m"):
        if field in tcp:
            candidates[field] = tcp[field]
    reviewable = [s for s in result["stop_tests"] if s.get("suitable_for_review")]
    stop_reference = max((s["candidate_stop_distance_m"] for s in reviewable), default=None)
    with draft_path.with_name(draft_path.name + ".lock").open("a") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX)
        draft = json.loads(draft_path.read_text(encoding="utf-8"))
        review = draft.setdefault("teaching_capture_review", {})
        review["latest_teaching"] = dict(source=str(summary_file), observed_fields=candidates,
                                         observed_effort_abs_max=result["observed"]["effort_abs_max"])
        if stop_reference is not None:
            previous = review.get("largest_observed_stop")
            if previous is None or stop_reference >= previous["stop_distance_m"]:
                review["largest_observed_stop"] = dict(source=str(summary_file), stop_distance_m=stop_reference)
        save(draft_path, draft)
    return True


class Recorder:
    def __init__(self, folder, events):
        self.folder = folder
        self.events = events
        self.process = None
        self.stopping = threading.Event()

    def stop(self):
        self.stopping.set()
        process = self.process
        if process is not None and process.stdin and not process.stdin.closed:
            try:
                process.stdin.close()
            except OSError:
                pass

    def mark_stop(self):
        process = self.process
        if process is None or self.stopping.is_set():
            return False
        try:
            process.stdin.write("mark\n")
            process.stdin.flush()
        except (OSError, ValueError):
            return False
        return True

    def run(self):
        rows = []
        stops = []
        connection = None
        reason = "连接未完成"
        complete = False
        try:
            self.folder.mkdir(parents=True, exist_ok=False)
            self.process = subprocess.Popen(remote_command(), stdin=subprocess.PIPE,
                                            stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                                            text=True, encoding="utf-8", errors="replace")
            if self.stopping.is_set():
                self.stop()
            with (self.process as p, (self.folder / "frames.jsonl").open("x", encoding="utf-8") as raw,
                  (self.folder / "stop-signals.jsonl").open("x", encoding="utf-8") as signals):
                for line in p.stdout:
                    try:
                        event = json.loads(line)
                    except ValueError:
                        reason = line.strip() or reason
                        continue
                    kind = event.get("type")
                    if kind == "sample":
                        raw.write(line)
                        rows.append(event)
                        if len(rows) == 1 or len(rows) % 25 == 0:
                            self.events.put(("count", len(rows)))
                    elif kind == "connected":
                        connection = event
                        self.events.put(("status", "已连接 Jetson，等待双臂反馈…"))
                    elif kind == "stop_signal":
                        signals.write(line)
                        stops.append(event)
                        self.events.put(("signal", event["source"]))
                    elif kind in ("error", "end"):
                        reason = event["reason"]
                        complete = kind == "end"
                if not complete and p.wait():
                    reason = f"记录连接中断。{reason}"
        except (OSError, ValueError) as exc:
            reason = str(exc)
        finally:
            self.process = None
            if self.folder.is_dir():
                try:
                    draft = json.loads(DRAFT.read_text(encoding="utf-8")) if DRAFT.exists() else None
                    result = summarize(rows, draft)
                    result.update(connection=connection, status="saved" if complete and len(rows) > 1 else "incomplete",
                                  reason=reason)
                    chains = None
                    if stops and draft is not None:
                        try:
                            chains = chains_from_draft(draft)
                        except (KeyError, TypeError, ValueError):
                            pass
                    result["stop_tests"] = stop_metrics(rows, stops, chains)
                    result["standstill_rule"] = dict(window_ms=WINDOW_NS / 1e6, joint_span_rad=STILL_JOINT_RAD,
                                                     velocity_rad_s=STILL_SPEED_RAD_S, grip_span_m=STILL_GRIP_M)
                    result["stop_interpretation"] = (
                        "看门狗停止以相邻状态快照定界。手动标记记录 Jetson 收到标记的时间，"
                        "供参考。停距为名义几何下已采样点位移，尚需现场验收复核。")
                    summary_file = self.folder / "summary.json"
                    save(summary_file, result)
                    if update_draft(DRAFT, summary_file, result):
                        reason += "。已更新空载草稿的示教参考项"
                except (OSError, ValueError) as exc:
                    reason = f"反馈已保存，生成摘要时出错。{exc}"
                    complete = False
            self.events.put(("done", (reason, len(rows), complete)))


class CaptureWindow:
    def __init__(self, root):
        self.root = root
        self.events = queue.Queue()
        self.recorder = None
        self.last_folder = None
        self.close_when_done = False
        self.status = tk.StringVar(value="双臂停稳后点「开始记录」。")
        root.title("ACT 空载动作示教记录")
        frame = ttk.Frame(root, padding=18)
        frame.pack(fill="both", expand=True)
        ttk.Label(frame, text="ACT 空载动作示教记录", font=("", 17, "bold")).pack(anchor="w")
        ttk.Label(frame, text="先移开菌棒。保持原遥操在线，等看到「正在记录」再开始遥操。").pack(anchor="w", pady=10)
        row = ttk.Frame(frame)
        row.pack(fill="x")
        self.start_button = ttk.Button(row, text="开始记录", command=self.start)
        self.mark_button = ttk.Button(row, text="标记停止（只记录）", command=self.mark_stop, state="disabled")
        self.stop_button = ttk.Button(row, text="停止并保存", command=self.stop, state="disabled")
        self.open_button = ttk.Button(row, text="打开结果目录", command=self.open_results, state="disabled")
        for button in (self.start_button, self.mark_button, self.stop_button, self.open_button):
            button.pack(side="left", padx=(0, 9))
        ttk.Label(frame, text="停机试验时，用原系统执行停止。看门狗状态变化会自动记录。",
                  wraplength=510).pack(anchor="w", pady=(8, 0))
        ttk.Label(frame, textvariable=self.status, wraplength=510).pack(anchor="w", pady=(12, 3))
        root.protocol("WM_DELETE_WINDOW", self.close)
        root.after(100, self.poll)

    def start(self):
        now = datetime.datetime.now().strftime("%Y%m%d-%H%M%S")
        self.last_folder = RESULTS / (now + "-" + uuid.uuid4().hex[:8])
        self.recorder = Recorder(self.last_folder, self.events)
        self.start_button.configure(state="disabled")
        self.stop_button.configure(state="normal")
        self.mark_button.configure(state="disabled")
        self.open_button.configure(state="disabled")
        self.status.set("正在连接 Jetson…")
        threading.Thread(target=self.recorder.run, daemon=True).start()

    def stop(self):
        if self.recorder is not None:
            self.recorder.stop()
            self.stop_button.configure(state="disabled")
            self.mark_button.configure(state="disabled")
            self.status.set("正在结束记录并保存…")

    def mark_stop(self):
        if self.recorder is not None and self.recorder.mark_stop():
            self.status.set("已发送记录标记。等双臂停稳后再保存。")

    def open_results(self):
        if self.last_folder and self.last_folder.is_dir():
            subprocess.Popen(["xdg-open", str(self.last_folder)])

    def close(self):
        if self.recorder is None:
            self.root.destroy()
        else:
            self.close_when_done = True
            self.stop()

    def poll(self):
        while True:
            try:
                event, value = self.events.get_nowait()
            except queue.Empty:
                break
            if event == "done":
                reason, count, complete = value
                self.recorder = None
                if self.close_when_done:
                    self.root.destroy()
                    return
                self.status.set(f"{'已保存' if complete and count > 1 else '记录未完成'}，有效反馈 {count} 帧。{reason}")
                self.start_button.configure(state="normal")
                self.stop_button.configure(state="disabled")
                self.mark_button.configure(state="disabled")
                if self.last_folder.is_dir():
                    self.open_button.configure(state="normal")
            elif self.stop_button.instate(["!disabled"]):
                if event == "count":
                    self.mark_button.configure(state="normal")
                    self.status.set(f"正在记录，已收到 {value} 帧。")
                elif event == "signal":
                    self.status.set("已记录停止信号，请等双臂停稳后再保存。")
                else:
                    self.status.set(value)
        self.root.after(100, self.poll)


if __name__ == "__main__":
    window = tk.Tk()
    CaptureWindow(window)
    window.mainloop()
