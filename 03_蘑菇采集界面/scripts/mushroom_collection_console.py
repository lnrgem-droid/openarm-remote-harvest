#!/usr/bin/env python3
"""Reliable task-specific OpenArm mushroom RGB-D collection console.

The UI is a client of Jetson's recorder manager. It never opens cameras,
accesses CAN. Explicit posture buttons use the follower control socket via SSH.
Native Tk buttons are used instead of
image-coordinate hit testing, so display scaling cannot make visible controls
unclickable.
"""
from __future__ import annotations

import argparse
import base64
import io
import json
import math
import os
from pathlib import Path
import queue
import subprocess
import sys
import threading
import time
import tkinter as tk
from tkinter import messagebox, ttk
from typing import Any

import zmq
from PIL import Image, ImageDraw, ImageOps, ImageTk

# Same contract as the startup/continuous monitor, not another RUNNING test.
_teleop_root = Path(os.environ.get('OPENARM_TELEOP_ROOT',
    str(Path(__file__).resolve().parents[2] / 'openarm-remote-harvest')))
sys.path.insert(0, str(_teleop_root / 'scripts'))
from teleop_clients import (PowerDownClient, RebootCleanupClient, TeleopStartClient,
                            TeleopStatusClient, arm_teleop_label)
from teleop_lifecycle import stop_verified
try:
    from teleop_readiness import apply_current_report
except ImportError:
    def apply_current_report(value):
        return {**value, 'control_state':value.get('state'), 'state':'HEALTH_UNAVAILABLE',
                'teleop_ready':False, 'readiness_reason':'缺少电机健康检查模块，禁止开始采集'}

sys.path.insert(0, str(Path(__file__).resolve().parent))
from manual_left_alignment import manual_left_alignment


ROLES = ("chest", "left_wrist", "right_wrist")
CAMERA_TITLES = {"chest": "胸部全局相机", "left_wrist": "左腕相机", "right_wrist": "右腕相机"}
TASKS = {
    "left": ("LEFT_PICK_ONE", "左臂｜单朵蘑菇采摘", "#72c94c"),
    "right": ("RIGHT_PULL_LOG", "右臂｜拉出菌棒", "#58a9ef"),
    "right_push": ("RIGHT_PUSH_LOG", "右臂｜推回菌棒", "#51cebf"),
}
BG = "#090d10"; PANEL = "#10161a"; BORDER = "#344047"; TEXT = "#edf1f2"; MUTED = "#9ba8ad"
LANCZOS = getattr(getattr(Image, "Resampling", Image), "LANCZOS")


MASTER_ALIGN_PHASES = {"resetting", "preparing", "moving", "settling", "stopping", "releasing"}

TASK_GROUPS = {"left": "left_pick", "right": "right_pull", "right_push": "right_push"}

def left_static_hold_confirmed(status):
    collection = status.get('collection') or {}
    detail = collection.get('left_master_align_detail') or {}
    return (collection.get('left_static_hold_confirmed') is True
            and collection.get('left_static_hold_phase') == 'held'
            and detail.get('leader_left_mode') == 1 and status.get('connected') is True
            and status.get('teleop_ready') is True
            and all(type(status.get(key)) in (int, float) and math.isfinite(status[key])
                    and 0 <= status[key] < 100 for key in ('action_age_ms', 'feedback_age_ms')))


def left_master_servo_free(status):
    """Only a fresh, side-specific physical ACK can prove servo release."""
    collection = status.get('collection') or {}
    detail = collection.get('left_master_align_detail') or {}
    return (isinstance(detail, dict) and collection.get('left_master_align_supported') is True
            and status.get('connected') is True
            and all(type(status.get(key)) in (int, float) and math.isfinite(status[key])
                    and 0 <= status[key] < 100 for key in ('action_age_ms', 'feedback_age_ms'))
            and detail.get('servo_released') is True
            and type(detail.get('leader_left_mode')) is int and detail['leader_left_mode'] == 0)


def left_master_busy(status):
    """Uncertain starts/stops remain motion until a later physical confirmation."""
    collection = status.get('collection') or {}
    phase = collection.get('left_master_align_phase', 'idle')
    detail = collection.get('left_master_align_detail') or {}
    return bool(status.get('left_master_align_may_be_active') or status.get('left_master_align_stop_requested')
                or collection.get('left_master_align_active') is True or phase in MASTER_ALIGN_PHASES
                or (isinstance(detail, dict) and detail.get('leader_left_mode') in (1, 2)
                    and collection.get('left_static_hold_phase', 'idle') == 'idle')
                or (phase in {'paused', 'failed', 'completed'}
                    and (not isinstance(detail, dict) or detail.get('servo_released') is not True
                         or type(detail.get('leader_left_mode')) is not int or detail['leader_left_mode'] != 0)))


def right_master_servo_free(status):
    """Only a fresh, side-specific physical ACK can prove servo release."""
    collection = status.get('collection') or {}
    detail = collection.get('right_master_align_detail') or {}
    return (isinstance(detail, dict) and collection.get('right_master_align_supported') is True
            and status.get('connected') is True
            and all(type(status.get(key)) in (int, float) and math.isfinite(status[key])
                    and 0 <= status[key] < 100 for key in ('action_age_ms', 'feedback_age_ms'))
            and detail.get('servo_released') is True
            and type(detail.get('leader_right_mode')) is int and detail['leader_right_mode'] == 0)


def right_master_busy(status):
    """Uncertain starts/stops remain motion until a later physical confirmation."""
    collection = status.get('collection') or {}
    phase = collection.get('right_master_align_phase', 'idle')
    detail = collection.get('right_master_align_detail') or {}
    return bool(status.get('right_master_align_may_be_active') or status.get('right_master_align_stop_requested')
                or collection.get('right_master_align_active') is True or phase in MASTER_ALIGN_PHASES
                or (phase != 'idle' and isinstance(detail, dict) and detail.get('leader_right_mode') in (1, 2))
                or (phase in {'paused', 'failed', 'completed'}
                    and (not isinstance(detail, dict) or detail.get('servo_released') is not True
                         or type(detail.get('leader_right_mode')) is not int or detail['leader_right_mode'] != 0)))


def right_servo_release_needed(status):
    collection = status.get('collection') or {}
    detail = collection.get('left_master_align_detail') or {}
    mode = detail.get('leader_right_mode') if isinstance(detail, dict) else None
    return (collection.get('right_mode') == 'HOLD'
            and (collection.get('right_servo_release_required') is True
                 or (type(mode) is int and mode in (1, 2))))


def right_servo_release_reason(status):
    """Gate an explicit HOLD-to-free servo release; ordinary stop is separate."""
    collection = status.get('collection') or {}
    if collection.get('right_pause_release_supported') is not True:
        return '当前控制器尚未加载右主臂伺服解除功能；需重新加载控制器后才能解除。'
    if collection.get('right_servo_release_pending') is True:
        return '正在等待右主臂伺服解除确认；右从臂保持，不会自动恢复跟随。'
    if (status.get('connected') is not True or status.get('teleop_ready') is not True
            or status.get('state') != 'RUNNING' or type(status.get('fault_bits')) is not int
            or status['fault_bits'] != 0):
        return '当前遥操健康状态不可确认，暂不能解除右主臂伺服：' + str(status.get('readiness_reason') or '等待实时健康检查')
    if not all(type(status.get(key)) in (int, float) and math.isfinite(status[key])
               and 0 <= status[key] < 100 for key in ('action_age_ms', 'feedback_age_ms')):
        return '主从状态已过期或缺失，等待实时反馈后才能解除右主臂伺服。'
    if collection.get('right_mode') != 'HOLD':
        return '右臂状态已变化，需确认右从臂保持后再解除主臂伺服。'
    if (collection.get('right_servo_release_required') is not True
            or collection.get('right_servo_release_pending') is not False):
        return '右主臂待解除状态未确认，暂不发送解除命令。'
    detail = collection.get('left_master_align_detail') or {}
    if (not isinstance(detail, dict) or type(detail.get('leader_right_mode')) is not int
            or detail['leader_right_mode'] not in (0, 1, 2)
            or type(detail.get('leader_left_mode')) is not int
            or (detail['leader_left_mode'] != 0 and not left_static_hold_confirmed(status)
                and not (collection.get('left_static_hold_phase') == 'failed'
                         and collection.get('left_static_hold_requested') is True
                         and detail['leader_left_mode'] in (1, 2)))):
        return '左右主臂伺服状态不完整或左主臂仍在伺服，暂不能解除右主臂伺服。'
    if (left_master_busy(status) or collection.get('left_align_active') is not False
            or status.get('left_align_may_be_active') or status.get('left_align_stop_requested')):
        return '请先停止左臂对齐并确认结束，再解除右主臂伺服。'
    if collection.get('recording'):
        return '请先结束并保存本条录制，再解除右主臂伺服。'
    if not isinstance(collection.get('transitioning_arms'), list) or collection['transitioning_arms']:
        return '运动衔接尚未结束或状态不可确认，暂不能解除右主臂伺服。'
    return ''


def right_master_start_reason(status):
    collection = status.get('collection') or {}
    if collection.get('right_master_align_supported') is not True:
        return '控制器尚未加载右主臂自动对齐功能，请先加载修复。'
    if right_master_busy(status):
        return '右主臂正在对齐或伺服释放尚未确认，请先停止右主臂对齐并等待确认。'
    if (collection.get('right_master_align_active') is not False
            or collection.get('right_master_align_phase') not in {'idle', 'paused', 'failed', 'completed'}):
        return '右主臂自动对齐状态不完整，暂不能启动。'
    if (status.get('connected') is not True or status.get('teleop_ready') is not True
            or status.get('state') != 'RUNNING' or type(status.get('fault_bits')) is not int or status['fault_bits'] != 0
            or not all(type(status.get(key)) in (int, float) and math.isfinite(status[key])
                       and 0 <= status[key] < 100 for key in ('action_age_ms', 'feedback_age_ms'))):
        return '遥操健康状态或实时反馈不可确认，暂不能启动右主臂对齐。'
    if collection.get('right_mode') != 'HOLD' or collection.get('left_mode') not in ('FOLLOW', 'HOLD'):
        return '请等待右从臂进入保持并确认左臂模式。'
    if collection['left_mode'] == 'FOLLOW' and collection.get('right_master_align_with_left_follow') is not True:
        return '控制器尚未加载右臂独立接回功能。'
    if collection.get('left_static_hold_phase', 'idle') != 'idle' and not left_static_hold_confirmed(status):
        return '左臂伺服状态尚未确认，请等待切换完成。'
    if (left_master_busy(status) or collection.get('left_align_active') is not False
            or status.get('left_align_may_be_active') or status.get('left_align_stop_requested')
            or not isinstance(collection.get('transitioning_arms'), list) or collection['transitioning_arms']):
        return '其他对齐或跟随衔接尚未结束，请等待确认。'
    if collection.get('recording'):
        return '请先结束并保存本条录制，再自动对齐右主臂。'
    if collection.get('right_servo_release_pending') is True:
        return '正在等待右主臂伺服解除确认。'
    if right_servo_release_needed(status):
        return '右主臂回位伺服尚未解除，请先点击“解除右主臂回位伺服”并确认。'
    detail = collection.get('right_master_align_detail') or {}
    if (not right_master_servo_free(status) or type(detail.get('leader_left_mode')) is not int
            or (detail['leader_left_mode'] != 0 and not left_static_hold_confirmed(status))):
        return '左右主臂伺服尚未确认释放，暂不能开始右主臂对齐。'
    for key in ('leader_axes', 'applied_axes'):
        axes = status.get(key)
        if (not isinstance(axes, (list, tuple)) or len(axes) != 16
                or not all(type(v) in (int, float) and math.isfinite(v) for v in axes[8:])):
            return '右臂关节及夹爪数据不完整，暂不能开始自动对齐。'
    return ''


def right_handoff_gap(status):
    """The controller also checks the held target, gripper, speed and fresh feedback."""
    error = (status.get('collection') or {}).get('right_alignment_error_rad')
    return error if type(error) in (int, float) and math.isfinite(error) and error > .06 else None


def right_return_timeout_message(status):
    c = status.get('collection') or {}
    ticket = c.get('saved_return_timeout') or {}
    if (ticket.get('side') != 'right' or not ticket.get('id') or c.get('right_mode') != 'HOLD'
            or c.get('return_phase') != 'hold' or c.get('right_servo_release_pending')
            or right_master_busy(status)):
        return ''
    detail_at_stop = c.get('return_detail') or {}
    error = detail_at_stop.get('follower_goal_error_rad')
    detail = (f'；超时时从臂关节距保存姿态最大差 {error:.3f} rad（要求 ≤0.060）'
              if type(error) in (int, float) and math.isfinite(error) and error >= 0 else '')
    text = '右臂回初始位超时，已保持' + detail
    leader = detail_at_stop.get('leader_gripper_error_rad')
    follower = detail_at_stop.get('follower_gripper_error_rad')
    if all(type(v) in (int, float) and math.isfinite(v) and v >= 0 for v in (leader, follower)):
        text += f'。主夹爪距指令 {leader:.3f}，从夹爪距保存开度 {follower:.3f} rad'
    if status.get('teleop_ready') is True and status.get('state') == 'RUNNING' and status.get('fault_bits') == 0:
        gap = right_handoff_gap(status)
        if gap is not None:
            text += f'。当前右主臂与保持目标差 {gap:.3f} rad，直接接回要求 ≤0.060。'
            if right_servo_release_needed(status) and not right_servo_release_reason(status):
                text += '安置好右主臂后，可点“解除右主臂回位伺服”；从臂继续保持。'
            return text
        return text + '。如需继续遥操，停稳后点击“从当前位置接回右臂遥操”，按弹窗确认。'
    return text + '。等待遥操状态核验。'


def right_recording_posture_reason(status):
    collection = status.get('collection') or {}
    prefix = '录右臂需要右臂跟随；不要求左臂保持。\n'
    if collection.get('right_servo_release_pending') is True:
        return prefix + '正在等待右主臂伺服解除确认；右从臂保持，不会自动恢复跟随。'
    if right_master_busy(status):
        return prefix + '右主臂自动对齐或伺服释放尚未结束，请等待完成；需中断时点击“停止右主臂对齐”。'
    if collection.get('right_mode') == 'RETURNING':
        return prefix + '右臂正在回位或等待伺服释放，请等待完成。'
    if collection.get('right_mode') == 'FOLLOW':
        return ''
    timeout = right_return_timeout_message(status)
    if timeout:
        return prefix + timeout
    if right_servo_release_needed(status):
        return prefix + (right_servo_release_reason(status) or '请点击右侧“解除右主臂回位伺服”并确认；解除后可自动对齐右主臂。')
    return prefix + (right_master_start_reason(status) or '请点击右侧“主臂自动对齐并恢复右臂跟随”，按弹窗确认；无需手动对齐关节或夹爪。')


def left_master_start_reason(status):
    """Shared button and transport gate; the runtime rechecks before motion."""
    collection = status.get('collection') or {}
    if collection.get('left_static_hold_phase', 'idle') != 'idle':
        return '请先点击“解除左主臂保持”，确认解除后再对齐并恢复跟随。'
    if collection.get('left_master_align_supported') is not True:
        return '运行中的控制器尚未加载左主臂自动对齐功能；需确认现场可四臂归位后重启加载。'
    if right_master_busy(status):
        return "请先停止右主臂对齐并确认释放，再启动左主臂对齐。"
    if left_master_busy(status):
        return '左主臂对齐或伺服释放尚未确认结束，请先停止并等待确认。'
    if collection.get('left_master_align_active') is not False or collection.get('left_master_align_phase') not in {'idle', 'paused', 'failed', 'completed'}:
        return '左主臂对齐状态不完整，暂不能启动。'
    if collection.get('right_servo_release_pending') is True:
        return '正在等待右主臂伺服解除确认；确认后才能启动左主臂对齐。'
    # The manual readout already validates every joint and gripper, freshness,
    # HOLD, recording, transitions and the backend's held-target reference.
    check = manual_left_alignment(status)
    if not check.get('can_adjust'):
        return check['reason']
    detail = collection.get('left_master_align_detail') or {}
    if right_servo_release_needed(status):
        if collection.get('right_pause_release_supported') is not True:
            return '右主臂回位伺服尚未解除，阻止左主臂对齐；当前控制器需重新加载解除功能。'
        return '右主臂回位伺服尚未解除；请先点击“解除右主臂回位伺服”，确认解除后再启动左主臂对齐。'
    if (not left_master_servo_free(status) or type(detail.get('leader_right_mode')) is not int
            or detail['leader_right_mode'] != 0):
        return '等待左右主臂伺服均已解除的实时确认。'
    return ''


def parse_json_output(output: str) -> dict[str, Any]:
    """Parse a JSON object even when ROS writes harmless lines around it."""
    decoder = json.JSONDecoder()
    for index, character in enumerate(output):
        if character != "{":
            continue
        try:
            value, _ = decoder.raw_decode(output[index:])
        except json.JSONDecodeError:
            continue
        if isinstance(value, dict):
            return value
    raise ValueError("no JSON status object in command output")


def decode_jpeg(value: str) -> Image.Image:
    """Decode with Pillow so the UI can use Ubuntu's system Tk/font stack.

    The Conda Python bundled a legacy Tk build which only saw old X bitmap
    fonts.  That produced missing Chinese glyphs even though Noto CJK is
    installed.  Avoiding OpenCV lets this process run with /usr/bin/python3,
    whose Tk has Fontconfig/Noto support.
    """
    with Image.open(io.BytesIO(base64.b64decode(value))) as image:
        return image.convert("RGB").copy()


def recorder_request(endpoint: str, payload: dict[str, Any], timeout_ms: int = 30000) -> dict[str, Any]:
    """Perform one bounded recorder-manager request before the main UI starts."""
    context = zmq.Context(); socket = context.socket(zmq.REQ)
    socket.setsockopt(zmq.LINGER, 0); socket.setsockopt(zmq.SNDTIMEO, 3000)
    socket.setsockopt(zmq.RCVTIMEO, timeout_ms)
    try:
        socket.connect(endpoint); socket.send_json(payload)
        value = socket.recv_json()
        if not isinstance(value, dict):
            raise RuntimeError("Jetson 返回了无效响应")
        return value
    finally:
        socket.close(0); context.term()


def choose_collection_session(root: tk.Tk, endpoint: str) -> bool:
    """Require an explicit batch choice; never silently reuse episode numbers."""
    while True:
        try:
            catalog = recorder_request(endpoint, {"command": "session_catalog"})
            break
        except zmq.Again:
            if not messagebox.askretrycancel("读取批次超时", "未及时收到 Jetson 的批次列表。要重新读取吗？", parent=root):
                return False
        except Exception as exc:
            messagebox.showerror("无法连接录制服务", f"无法读取 Jetson 采集批次：\n{exc}")
            return False
    if not catalog.get("ok"):
        messagebox.showerror("无法读取批次", str(catalog.get("error", "未知错误")))
        return False
    if (catalog.get("phase") == "awaiting_result" and catalog.get("session_id")
            and catalog.get("active_episode")):
        # An interrupted episode already belongs to this batch. Reopen its
        # result controls without creating a batch or advancing its number.
        return True
    if catalog.get("running"):
        messagebox.showerror("已有录制正在运行", "请先完成并封装当前 episode，再重新打开采集界面。")
        return False

    # Use the real Tk window for the chooser.  A child Toplevel owned by a
    # withdrawn root is positioned relative to an invisible WM frame on some
    # GNOME/X11 multi-monitor layouts and can end up entirely off-screen.
    dialog = root; dialog.title("选择 Jetson 采集批次")
    dialog.geometry("900x600"); dialog.minsize(760, 520); dialog.configure(bg=BG)
    dialog.update_idletasks()
    screen_x = max(20, (dialog.winfo_screenwidth() - 900) // 2)
    screen_y = max(20, (dialog.winfo_screenheight() - 600) // 2)
    dialog.geometry(f"900x600+{screen_x}+{screen_y}")
    dialog.deiconify()
    dialog.lift(); dialog.attributes("-topmost", True)
    dialog.after(500, lambda: dialog.attributes("-topmost", False) if dialog.winfo_exists() else None)
    dialog.focus_force()
    selected = {"ok": False}
    finished = tk.BooleanVar(master=root, value=False)
    tk.Label(dialog, text="开始采集前请选择批次", bg=BG, fg=TEXT,
             font=("Noto Sans CJK SC", 18, "bold")).pack(anchor="w", padx=28, pady=(22, 5))
    current = catalog.get("current_session_root")
    current_text = current or "没有可恢复的当前批次"
    tk.Label(dialog, text=f"上次批次：{current_text}", bg=BG, fg="#79cfe8",
             font=("Noto Sans CJK SC", 10), wraplength=830, justify="left").pack(anchor="w", padx=28)

    def perform(payload: dict[str, Any]) -> None:
        try:
            response = recorder_request(endpoint, {"command": "session_start", **payload})
        except Exception as exc:
            messagebox.showerror("操作失败", str(exc), parent=dialog); return
        if not response.get("ok"):
            messagebox.showerror("操作被拒绝", str(response.get("error", "未知错误")), parent=dialog); return
        selected["ok"] = True; finished.set(True)

    tk.Button(dialog, text="继续上次批次（编号接着增加）",
              command=lambda: perform({"mode": "continue"}), bg="#2475a8", fg="white",
              font=("Noto Sans CJK SC", 12, "bold"), relief="flat", pady=9).pack(fill="x", padx=28, pady=(14, 10))

    new_box = tk.LabelFrame(dialog, text="新建批次（左右都从第 1 条开始）", bg=PANEL, fg=TEXT,
                            font=("Noto Sans CJK SC", 11, "bold"), padx=12, pady=10)
    new_box.pack(fill="x", padx=28, pady=5)
    storage_var = tk.StringVar(value=str(catalog.get("default_storage_base") or "/home/nvidia/datasets/openarm_harvest_sessions"))
    tk.Label(new_box, text="Jetson 保存根目录：", bg=PANEL, fg=TEXT,
             font=("Noto Sans CJK SC", 10)).pack(anchor="w")
    tk.Entry(new_box, textvariable=storage_var, font=("Noto Sans Mono CJK SC", 10)).pack(fill="x", pady=5)
    tk.Label(new_box, text=f"保存范围：{catalog.get('allowed_storage_root', '/home/nvidia/datasets')}；旧批次不会覆盖。", bg=PANEL, fg=MUTED,
             font=("Noto Sans CJK SC", 9)).pack(anchor="w")
    tk.Button(new_box, text="在上述目录新建批次", command=lambda: perform({"mode": "new", "storage_base": storage_var.get().strip()}),
              bg="#3d913d", fg="white", font=("Noto Sans CJK SC", 11, "bold"), relief="flat", pady=7).pack(fill="x", pady=(7, 0))

    old_box = tk.LabelFrame(dialog, text="选择已有批次继续", bg=PANEL, fg=TEXT,
                            font=("Noto Sans CJK SC", 11, "bold"), padx=12, pady=10)
    old_box.pack(fill="both", expand=True, padx=28, pady=(8, 12))
    sessions = list(catalog.get("sessions") or [])
    labels = [f"{item['session_id']}　采摘 {item['episode_counts'].get('left_pick', 0)} / "
              f"拉出 {item['episode_counts'].get('right_pull', 0)} / 推回 {item['episode_counts'].get('right_push', 0)} "
              f"（旧任务 {item['episode_counts'].get('left', 0) + item['episode_counts'].get('right', 0)} 条）　{item['session_root']}"
              for item in sessions]
    session_combo = ttk.Combobox(old_box, values=labels, state="readonly", font=("Noto Sans CJK SC", 9))
    session_combo.pack(fill="x", pady=(2, 8))
    if labels: session_combo.current(0)

    def select_existing() -> None:
        index = session_combo.current()
        if index < 0:
            messagebox.showwarning("未选择批次", "请先从列表选择一个已有批次。", parent=dialog); return
        perform({"mode": "select", "session_root": sessions[index]["session_root"]})

    tk.Button(old_box, text="继续所选已有批次", command=select_existing, bg="#6b5ca5", fg="white",
              font=("Noto Sans CJK SC", 11, "bold"), relief="flat", pady=7).pack(fill="x")
    dialog.protocol("WM_DELETE_WINDOW", lambda: finished.set(True))
    root.wait_variable(finished)
    for child in root.winfo_children():
        child.destroy()
    root.withdraw()
    return bool(selected["ok"])


class SessionControl:
    """Single-flight request client; duplicate clicks cannot create duplicate episodes."""

    def __init__(self, jetson: str, port: int) -> None:
        self.endpoint = f"tcp://{jetson}:{port}"
        self._lock = threading.RLock(); self._request_lock = threading.Lock()
        self._value: dict[str, Any] = {"phase": "idle", "running": False}
        self._message = "正在连接 Jetson 本地录制服务…"
        self._pending = False
        self._received_monotonic = time.monotonic()

    def request(self, command: str, **extra: str) -> bool:
        with self._lock:
            if self._pending and command != "status":
                self._message = "上一个操作仍在处理，请勿重复点击。"
                return False
            if command != "status":
                self._pending = True
                # Reflect a stop click immediately.  The recorder process
                # remains alive while it flushes parquet and RGB-D metadata,
                # but no new camera frames belong to the episode after this
                # point.  Do not mislabel that finalization time as recording.
                if command in {"episode_stop", "episode_discard"}:
                    self._value = dict(self._value)
                    self._value["phase"] = "stopping"
                self._message = {
                    "session_start": "正在创建采集会话…",
                    "episode_start": "正在准备…",
                    "episode_stop": "正在停止并封口，请勿重复点击…",
                    "episode_discard": "正在结束本条录制并移入回收站…",
                    "session_close": "正在结束本次采集会话…",
                }.get(command, "正在请求 Jetson…")

        def worker() -> None:
            if command == "status" and not self._request_lock.acquire(blocking=False):
                return
            if command != "status":
                self._request_lock.acquire()
            context = zmq.Context(); socket = context.socket(zmq.REQ)
            socket.setsockopt(zmq.LINGER, 0); socket.setsockopt(zmq.SNDTIMEO, 3000); socket.setsockopt(zmq.RCVTIMEO, 5000)
            try:
                socket.connect(self.endpoint); socket.send_json({"command": command, **extra}); response = socket.recv_json()
                if not isinstance(response, dict):
                    raise ValueError("录制服务返回的状态不是 JSON 对象")
                with self._lock:
                    if command == "status" and self._pending and self._value.get("phase") == "stopping":
                        response["phase"] = "stopping"
                    self._value = response
                    self._received_monotonic = time.monotonic()
                    if not response.get("ok"):
                        self._message = "请求被拒绝：" + str(response.get("error", "未知错误"))
                    elif response.get("phase") == "stopping":
                        self._message = "正在安全封口；机械臂遥操继续运行。"
                    elif response.get("phase") == "starting":
                        self._message = "正在准备，等待：" + "、".join(response.get("waiting_for") or ["录制服务"])
                    elif response.get("phase") == "awaiting_result":
                        episode = response.get("active_episode") or {}
                        reason = response.get("capture_interrupted") or episode.get("capture_interrupted") or "录制已中断"
                        self._message = f"本条已中断，等待保存：{reason}。请选择“成功并保存”或“失败并保存”；中断数据不会标为有效。"
                    elif response.get("running"):
                        episode = response.get("active_episode") or {}
                        self._message = "可以开始动作" if response.get("pairing_version") else "录制服务待更新，请先完成升级"
                    elif response.get("last_discarded"):
                        self._message = f"{response['last_discarded']['episode_id']} 已移入本批次回收站，可以开始下一条。"
                    elif response.get("last_episode"):
                        episode = response["last_episode"]
                        label = {"success":"成功", "failure":"失败", "aborted":"中止"}.get(episode.get("result"), "未标注")
                        quality = episode.get("data_quality", {}).get("message", "无同步检查结果")
                        self._message = f"{episode.get('episode_id')}　任务{label}　｜　{quality}"
                    elif response.get("session_id"):
                        self._message = "采集会话已准备好；请先查看左右臂遥操状态，再开始对应任务。"
                    else:
                        self._message = str(response.get("message", "未在录制"))
            except Exception as exc:
                with self._lock:
                    self._message = f"Jetson 录制服务未连接：{exc}"
            finally:
                with self._lock:
                    if command != "status":
                        self._pending = False
                socket.close(0); context.term(); self._request_lock.release()

        threading.Thread(target=worker, daemon=True, name=f"collection-{command}").start()
        return True

    def snapshot(self) -> tuple[dict[str, Any], str, bool]:
        with self._lock:
            value = dict(self._value)
            elapsed = value.get("recording_elapsed_s")
            if (value.get("phase") == "recording" and type(elapsed) in (int, float)
                    and math.isfinite(elapsed)):
                # Smooth between replies without comparing the two wall clocks.
                # Do not keep counting indefinitely after the connection is lost.
                age = min(1.5, max(0.0, time.monotonic() - self._received_monotonic))
                value["recording_elapsed_s"] = max(0.0, elapsed) + age
            return value, self._message, self._pending

    def abort_synchronously(self, reason: str) -> None:
        """Seal an active episode as aborted without touching teleoperation."""
        context = zmq.Context(); socket = context.socket(zmq.REQ)
        socket.setsockopt(zmq.LINGER, 0); socket.setsockopt(zmq.SNDTIMEO, 2000); socket.setsockopt(zmq.RCVTIMEO, 4000)
        try:
            socket.connect(self.endpoint); socket.send_json({"command": "status"}); state = socket.recv_json()
            if state.get("running"):
                socket.close(0); context.term(); context = zmq.Context(); socket = context.socket(zmq.REQ)
                socket.setsockopt(zmq.LINGER, 0); socket.setsockopt(zmq.SNDTIMEO, 2000); socket.setsockopt(zmq.RCVTIMEO, 4000)
                socket.connect(self.endpoint)
                socket.send_json({"command": "episode_stop", "result": "aborted", "failure_code": reason})
                socket.recv_json()
        except Exception:
            pass
        finally:
            socket.close(0); context.term()

    def close_session_synchronously(self) -> None:
        """Close an idle collection batch before a normal window exit.

        A process crash still leaves the active-session marker in place for
        recovery.  A deliberate window close, however, is a clean end of the
        operator's current batch, so the next launch must start at episode 1
        in a new timestamped session instead of silently continuing an older
        batch.
        """
        context = zmq.Context(); socket = context.socket(zmq.REQ)
        socket.setsockopt(zmq.LINGER, 0); socket.setsockopt(zmq.SNDTIMEO, 2000); socket.setsockopt(zmq.RCVTIMEO, 4000)
        try:
            socket.connect(self.endpoint)
            socket.send_json({"command": "session_close"})
            socket.recv_json()
        except Exception:
            pass
        finally:
            socket.close(0); context.term()


class PreviewReceiver:
    """Receive only the newest preview packet; recording never waits for this thread."""

    def __init__(self, endpoint: str) -> None:
        self.endpoint = endpoint
        self.frames: queue.Queue[tuple[dict[str, Image.Image], dict[str, float]]] = queue.Queue(maxsize=1)
        self.stop = threading.Event(); self.error = "等待三路实时画面…"
        self.last_packet_monotonic = 0.0
        self.thread = threading.Thread(target=self._run, daemon=True, name="rgb-preview")

    def start(self) -> None:
        self.thread.start()

    def _run(self) -> None:
        context = zmq.Context(); socket = context.socket(zmq.SUB)
        socket.setsockopt(zmq.SUBSCRIBE, b""); socket.setsockopt(zmq.CONFLATE, 1); socket.setsockopt(zmq.LINGER, 0)
        socket.connect(self.endpoint); poller = zmq.Poller(); poller.register(socket, zmq.POLLIN)
        last_at = {role: 0.0 for role in ROLES}; smoothed = {role: 0.0 for role in ROLES}
        try:
            while not self.stop.is_set():
                if socket not in dict(poller.poll(timeout=250)):
                    continue
                try:
                    now = time.time(); packet = json.loads(socket.recv_string()); images: dict[str, Image.Image] = {}; metrics: dict[str, float] = {}
                    for role in ROLES:
                        images[role] = decode_jpeg(packet["images"][role])
                        previous = last_at[role]
                        if previous:
                            current = 1.0 / max(now - previous, 1e-3)
                            smoothed[role] = current if smoothed[role] == 0 else 0.85 * smoothed[role] + 0.15 * current
                        last_at[role] = now
                        metrics[role + "_fps"] = smoothed[role]
                        metrics[role + "_age_ms"] = (now - float(packet["timestamps"][role])) * 1000.0
                        if packet.get("camera_status", {}).get(role, {}).get("healthy") is False:
                            # Placeholder packets keep other cameras visible;
                            # their transport rate is not this camera's FPS.
                            last_at[role] = 0.0; smoothed[role] = 0.0
                            metrics[role + "_fps"] = 0.0
                    try:
                        self.frames.get_nowait()
                    except queue.Empty:
                        pass
                    self.frames.put_nowait((images, metrics)); self.error = ""
                    self.last_packet_monotonic = time.monotonic()
                except Exception as exc:
                    # A torn/malformed JPEG must cost at most one preview frame.
                    # The operator controls and subsequent frames remain live.
                    self.error = f"丢弃一帧异常预览：{exc}"
        finally:
            socket.close(0); context.term()

    def latest(self) -> tuple[dict[str, Image.Image], dict[str, float]] | None:
        value = None
        try:
            while True:
                value = self.frames.get_nowait()
        except queue.Empty:
            return value

    def age_s(self) -> float:
        return time.monotonic() - self.last_packet_monotonic if self.last_packet_monotonic else float("inf")


HOME_COMMANDS = {'left_return', 'left_home', 'right_home', 'left_home_stop', 'right_home_stop'}


def standard_home_busy(status):
    return bool(status.get('standard_home_uncertain_side') or
                ((status.get('collection') or {}).get('standard_home') or {}).get('busy'))


def standard_home_start_reason(status, command=None):
    c = status.get('collection') or {}
    if command in {'left_save', 'left_return'}:
        if 'saved_left' not in c:
            return '请重新启动已更新的遥操控制器，以使用左臂初始位。'
        if command == 'left_return' and not c['saved_left']:
            return '请先保存左臂初始位。'
        if command == 'left_save' and c.get('left_mode') != 'FOLLOW':
            return '请先恢复左臂跟随，然后摆好并保存初始位。'
    if c.get('standard_home_supported') is not True:
        return '当前控制器尚未加载标准回位功能，请结束当前遥操后重新启动。'
    if not status.get('teleop_ready'):
        return status.get('readiness_reason') or '遥操尚未就绪。'
    if command == 'left_return' and right_master_busy(status):
        return '右主臂对齐尚未结束，请先点右侧“停止右主臂对齐”，等伺服释放后再让左臂回初始位。'
    if command == 'left_return' and right_servo_release_needed(status):
        return '右主臂回位伺服仍在保持。请点右侧“解除右主臂回位伺服”，确认释放后再让左臂回初始位。'
    if (standard_home_busy(status) or c.get('recording') or c.get('transitioning_arms')
            or c.get('right_mode') == 'RETURNING' or c.get('left_align_active')
            or left_master_busy(status) or right_master_busy(status)
            or c.get('left_static_hold_phase', 'idle') != 'idle'
            or right_servo_release_needed(status)):
        return '请先结束录制、停止其他运动，并解除主臂保持/伺服，再恢复标准启动位置。'
    return ''


class TeleopMonitor:
    """Read the follower watchdog's authoritative state without controlling it."""

    def __init__(self, ssh_host: str) -> None:
        self.ssh_host = ssh_host
        self.stop = threading.Event()
        self._lock = threading.Lock()
        self._value: dict[str, Any] = {"state": "CHECKING", "fault_bits": None, "connected": False}
        self._last_running = 0.0
        self.requests = queue.Queue(maxsize=1)
        self.results = queue.Queue()
        self.pending = False
        self.request_error = ""
        self.standard_home_uncertain_side = None
        self.left_align_may_be_active = False
        self.left_align_stop_requested = False
        self.left_master_align_may_be_active = False
        self.left_master_align_stop_requested = False
        self.right_master_align_may_be_active = False
        self.right_master_align_stop_requested = False
        self.thread = threading.Thread(target=self._run, daemon=True, name="teleop-status-monitor")

    def start(self) -> None:
        self.thread.start()

    def _run(self) -> None:
        status_probe = '''import json,socket,tempfile
with tempfile.TemporaryDirectory(prefix="oa_ui_status_") as temporary:
 with socket.socket(socket.AF_UNIX,socket.SOCK_DGRAM) as client:
  client.bind(temporary+"/reply");client.settimeout(.5)
  client.sendto(b'{"command":"status"}',"/tmp/openarm_remote_runtime.sock")
  reply=client.recv(65536).decode();print(reply)
  if "error" in json.loads(reply):raise SystemExit(2)
'''
        while not self.stop.is_set():
            try:
                command = self.requests.get_nowait()
            except queue.Empty:
                command = "status"
            recovery_payload = command if isinstance(command, dict) else None
            if recovery_payload is not None:
                command = recovery_payload['command']
            try:
                if command == 'right_servo_release':
                    reason = right_servo_release_reason(self.snapshot())
                    if reason:
                        self.request_error = reason
                        self.results.put((command, {'error': reason}))
                        self.pending = not self.requests.empty()
                        continue
                if command == 'right_master_align':
                    # Ignore only this worker's own queued-start uncertainty.
                    current = self.snapshot()
                    current['right_master_align_may_be_active'] = False
                    reason = right_master_start_reason(current)
                    if reason:
                        self.request_error = reason
                        self.right_master_align_may_be_active = self.right_master_align_stop_requested
                        self.results.put((command, {'error': reason}))
                        self.pending = not self.requests.empty()
                        continue
                # The CLI sends the same payload to this runtime socket.
                # Use it for every command so a follower PC does not depend
                # on a Jetson-specific home directory or ROS environment.
                # The runtime retains all motion gates.
                payload = ({'command': 'right_pause', 'release_servo': True}
                           if command == 'right_servo_release' else {'command': command})
                if recovery_payload:
                    payload = recovery_payload
                probe = status_probe.replace('{"command":"status"}', json.dumps(payload, separators=(',', ':')))
                result = subprocess.run(
                    ["ssh", "-o", "BatchMode=yes", "-o", "ConnectTimeout=2", self.ssh_host, "/usr/bin/python3 -"],
                    input=probe,
                    stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True,
                    timeout=3, check=True,
                )
                value = parse_json_output(result.stdout)
                if "error" in value:
                    raise RuntimeError(value["error"])
                value["connected"] = True
                collection = value.get("collection") or {}
                home = collection.get('standard_home') or {}
                if command in HOME_COMMANDS or (command == 'status' and not self.pending):
                    if home.get('busy') is False:
                        self.standard_home_uncertain_side = None
                align_done = (collection.get("left_align_active") is False
                              and collection.get("left_align_phase") in {"completed", "failed", "paused"})
                stop_ack = (command == 'left_align_pause' and collection.get('left_align_active') is False
                            and collection.get('left_mode') == 'HOLD')
                if stop_ack:
                    # An explicit stop ACK may remain idle if the queued
                    # start was cancelled before it reached the controller.
                    align_done = True
                # An older status poll may finish after the operator enqueues
                # start. Its previous terminal phase cannot clear that request.
                can_confirm_end = command in {'left_align_follow', 'left_align_pause'} or (command == 'status' and not self.pending)
                hold_confirmed = (collection.get('left_align_active') is False
                                  and collection.get('left_mode') == 'HOLD'
                                  and (command == 'left_align_pause' or (command == 'status' and not self.pending)))
                if self.left_align_stop_requested and hold_confirmed:
                    self.left_align_stop_requested = False
                    self.left_align_may_be_active = False
                elif not self.left_align_stop_requested and can_confirm_end and align_done and (stop_ack or collection.get("left_align_phase") != "completed" or (
                        collection.get("left_mode") == "FOLLOW" and
                        "left" not in collection.get("transitioning_arms", []))):
                    self.left_align_may_be_active = False
                if not home.get("busy") and left_master_busy(value):
                    self.left_master_align_may_be_active = True
                master_idle = (collection.get('left_master_align_active') is False
                               and left_master_servo_free(value))
                master_phase = collection.get('left_master_align_phase')
                master_status_current = command == 'status' and not self.pending
                master_hold = master_idle and collection.get('left_mode') == 'HOLD'
                if (self.left_master_align_stop_requested and master_hold
                        and master_phase in {'idle', 'paused', 'failed'}
                        and (command == 'left_master_pause' or master_status_current)):
                    self.left_master_align_stop_requested = False
                    self.left_master_align_may_be_active = False
                elif (not self.left_master_align_stop_requested and master_idle
                      and (command in {'left_master_align', 'left_master_pause'} or master_status_current)):
                    completed = (master_phase == 'completed' and collection.get('left_mode') == 'FOLLOW'
                                 and 'left' not in collection.get('transitioning_arms', ['left']))
                    if completed or (master_hold and master_phase in {'paused', 'failed'}):
                        self.left_master_align_may_be_active = False
                if not home.get("busy") and right_master_busy(value):
                    self.right_master_align_may_be_active = True
                master_idle = (collection.get('right_master_align_active') is False
                               and right_master_servo_free(value))
                master_phase = collection.get('right_master_align_phase')
                master_status_current = command == 'status' and not self.pending
                master_hold = master_idle and collection.get('right_mode') == 'HOLD'
                if (self.right_master_align_stop_requested and master_hold
                        and master_phase in {'idle', 'paused', 'failed'}
                        and (command == 'right_master_pause' or master_status_current)):
                    self.right_master_align_stop_requested = False
                    self.right_master_align_may_be_active = False
                elif (not self.right_master_align_stop_requested and master_idle
                      and (command in {'right_master_align', 'right_master_pause'} or master_status_current)):
                    completed = (master_phase == 'completed' and collection.get('right_mode') == 'FOLLOW'
                                 and 'right' not in collection.get('transitioning_arms', ['right']))
                    if completed or (master_hold and master_phase in {'paused', 'failed'}):
                        self.right_master_align_may_be_active = False
                if apply_current_report(value).get('teleop_ready') is True:
                    self._last_running = time.monotonic()
            except Exception as exc:
                detail = str(exc)
                rejected = False
                if isinstance(exc, subprocess.CalledProcessError):
                    try:
                        reply = parse_json_output(exc.stdout)
                        detail = reply.get("error", detail)
                        rejected = bool(reply.get("error"))
                    except ValueError:
                        pass
                if rejected:
                    if command in {"left_home", "right_home", "left_return"}:
                        self.standard_home_uncertain_side = None
                    # A valid rejection (e.g. not aligned) proves connectivity;
                    # it is not a network outage and must not falsify RUNNING.
                    with self._lock:
                        value = {**self._value, "connected": True, "error": detail}
                    if command == "left_align_follow":
                        self.left_align_may_be_active = self.left_align_stop_requested
                    if command == 'left_master_align':
                        self.left_master_align_may_be_active = self.left_master_align_stop_requested
                    if command == 'right_master_align':
                        self.right_master_align_may_be_active = self.right_master_align_stop_requested
                else:
                    # Keep the last collection mode for a manual stop while
                    # marking it unconfirmed; never replay a timed-out motion.
                    with self._lock:
                        value = {**self._value, "state": "DISCONNECTED", "fault_bits": None,
                                 "connected": False, "error": "请求或状态未确认：" + detail}
            if command != "status":
                self.results.put((command, value))
                self.pending = not self.requests.empty()
            value["last_running_age_s"] = (
                time.monotonic() - self._last_running if self._last_running else float("inf")
            )
            with self._lock:
                self._value = value
            self.stop.wait(0.25)

    def request_saved_handoff(self, side, ticket):
        status = self.snapshot()
        current = (status.get('collection') or {}).get('saved_return_timeout')
        if (self.pending or not status.get('teleop_ready') or not ticket.get('id')
                or current != ticket or ticket.get('side') != side
                or (side == 'right' and right_handoff_gap(status) is not None)):
            return False
        try:
            self.requests.put_nowait({'command': 'resume_after_saved_return', 'timeout_id': ticket['id']})
        except queue.Full:
            return False
        self.pending = True
        return True

    def request(self, command):
        self.request_error = ""
        if command == 'left_align_follow':
            self.request_error = "从臂自动对齐入口已关闭，请使用“主臂自动对齐并恢复左臂跟随”。"
            return False
        if command in HOME_COMMANDS:
            snapshot = self.snapshot()
            stopping = command.endswith('_stop')
            if not stopping:
                self.request_error = standard_home_start_reason(snapshot, command)
                if self.request_error or self.pending:
                    self.request_error = self.request_error or '前一个姿态操作尚未确认，请稍候。'
                    return False
            if stopping and self.pending:
                try:
                    queued = self.requests.get_nowait()
                except queue.Empty:
                    queued = None
                if queued is not None and queued != command.removesuffix('_stop') and (command, queued) != ('left_home_stop', 'left_return'):
                    self.requests.put_nowait(queued)
                    self.request_error = '已有姿态或停止请求等待确认。'
                    return False
            try:
                self.requests.put_nowait(command)
            except queue.Full:
                self.request_error = '已有姿态请求等待确认。'
                return False
            self.standard_home_uncertain_side = command.split('_')[0]
            self.pending = True
            return True
        if standard_home_busy(self.snapshot()):
            self.request_error = '请先完成或停止标准回位。'
            return False
        if command not in {"left_hold_release", "left_follow", "left_align_follow", "left_align_pause",
                           "left_master_align", "left_master_pause", "right_master_align", "right_master_pause",
                           "left_save", "right_save", "right_return", "right_pause", "right_servo_release", "right_follow"}:
            self.request_error = "不支持的姿态操作。"
            return False
        snapshot = self.snapshot()
        collection = snapshot.get('collection') or {}
        if collection.get('left_static_hold_phase', 'idle') != 'idle':
            if command not in {'left_hold_release', 'right_pause', 'right_master_pause', 'right_servo_release'} and (
                    command.startswith('left_') or not left_static_hold_confirmed(snapshot)):
                self.request_error = '左主臂保持尚未解除或未确认，请先处理保持状态。'
                return False
        if command == 'right_master_align':
            self.request_error = right_master_start_reason(snapshot)
            if self.request_error:
                return False
        elif command == 'right_master_pause':
            if collection.get('right_master_align_supported') is not True and not right_master_busy(snapshot):
                self.request_error = '当前控制器未确认支持右主臂停止命令。'
                return False
        elif command not in {'left_master_pause', 'left_align_pause', 'right_pause'} and right_master_busy(snapshot):
            self.request_error = '请先停止右主臂对齐并确认伺服解除。'
            return False
        if command == 'right_servo_release':
            self.request_error = right_servo_release_reason(snapshot)
            if self.request_error:
                return False
        if command == 'left_master_align':
            self.request_error = left_master_start_reason(snapshot)
            if self.request_error:
                return False
        elif command == 'left_master_pause':
            # A lost capability/status sample must never remove the stop path
            # for a motion already observed or requested by this process.
            if collection.get('left_master_align_supported') is not True and not left_master_busy(snapshot):
                self.request_error = '当前控制器未确认支持左主臂停止命令。'
                return False
        elif command not in {'left_align_pause', 'right_pause', 'right_master_pause'} and left_master_busy(snapshot):
            self.request_error = '请先停止左主臂对齐并确认主臂伺服解除，再执行其他姿态操作。'
            return False
        if command in {'left_align_follow', 'left_align_pause'} and collection.get('left_align_supported') is not True:
            self.request_error = "当前控制器不支持左臂低速对齐，请先更新控制器；本次未发送运动命令。"
            return False
        if command == 'left_align_follow' and self.left_align_may_be_active:
            self.request_error = "左臂对齐可能仍在进行，请先核实状态或点击“停止从臂对齐”。"
            return False
        # Explicit stop may queue behind one in-flight request. Never queue a
        # second movement request or silently repeat an uncertain command.
        if self.pending:
            if command not in {'left_align_pause', 'left_master_pause', 'right_master_pause'}:
                self.request_error = "前一个姿态操作尚未完成，请等待控制器状态。"
                return False
            try:
                queued = self.requests.get_nowait()
            except queue.Empty:
                queued = None  # The worker is already executing the request.
            cancellable = {'left_master_pause': 'left_master_align', 'right_master_pause': 'right_master_align'}.get(command, 'left_align_follow')
            if queued is not None and queued != cancellable:
                self.requests.put_nowait(queued)
                self.request_error = "已有停止或姿态请求等待确认，请勿重复点击。"
                return False
            # If start was still queued, replace it with one explicit stop;
            # keep uncertainty until the controller acknowledges the stop.
        if command not in {'right_pause','left_align_pause','left_master_pause','right_master_pause'} and not snapshot.get('teleop_ready'):
            self.request_error = "不能执行姿态操作：" + snapshot.get('readiness_reason', '遥操健康检查未通过')
            return False
        try:
            self.requests.put_nowait(command)
        except queue.Full:
            self.request_error = "已有姿态请求等待处理，请勿重复点击。"
            return False
        self.pending = True
        if command in {'left_align_follow', 'left_align_pause'}:
            self.left_align_may_be_active = True
        if command == 'left_align_pause':
            self.left_align_stop_requested = True
        if command in {'right_master_align', 'right_master_pause'}:
            self.right_master_align_may_be_active = True
        if command == 'right_master_pause':
            self.right_master_align_stop_requested = True
        if command in {'left_master_align', 'left_master_pause'}:
            self.left_master_align_may_be_active = True
        if command == 'left_master_pause':
            self.left_master_align_stop_requested = True
        return True

    def snapshot(self) -> dict[str, Any]:
        with self._lock:
            value = dict(self._value)
        value = apply_current_report(value)
        value['standard_home_uncertain_side'] = getattr(self, 'standard_home_uncertain_side', None)
        value['left_align_may_be_active'] = self.left_align_may_be_active
        value['left_align_stop_requested'] = self.left_align_stop_requested
        value['left_master_align_may_be_active'] = self.left_master_align_may_be_active
        value['left_master_align_stop_requested'] = self.left_master_align_stop_requested
        value['right_master_align_may_be_active'] = self.right_master_align_may_be_active
        value['right_master_align_stop_requested'] = self.right_master_align_stop_requested
        value['last_running_age_s'] = time.monotonic()-self._last_running if self._last_running else float('inf')
        return value


class MushroomCollectionApp:
    def __init__(self, root: tk.Tk, args: argparse.Namespace) -> None:
        self.root = root; self.args = args
        self.control = SessionControl(args.jetson, args.record_port)
        self.preview = PreviewReceiver(f"tcp://{args.jetson}:{args.preview_port}")
        self.teleop = TeleopMonitor(args.jetson_ssh)
        self.power_down = PowerDownClient(args)
        self.teleop_start = TeleopStartClient(args)
        self.reboot_cleanup = RebootCleanupClient(args)
        self.reboot_cleanup_active = False
        self.teleop_start_busy = False
        self.teleop_start_confirming = False
        self.teleop_start_failed = False
        self.lifecycle_status = TeleopStatusClient(args)
        self.lifecycle_action_taken = False
        self.stopped_session = None
        self.lifecycle_message = tk.StringVar(value="正在读取遥操状态…")
        self.power_down_busy = False
        self.power_down_queued = False
        self.stop_verification_pending = False
        self.power_down_locked = False
        self.power_down_confirming = False
        self.power_down_message = ""
        self.power_down_succeeded = False
        self.power_down_dialog = None
        self.power_down_detail = tk.StringVar(value="")
        self.last_status = 0.0; self.photos: dict[str, ImageTk.PhotoImage] = {}; self.close_requested = False
        self.closing = False
        self.operator_notice = ""
        self.left_align_notice = ""
        self.left_align_may_be_active = False
        self.left_align_stop_requested = False
        self.left_master_align_notice = ""
        self.left_return_error = None
        self.right_master_align_notice = ""
        self.right_master_align_may_be_active = False
        self.right_master_align_stop_requested = False
        self.left_master_align_may_be_active = False
        self.left_master_align_stop_requested = False
        self.manual_left_dialog = None
        self.manual_left_table = None
        self.manual_left_summary = tk.StringVar(value="")
        self.manual_left_result = ""
        self.manual_left_feedback = tk.StringVar(value="")
        self.manual_left_follow_attempted = False
        self.manual_left_completed = False
        self.operator_notice_until = 0.0
        self.motion_vars = {side: tk.StringVar(value="正在读取姿态控制状态…") for side in ("left", "right")}
        self.motion_buttons = {}

        self.target_confirmed = tk.BooleanVar(value=False)
        self.start_buttons = {}
        self.status_var = tk.StringVar(value="正在连接…"); self.message_var = tk.StringVar(value="正在初始化采集会话…")
        self.camera_metric_vars = {role: tk.StringVar(value="等待实时画面…") for role in ROLES}
        self.count_vars = {key: tk.StringVar() for key in TASKS}
        self.left_subcount = tk.StringVar()
        self.storage_vars = {key: tk.StringVar() for key in TASKS}
        self._build()
        self.root.protocol("WM_DELETE_WINDOW", self.on_window_close)
        self.root.bind("<Escape>", self.on_ignored_key); self.root.bind("q", self.on_ignored_key); self.root.bind("Q", self.on_ignored_key)
        self.preview.start(); self.teleop.start(); self.control.request("status")
        self.lifecycle_status.start()
        self.root.after(50, self.tick)
        if args.automated_smoke_test:
            self.smoke_phase = 0; self.smoke_started = time.monotonic(); self.root.after(500, self.smoke_tick)

    def _build(self) -> None:
        self.root.title("OpenArm 蘑菇采摘 RGB-D 数据采集控制台")
        width = max(1100, self.root.winfo_screenwidth() - 24)
        height = max(680, self.root.winfo_screenheight() - 75)
        compact = width >= 1600 and height >= 900
        self.narrow = width < 1450
        self.root.geometry(f"{width}x{height}"); self.root.minsize(1100, 680); self.root.configure(bg=BG)
        top = tk.Frame(self.root, bg=BG); top.pack(fill="x", padx=10, pady=(3, 0))
        top.grid_columnconfigure(1, weight=1)
        tk.Label(top, text="OpenArm｜蘑菇采集", bg=BG, fg=TEXT,
                 font=("Noto Sans CJK SC", 14, "bold")).grid(row=0, column=0, sticky="w", padx=6, pady=1)
        self.teleop_status_label = tk.Label(top, textvariable=self.status_var, bg=BG, fg="#79d65a",
                                            font=("Noto Sans CJK SC", 10), anchor="center")
        self.teleop_status_label.grid(row=0, column=1, columnspan=5, sticky="ew", padx=6)
        tk.Label(top, textvariable=self.lifecycle_message, bg=BG, fg=TEXT,
                 anchor="w", font=("Noto Sans CJK SC", 10)).grid(
                     row=1, column=0, columnspan=2, sticky="ew", padx=6)
        self.teleop_start_button = tk.Button(top, text="开始主从遥操…", command=self.on_start_teleop,
            bg="#217e49", fg="white", font=("Noto Sans CJK SC", 10, "bold"),
            relief="flat", padx=12)
        self.teleop_start_button.grid(row=1, column=3, sticky="e", padx=6, pady=2)
        self.close_button = tk.Button(top, text="结束采集并退出界面", command=self.on_close_session,
                                      bg="#3b4449", fg="white", activebackground="#56636a",
                                      font=("Noto Sans CJK SC", 10, "bold"), relief="flat", padx=12)
        self.close_button.grid(row=1, column=5, sticky="e", padx=6, pady=2)
        self.power_down_button = tk.Button(top, text="停止遥操并失能…", command=self.on_power_down,
            bg="#933a35", fg="white", activebackground="#b74a42",
            font=("Noto Sans CJK SC", 10, "bold"), relief="flat", padx=12)
        self.power_down_button.grid(row=1, column=4, sticky="e", padx=6, pady=2)
        self.reboot_cleanup_button = None
        self.recovery_help_button = tk.Button(top, text="启动失败自助恢复…",
            command=self.show_teleop_recovery, bg="#3b4449", fg="white",
            font=("Noto Sans CJK SC", 10), relief="flat", padx=12)
        self.recovery_help_button.grid(row=1, column=2, sticky="e", padx=6, pady=2)

        cameras = tk.Frame(self.root, bg=BG)
        for column in range(3): cameras.grid_columnconfigure(column, weight=1, uniform="camera")
        cameras.grid_rowconfigure(0, weight=1)
        for column, role in enumerate(ROLES):
            panel = tk.Frame(cameras, bg=PANEL, highlightbackground=BORDER, highlightthickness=1)
            panel.grid(row=0, column=column, sticky="nsew", padx=3)
            header = tk.Frame(panel, bg=PANEL)
            header.pack(fill="x", padx=8)
            tk.Label(header, text=CAMERA_TITLES[role], bg=PANEL, fg=TEXT,
                     font=("Noto Sans CJK SC", 12, "bold")).pack(side="left")
            tk.Label(header, textvariable=self.camera_metric_vars[role], bg=PANEL, fg="#6fdb59",
                     font=("Noto Sans CJK SC", 10)).pack(side="right")
            # Keep the viewport independent of the previous frame's dimensions.
            viewport = tk.Frame(panel, bg="black")
            viewport.pack(fill="both", expand=True)
            viewport.pack_propagate(False)
            image = tk.Label(viewport, bg="black", text="等待实时画面…", fg=MUTED,
                             bd=0, highlightthickness=0, padx=0, pady=0, font=("Noto Sans CJK SC", 14))
            image.pack(fill="both", expand=True)
            setattr(self, role + "_image", image)

        tasks = tk.Frame(self.root, bg=BG)
        tasks.grid_columnconfigure(0, weight=1, uniform="task"); tasks.grid_columnconfigure(1, weight=1, uniform="task")
        for column, side in enumerate(("left", "right")):
            _, title, color = TASKS[side]
            card = tk.Frame(tasks, bg=PANEL, highlightbackground=color, highlightthickness=2)
            card.grid(row=0, column=column, sticky="nsew", padx=6); tasks.grid_rowconfigure(0, weight=1)
            if side == "right":
                tk.Label(card, text="右臂｜菌棒操作", bg=PANEL, fg=color,
                         font=("Noto Sans CJK SC", 14 if compact else 15, "bold")).pack(anchor="w", padx=16, pady=(6, 0))
            else:
                heading = tk.Frame(card, bg=PANEL); heading.pack(fill="x", padx=16, pady=(6, 0))
                tk.Label(heading, text=title, bg=PANEL, fg=color,
                         font=("Noto Sans CJK SC", 12 if self.narrow else 14, "bold")).pack(side="left")
                tk.Label(heading, textvariable=self.count_vars[side], bg=PANEL, fg=TEXT,
                         font=("Noto Sans CJK SC", 16 if compact else 12, "bold")).pack(side="right")
                details = tk.Frame(card, bg=PANEL); details.pack(fill="x", padx=18)
                tk.Label(details, textvariable=self.left_subcount, bg=PANEL, fg=MUTED,
                         font=("Noto Sans CJK SC", 10)).pack(side="left")
                tk.Label(details, textvariable=self.storage_vars[side], bg=PANEL, fg="#79cfe8",
                         font=("Noto Sans Mono CJK SC", 9)).pack(side="right")
            controls = tk.Frame(card, bg=PANEL); controls.pack(fill="x", padx=12, pady=2 if compact else 3)
            choices = (
                (("left_save", "保存左臂初始位"), ("left_return", "左臂回初始位"),
                 ("left_master_align", "主臂自动对齐并恢复左臂跟随"),
                 ("left_home_stop", "停止左臂回位"), ("left_master_pause", "停止左主臂对齐"),
                 ("left_align_pause", "停止从臂对齐")) if side == "left" else
                (("right_save", "保存右臂初始位"), ("right_return", "右臂回初始位"),
                 ("right_master_align", "主臂自动对齐并恢复右臂跟随"), ("right_pause", "停止右臂回位"),
                 ("right_master_pause", "停止右主臂对齐"), ("right_home_stop", "停止右臂回位"))
            )
            button_columns = 2 if width < 1250 else 3
            for index, (command, label) in enumerate(choices):
                controls.grid_columnconfigure(index % button_columns, weight=1)
                button = tk.Button(controls, text=label, command=lambda name=command: self.on_motion(name),
                    bg="#34434c", fg="white", font=("Noto Sans CJK SC", 10 if self.narrow else 11), pady=3)
                button.grid(row=index // button_columns, column=index % button_columns,
                            sticky="ew", padx=3, pady=1 if compact else 2)
                self.motion_buttons[command] = button
            tk.Label(card, textvariable=self.motion_vars[side], bg=PANEL, fg="#79cfe8",
                     font=("Noto Sans CJK SC", 10), wraplength=min(650, width//2-72)).pack(fill="x", padx=15)
            if side == "left":
                tk.Checkbutton(card, text="左腕目标框内只有一朵明确待采蘑菇", variable=self.target_confirmed,
                               bg=PANEL, fg=TEXT, selectcolor="#263238", activebackground=PANEL,
                               activeforeground=TEXT, font=("Noto Sans CJK SC", 10)).pack(anchor="w", padx=21)
            starts = tk.Frame(card, bg=PANEL)
            starts.pack(side="bottom", fill="x", padx=14, pady=(3, 7))
            for index, key in enumerate(("left",) if side == "left" else ("right", "right_push")):
                starts.grid_columnconfigure(index, weight=1, uniform="start")
                block = tk.Frame(starts, bg=PANEL)
                block.grid(row=0, column=index, sticky="ew", padx=5)
                accent = TASKS[key][2]
                if side == "right":
                    tk.Label(block, textvariable=self.count_vars[key], bg=PANEL, fg=TEXT,
                             font=("Noto Sans CJK SC", 10, "bold")).pack()
                    tk.Label(block, textvariable=self.storage_vars[key], bg=PANEL, fg=MUTED,
                             font=("Noto Sans Mono CJK SC", 9 if compact else 8)).pack(pady=(0, 3))
                button = tk.Button(block, command=lambda task=key: self.on_start(task),
                                   bg=accent, fg="#071009", activebackground=accent, disabledforeground="#243844",
                                   font=("Noto Sans CJK SC", 10 if self.narrow else 12, "bold"),
                                   relief="flat", pady=5, state="disabled")
                button.pack(fill="x")
                self.start_buttons[key] = button
        self.start_left_button = self.start_buttons["left"]
        self.start_right_button = self.start_buttons["right"]
        self.start_right_push_button = self.start_buttons["right_push"]

        footer = tk.Frame(self.root, bg=PANEL, height=86,
                          highlightbackground=BORDER, highlightthickness=1)
        # Reserve both rows of controls before giving the remaining height to video.
        footer.pack(side="bottom", fill="x", padx=10, pady=(0, 5)); footer.pack_propagate(False)
        tasks.pack(side="bottom", fill="x", padx=4, pady=4)
        cameras.pack(fill="both", expand=True, padx=7, pady=(3, 0))
        tk.Label(footer, textvariable=self.message_var, bg=PANEL, fg="#5be1e6",
                 font=("Noto Sans CJK SC", 10)).pack(fill="x", padx=18, pady=(6, 4))
        row = tk.Frame(footer, bg=PANEL); row.pack(fill="both", expand=True, padx=14, pady=(0, 8))
        common = dict(fg="white", relief="flat", font=("Noto Sans CJK SC", 11, "bold"), pady=6)
        self.success_button = tk.Button(row, text="成功并保存", command=lambda: self.on_result("success"), bg="#18883e", **common)
        self.failure_button = tk.Button(row, text="失败并保存", command=lambda: self.on_result("failure"), bg="#a46620", **common)
        self.discard_button = tk.Button(row, text="失败并删除", command=self.on_discard, bg="#c53232", **common)
        for button in (self.success_button, self.failure_button, self.discard_button):
            button.pack(side="left", fill="both", expand=True, padx=6)

    def on_ignored_key(self, _event: tk.Event) -> str:
        self.set_notice("Esc/Q 不会结束采集；请使用“成功并保存”“失败并保存”或“失败并删除”。")
        return "break"

    def set_notice(self, message: str, seconds: float = 5.0) -> None:
        """Keep operator feedback visible instead of losing it on the next 50 ms refresh."""
        self.operator_notice = message
        self.operator_notice_until = time.monotonic() + seconds
        self.message_var.set(message)

    def on_start(self, task_key: str) -> None:
        if standard_home_busy(self.teleop.snapshot()):
            self.set_notice('标准回位尚未结束，请点击对应侧的停止回位按钮并等待确认。')
            return
        side = "left" if task_key == "left" else "right"
        if self.power_down_locked or self.power_down_confirming:
            self.set_notice("遥操操作尚未完成或电机已失能；停止完成后，请点击“开始主从遥操…”恢复使用。")
            return
        state, _, pending = self.control.snapshot()
        if pending:
            self.set_notice("上一个操作仍在处理，请勿重复点击。")
            return
        if getattr(self.teleop, "pending", False):
            self.set_notice("姿态操作尚未确认完成，请稍候。")
            return
        if state.get("running") or state.get("active_episode") or state.get("phase") in {"starting", "stopping", "awaiting_result"}:
            self.set_notice("已有一条 episode 尚未保存，请先完成成功或失败保存。")
            return
        teleop = self.teleop.snapshot()
        if self.master_alignment_busy(teleop) or self.right_master_alignment_busy(teleop):
            self.set_notice("主臂对齐或停止尚未确认结束，不能开始录制。")
            return
        if teleop.get("state") != "RUNNING" or int(teleop.get("fault_bits") or 0) != 0:
            messagebox.showerror(
                "遥操未运行",
                f"当前状态：{teleop.get('state', '未知')}。\n{teleop.get('readiness_reason', '')}\n"
                "本条不会开始录制。请先用桌面一键启动器完成自动归零并进入 RUNNING。",
            )
            return
        if (state.get("camera_health") or {}).get("ok") is not True:
            messagebox.showwarning("当前不能开始录制", "三路相机健康检查未通过，请等待相机就绪后再录制。")
            return
        if state.get("pairing_version") != 1:
            messagebox.showwarning("录制服务待更新", "请重启 Jetson 采集服务后再开始本条示范。")
            return
        if side == "left" and not self.target_confirmed.get():
            messagebox.showwarning("目标未确认", "请确认左腕目标框内只有一朵明确待采蘑菇。")
            return
        collection = teleop.get("collection", {})
        if not self.args.automated_smoke_test:
            reason = None
            if (TASKS[task_key][0] not in state.get("supported_tasks", [])
                    or collection.get("split_log_tasks_supported") is not True):
                reason = "录制端或控制器尚未支持新任务，请更新 Jetson 并重启服务后再采集"
            elif side == "right" and collection.get("independent_log_recording_supported") is not True:
                reason = "取消左臂保持要求的更新尚未加载，请结束遥操后重新启动。"
            elif not collection:
                reason = "控制器尚未更新或状态不可用"
            elif collection.get("right_servo_release_pending") is True:
                reason = "正在等待右主臂伺服解除确认；右从臂保持，不会自动恢复跟随。"
            elif collection.get("right_mode") == "RETURNING":
                reason = "右臂仍在回位"
            elif collection.get("transitioning_arms"):
                reason = "正在平滑恢复跟随，请稍候再开始录制"
            elif collection.get("left_align_active") is True:
                reason = "左从臂仍在低速对齐，请等待恢复跟随后再开始录制"
            elif collection.get(side + "_mode") == "HOLD" and "held_recording_ready" in collection:
                if (collection.get("held_recording_ready") or {}).get(side) is not True:
                    reason = "从臂保持录制需要已保存初始位、姿态稳定且各轴实测偏差 ≤0.10 rad。"
            elif side == "left" and collection.get("left_mode") != "FOLLOW":
                reason = "请先对齐并恢复左臂跟随"
            elif side == "right" and collection.get("right_mode") != "FOLLOW":
                reason = right_recording_posture_reason(teleop)
            if reason:
                messagebox.showwarning("采集姿态未准备好", reason); return
        task = TASKS[task_key][0]
        if self.args.automated_smoke_test:
            task = "TEST_" + task
        if self.control.request("episode_start", task=task, target="ui_smoke_test" if self.args.automated_smoke_test else ""):
            for button in self.start_buttons.values():
                button.configure(state="disabled")
            self.operator_notice_until = 0.0
            self.last_status = 0.0

    def on_motion(self, command):
        if command in {'left_return', 'right_return'}:
            ticket = (self.teleop.snapshot().get('collection') or {}).get('saved_return_timeout') or {}
            side = command.split('_')[0]
            if ticket.get('side') == side:
                label = '左' if side == 'left' else '右'
                if not messagebox.askyesno(f'从当前位置接回{label}臂遥操',
                        '本次未准确到达保存的初始位。确认腕部已停稳、夹爪无物、主臂已安置，'
                        '两端无阻挡且有人监护急停。解除回位伺服后，姿态核验通过会平滑恢复跟随。'
                        '是否从当前位置继续遥操？', default='no'):
                    return
                state, _, pending = self.control.snapshot()
                if (state.get('running') is not False or state.get('active_episode') or pending
                        or self.power_down_locked or self.power_down_confirming
                        or not self.teleop.request_saved_handoff(side, ticket)):
                    self.set_notice('状态已变化，请等待当前操作结束后再接回遥操。')
                else:
                    self.set_notice('已请求从当前位置接回，等待释放和稳定反馈。')
                return
        if command in HOME_COMMANDS:
            stopping = command.endswith('_stop')
            state, _, pending = self.control.snapshot()
            if command == 'left_return':
                if not self.teleop.snapshot().get('collection', {}).get('saved_left'):
                    self.set_notice('请先保存左臂初始位。')
                    return
                if not messagebox.askyesno('左臂回初始位',
                        '左主臂、左从臂及两端夹爪将低速回到保存的位置。请放好所持物体，松开左主臂和夹爪，确认两端路径畅通后继续。'):
                    return
                state, _, pending = self.control.snapshot()
            reason = '' if stopping else standard_home_start_reason(self.teleop.snapshot(), command)
            if not stopping and (state.get('running') or state.get('active_episode') or pending
                    or self.power_down_locked or self.power_down_confirming
                    or self.teleop_start_busy or self.teleop_start_confirming):
                reason = '请先结束并保存本条数据，等待启停操作完成。'
            if reason:
                self.set_notice(reason)
                return
            if self.teleop.request(command):
                if command == 'left_return':
                    self.left_return_error = None
                self.set_notice('已请求停止回位，等待主臂释放确认。' if stopping else
                    '正在恢复左臂初始位。到位并恢复跟随后可开始录制。' if command == 'left_return' else
                    '主从臂七关节低速回零；从臂夹爪保持原开合，主臂夹爪低速对齐它，请勿握住主臂夹爪；对齐并释放伺服后自动恢复遥操。')
            else:
                self.set_notice(self.teleop.request_error or '姿态请求未发送。')
            return
        if standard_home_busy(self.teleop.snapshot()):
            self.set_notice('请先完成回位，或点击对应侧的停止回位按钮。')
            return
        if command == 'right_servo_release':
            self.set_notice('请点击“解除右主臂回位伺服”并确认后再解除。')
            return
        if command == "left_align_follow":
            self.left_align_notice = "从臂自动对齐入口已关闭，请使用“主臂自动对齐并恢复左臂跟随”。"
            self.set_notice(self.left_align_notice)
            return
        if command == 'right_follow':
            self.set_notice('请使用“主臂自动对齐并恢复右臂跟随”，无需手动对齐。')
            return
        if command in {"left_manual_guide", "left_follow"}:
            self.set_notice("手动对齐入口已移除，请使用“主臂自动对齐并恢复左臂跟随”。")
            return
        if command not in self.motion_buttons:
            self.set_notice("不支持的姿态操作。")
            return
        if self.power_down_locked or self.power_down_confirming:
            self.set_notice("遥操启停流程已锁定姿态操作，不会自动恢复运动。")
            return
        teleop = self.teleop.snapshot()
        collection = teleop.get('collection') or {}
        if command == 'left_master_pause' and collection.get('left_static_hold_phase', 'idle') != 'idle':
            if not messagebox.askyesno("解除左主臂保持",
                    "请扶稳左主臂及夹爪，解除后可手动移动。\n左从臂及夹爪继续保持，不会自动恢复跟随。"):
                return
            command = 'left_hold_release'
        state, _, pending = self.control.snapshot()
        if command not in {"right_pause", "left_align_pause", "left_master_pause", "right_master_pause"} and (
                state.get("running") or pending or (command in {'left_master_align', 'right_master_align'} and state.get('active_episode'))):
            self.set_notice("请先结束并保存本条数据，再进行姿态操作。")
            return
        teleop = self.teleop.snapshot()
        collection = teleop.get("collection") or {}
        if command == 'right_pause' and self.right_master_alignment_busy(teleop):
            command = 'right_master_pause'
        release_right_servo = command == 'right_pause' and collection.get('right_mode') != 'RETURNING'
        if command == 'right_pause' and collection.get('right_servo_release_pending') is True:
            self.set_notice('正在等待右主臂伺服解除确认；右从臂保持，不会自动恢复跟随。')
            return
        if release_right_servo:
            reason = right_servo_release_reason(self.master_alignment_snapshot(teleop))
            if state.get('running') or state.get('active_episode') or pending:
                reason = '请先结束并保存本条数据，再解除右主臂伺服。'
            if reason or getattr(self.teleop, 'pending', False):
                self.set_notice(reason or '前一个姿态请求尚未确认，请稍候。')
                return
            if not messagebox.askyesno('解除右主臂回位伺服',
                    '右主臂及其夹爪将退出回位伺服，回到重力补偿状态。\n'
                    '请扶稳右主臂并确认安全；右从臂及夹爪保持当前目标，不会自动恢复跟随。\n'
                    '收到解除确认后，可使用主臂自动对齐按钮；本次不会自动启动对齐。\n'
                    '是否解除右主臂回位伺服？'):
                return
            # The confirmation dialog can process new status/recording events.
            state, _, pending = self.control.snapshot()
            reason = right_servo_release_reason(self.master_alignment_snapshot())
            if state.get('running') or state.get('active_episode') or pending:
                reason = '请先结束并保存本条数据，再解除右主臂伺服。'
            if (reason or getattr(self.teleop, 'pending', False)
                    or self.power_down_locked or self.power_down_confirming):
                self.set_notice(reason or '当前状态已变化，本次未解除右主臂伺服。')
                return
            command = 'right_servo_release'
        if command == 'right_master_align':
            reason = right_master_start_reason(self.right_master_alignment_snapshot(teleop))
            if reason or getattr(self.teleop, 'pending', False):
                self.right_master_align_notice = reason or '前一个姿态请求尚未确认，请稍候。'
                self.set_notice(self.right_master_align_notice)
                return
            if not messagebox.askyesno('右主臂及夹爪将主动运动',
                    '右主臂的 7 个关节和夹爪将主动低速移动，对齐右从臂当前保持目标。\n'
                    '右从臂及其夹爪全程保持原目标不动。请松开右主臂及夹爪，确认主臂路径无障碍。\n'
                    '全部对齐且确认主臂伺服解除后，才自动恢复右臂跟随；不会自动录制。\n'
                    '需要中断时点击“停止右主臂对齐”。是否开始？'):
                return
            # Tk dialogs run a nested event loop; recheck recording and state
            # after confirmation instead of trusting the pre-dialog sample.
            state, _, pending = self.control.snapshot()
            reason = right_master_start_reason(self.right_master_alignment_snapshot())
            if state.get('running') or state.get('active_episode'):
                reason = '请先结束并保存本条数据，再进行主臂自动对齐。'
            if reason or state.get('running') or state.get('active_episode') or pending or self.power_down_locked or self.power_down_confirming:
                self.set_notice(reason or '当前状态已变化，本次未启动主臂对齐。')
                return
        elif command not in {'right_master_pause', 'left_master_pause', 'left_align_pause', 'right_pause'} and self.right_master_alignment_busy(teleop):
            self.set_notice('请先停止右主臂对齐并确认伺服解除。')
            return
        if command == 'left_master_align':
            reason = left_master_start_reason(self.master_alignment_snapshot(teleop))
            if reason or getattr(self.teleop, 'pending', False):
                self.left_master_align_notice = reason or '前一个姿态请求尚未确认，请稍候。'
                self.set_notice(self.left_master_align_notice)
                return
            if not messagebox.askyesno('左主臂及夹爪将主动运动',
                    '左主臂的 7 个关节和夹爪将主动低速移动，对齐左从臂当前保持目标。\n'
                    '左从臂及其夹爪全程保持原目标不动。请松开左主臂及夹爪，确认主臂路径无障碍。\n'
                    '全部对齐且确认主臂伺服解除后，才自动恢复左臂跟随；不会自动录制。\n'
                    '需要中断时点击“停止左主臂对齐”。是否开始？'):
                return
            # Tk dialogs run a nested event loop; recheck recording and state
            # after confirmation instead of trusting the pre-dialog sample.
            state, _, pending = self.control.snapshot()
            reason = left_master_start_reason(self.master_alignment_snapshot())
            if state.get('running') or state.get('active_episode'):
                reason = '请先结束并保存本条数据，再进行主臂自动对齐。'
            if reason or state.get('running') or state.get('active_episode') or pending or self.power_down_locked or self.power_down_confirming:
                self.set_notice(reason or '当前状态已变化，本次未启动主臂对齐。')
                return
        elif command not in {'left_master_pause', 'right_master_pause', 'left_align_pause', 'right_pause'} and self.master_alignment_busy(teleop):
            self.set_notice('请先停止左主臂对齐并确认伺服解除，再进行其他姿态操作。')
            return
        if command == "left_align_pause":
            if collection.get("left_align_supported") is not True:
                self.left_align_notice = "当前控制器不支持左臂低速对齐，请先更新控制器；本次未发送运动命令。"
                self.set_notice(self.left_align_notice)
                return
        if command == "left_save":
            if collection.get("saved_left") and not messagebox.askyesno(
                    "覆盖左臂初始位", "用当前左主臂、左从臂和夹爪的位置替换已保存的左臂初始位？"):
                return
            state, _, pending = self.control.snapshot()
            reason = standard_home_start_reason(self.teleop.snapshot(), command)
            if reason or pending or state.get("running") or state.get("active_episode") or self.power_down_locked:
                self.set_notice(reason or "请等待当前操作结束后再保存初始位。")
                return
        if command == "right_save" and self.teleop.snapshot().get("collection", {}).get("saved"):
            if not messagebox.askyesno("覆盖右臂起始位", "保存当前右主臂、右从臂和两端夹爪，替换原起始位？"):
                return
        if self.teleop.request(command):
            self.set_notice("操作已发送，正在等待控制器确认…")
            if release_right_servo:
                self.set_notice('已请求解除右主臂回位伺服，等待实时确认；右从臂保持，不会自动跟随。')
            if command in {"left_align_follow", "left_align_pause"}:
                self.left_align_may_be_active = True
                if command == "left_align_pause":
                    self.left_align_stop_requested = True
                self.left_align_notice = ("正在请求停止从臂对齐，尚未确认停止。" if command == "left_align_pause"
                                          else "对齐请求已发送，等待控制器确认；尚未恢复跟随。")
            if command in {'left_master_align', 'left_master_pause'}:
                self.left_master_align_may_be_active = True
                if command == 'left_master_pause':
                    self.left_master_align_stop_requested = True
                else:
                    self.manual_left_follow_attempted = self.manual_left_completed = False
                    self.manual_left_result = ''
                self.left_master_align_notice = ('已请求停止主臂对齐，等待左从臂保持及主臂伺服解除确认。'
                    if command == 'left_master_pause' else '主臂对齐请求已发送，状态待确认；尚未恢复跟随。')
                self.set_notice(self.left_master_align_notice)
            if command in {'right_master_align', 'right_master_pause'}:
                self.right_master_align_may_be_active = True
                if command == 'right_master_pause':
                    self.right_master_align_stop_requested = True
                self.right_master_align_notice = ('已请求停止主臂对齐，等待右从臂保持及主臂伺服解除确认。'
                    if command == 'right_master_pause' else '主臂对齐请求已发送，状态待确认；尚未恢复跟随。')
                self.set_notice(self.right_master_align_notice)
        else:
            reason = getattr(self.teleop, "request_error", "")
            if not reason:
                reason = ("前一个姿态操作尚未完成。" if getattr(self.teleop, "pending", False)
                          else "姿态请求未发送：" + self.teleop.snapshot().get("readiness_reason", "请检查控制器状态"))
            self.set_notice(reason)
            if command in {"left_align_follow", "left_align_pause"}:
                self.left_align_notice = reason
            if command in {'left_master_align', 'left_master_pause'}:
                self.left_master_align_notice = reason
            if command in {'right_master_align', 'right_master_pause'}:
                self.right_master_align_notice = reason

    def master_alignment_snapshot(self, teleop=None):
        status = dict(self.teleop.snapshot() if teleop is None else teleop)
        for name in ('left_master_align_may_be_active', 'left_master_align_stop_requested'):
            status[name] = bool(status.get(name, getattr(self, name)))
        return status

    def master_alignment_busy(self, teleop=None):
        return left_master_busy(self.master_alignment_snapshot(teleop))

    def right_master_alignment_snapshot(self, teleop=None):
        status = dict(self.teleop.snapshot() if teleop is None else teleop)
        for name in ('right_master_align_may_be_active', 'right_master_align_stop_requested'):
            status[name] = bool(status.get(name, getattr(self, name)))
        return status

    def right_master_alignment_busy(self, teleop=None):
        return right_master_busy(self.right_master_alignment_snapshot(teleop))

    def open_manual_left_guide(self) -> None:
        """Open a read-only live guide; opening and reaching tolerance do not move anything."""
        if self.manual_left_dialog is not None and self.manual_left_dialog.winfo_exists():
            self.manual_left_dialog.lift()
            self.update_manual_left_guide()
            return
        dialog = tk.Toplevel(self.root)
        self.manual_left_dialog = dialog
        dialog.title("左臂手动对齐指引")
        dialog.geometry("1000x730")
        dialog.minsize(820, 700)
        dialog.configure(bg=BG)
        dialog.protocol("WM_DELETE_WINDOW", self.close_manual_left_guide)
        tk.Label(dialog, text="仅在左从臂已确认保持时，手动调整左主臂及夹爪", bg=BG, fg=TEXT,
                 font=("Noto Sans CJK SC", 16, "bold")).pack(anchor="w", padx=20, pady=(15, 5))
        tk.Label(dialog, text="按角度读数调整左主臂，不要推动左从臂。指引只读；全部达标后也不会自动恢复。\n"
                 "保持目标是点击保持时保存的控制目标；从臂实测可能因负载略有偏差，以保持目标为准。\n"
                 "7 个关节及夹爪的差值均需 ≤0.06 rad（约 3.4°）。\n"
                 "请确认夹持物安全。点击下方恢复按钮后，从臂才会平滑恢复跟随。",
                 bg=BG, fg=MUTED, font=("Noto Sans CJK SC", 11), justify="left").pack(anchor="w", padx=20)
        tk.Label(dialog, textvariable=self.manual_left_summary, bg=BG, fg="#79cfe8",
                 font=("Noto Sans CJK SC", 12, "bold"), justify="left", wraplength=940).pack(fill="x", padx=20, pady=10)
        style = ttk.Style(dialog)
        style.configure("ManualLeft.Treeview", background=PANEL, fieldbackground=PANEL,
                        foreground=TEXT, rowheight=34, font=("Noto Sans CJK SC", 11))
        columns = ("axis", "leader", "target", "delta", "instruction")
        table = ttk.Treeview(dialog, columns=columns, show="headings", height=8, style="ManualLeft.Treeview")
        self.manual_left_table = table
        for key, label, width in (("axis", "关节", 100), ("leader", "当前主臂角度", 140),
                                  ("target", "从臂保持目标", 140), ("delta", "需调整差值", 140),
                                  ("instruction", "手动调整方向", 310)):
            table.heading(key, text=label)
            table.column(key, width=width, stretch=False, anchor="center" if key != "instruction" else "w")
        table.tag_configure("unknown", foreground=MUTED)
        table.tag_configure("aligned", foreground="#79d65a")
        table.tag_configure("adjust", foreground="#ffd078")
        table.pack(fill="both", expand=True, padx=20)
        scrollbar = ttk.Scrollbar(dialog, orient="horizontal", command=table.xview)
        table.configure(xscrollcommand=scrollbar.set)
        scrollbar.pack(fill="x", padx=20)
        tk.Label(dialog, textvariable=self.manual_left_feedback, bg=BG, fg=TEXT,
                 font=("Noto Sans CJK SC", 11), justify="left", wraplength=940).pack(fill="x", padx=20, pady=10)
        footer = tk.Frame(dialog, bg=BG)
        footer.pack(fill="x", padx=20, pady=(0, 15))
        self.manual_left_confirm_button = tk.Button(footer, text="已对齐，恢复左臂跟随", command=self.confirm_manual_left_follow,
            bg="#2475a8", fg="white", font=("Noto Sans CJK SC", 12), padx=15, pady=8)
        self.manual_left_confirm_button.pack(side="right")
        tk.Button(footer, text="关闭指引（不发动作）", command=self.close_manual_left_guide,
                  bg="#34434c", fg="white", font=("Noto Sans CJK SC", 12), padx=15, pady=8).pack(side="left")
        self.update_manual_left_guide()

    def close_manual_left_guide(self) -> None:
        dialog = self.manual_left_dialog
        self.manual_left_dialog = self.manual_left_table = None
        if dialog is not None and dialog.winfo_exists():
            dialog.destroy()

    def manual_left_check(self, teleop=None, recording=None, pending=None):
        teleop = self.teleop.snapshot() if teleop is None else dict(teleop)
        teleop['left_align_may_be_active'] = bool(teleop.get('left_align_may_be_active', self.left_align_may_be_active))
        teleop['left_align_stop_requested'] = bool(teleop.get('left_align_stop_requested', self.left_align_stop_requested))
        check = dict(manual_left_alignment(teleop))
        if recording is None or pending is None:
            recording, _, pending = self.control.snapshot()
        reason = None
        if self.power_down_locked or self.power_down_confirming:
            reason = "遥操启停流程已锁定操作，不能恢复跟随。"
        elif recording.get("running") or pending:
            reason = "请先结束并保存本条数据，再恢复左臂跟随。"
        elif self.master_alignment_busy(teleop):
            reason = '左主臂自动对齐或伺服释放尚未确认结束，请暂停手动调整。'
        elif getattr(self.teleop, "pending", False):
            reason = "前一个姿态请求仍在等待确认，请稍候。"
        if reason:
            check.update(can_resume=False, can_adjust=False, reason=reason)
        return check

    def confirm_manual_left_follow(self) -> None:
        check = self.manual_left_check()
        if not check.get('can_resume'):
            self.manual_left_result = check.get('reason') or "尚未满足手动对齐恢复条件。"
            self.update_manual_left_guide()
            return
        if self.teleop.request('left_follow'):
            self.manual_left_follow_attempted = True
            self.manual_left_completed = False
            self.manual_left_result = "恢复请求已发送，等待控制器确认；尚未确认恢复完成。"
        else:
            self.manual_left_result = getattr(self.teleop, 'request_error', '') or "恢复请求未发送，请检查控制器状态。"
        self.update_manual_left_guide()

    def update_manual_left_guide(self, teleop=None, recording=None, pending=None) -> None:
        teleop = self.teleop.snapshot() if teleop is None else teleop
        collection = teleop.get('collection') or {}
        if self.manual_left_completed and collection.get('left_mode') == 'HOLD':
            self.manual_left_follow_attempted = self.manual_left_completed = False
            self.manual_left_result = ""
        current_ready = (teleop.get('teleop_ready') is True and teleop.get('state') == 'RUNNING'
                         and teleop.get('connected') is not False
                         and all(type(teleop.get(key)) in (int, float) and 0 <= teleop[key] < 100
                                 for key in ('action_age_ms', 'feedback_age_ms')))
        if self.manual_left_completed and (not current_ready or 'left' in collection.get('transitioning_arms', [])):
            self.manual_left_result = "上次已恢复；当前状态不可确认，请暂停操作。"
        elif (self.manual_left_follow_attempted and current_ready
                and collection.get('left_mode') == 'FOLLOW'
                and 'left' not in collection.get('transitioning_arms', [])):
            self.manual_left_result = "左臂已恢复跟随（控制器已确认 FOLLOW，平滑衔接完成）。"
            self.manual_left_completed = True
        dialog = self.manual_left_dialog
        if dialog is None or not dialog.winfo_exists():
            return
        check = self.manual_left_check(teleop, recording, pending)
        usable = check.get('can_adjust') is True
        reason = check.get('reason') or "等待状态"
        worst = check.get('worst_axis')
        error = check.get('max_error_deg')
        completed_now = (self.manual_left_completed and current_ready and collection.get('left_mode') == 'FOLLOW'
                         and 'left' not in collection.get('transitioning_arms', []))
        if completed_now:
            summary = "手动对齐完成，左臂已恢复跟随，可关闭指引。"
        elif not usable:
            summary = "暂停调整，下表仅供参考；等待可确认的保持状态和实时读数。"
        elif check.get('aligned'):
            summary = "全部 8 轴已达到对齐门槛；请保持位置，主动点击恢复按钮。"
        else:
            summary = f"优先调整 ★ {worst}，最大差 {error:.2f}°。" if worst and isinstance(error, (int, float)) else "8 轴数据尚不完整。"
        self.manual_left_summary.set(summary if completed_now else summary + "\n" + reason)
        rows = check.get('rows') or []
        table = self.manual_left_table
        for existing in table.get_children():
            table.delete(existing)
        for row in rows:
            def degrees(value):
                return f"{value:+.2f}°" if isinstance(value, (int, float)) else "—"
            axis = row.get('axis', '—')
            label = '★ ' + axis if usable and axis == worst and not row.get('aligned') else axis
            instruction = ('已恢复跟随，无需继续对齐' if completed_now else
                           row.get('instruction', '等待数据') if usable else '暂停调整，等待状态确认')
            values = (label, degrees(row.get('leader_deg')), degrees(row.get('target_deg')),
                      degrees(row.get('delta_deg')), instruction)
            tag = 'unknown' if not usable else 'aligned' if row.get('aligned') else 'adjust'
            table.insert('', 'end', iid=row['axis'], values=values, tags=(tag,))
        self.manual_left_feedback.set(self.manual_left_result or "尚未发送恢复请求。达标后请主动点击恢复按钮。")
        self.manual_left_confirm_button.configure(state='normal' if check.get('can_resume') else 'disabled')

    def on_result(self, result: str) -> None:
        if self.power_down_busy or self.power_down_confirming:
            return
        state, _, pending = self.control.snapshot()
        if not state.get("running") or pending:
            self.set_notice("当前没有可结束的活动 episode，或封口仍在进行。")
            return
        if result in {"success", "failure"} and state.get("phase") not in {"recording", "awaiting_result"}:
            self.set_notice("本条仍在初始化，尚未进入正式录制；请等待状态显示“可以开始动作”后再标记结果。")
            return
        failure_code = "operator_marked_failure" if result == "failure" else "operator_aborted" if result == "aborted" else ""
        self.control.request("episode_stop", result=result, failure_code=failure_code)

    def on_discard(self) -> None:
        if self.power_down_busy or self.power_down_confirming:
            return
        state, _, pending = self.control.snapshot()
        episode = state.get("active_episode") or {}
        if (pending or not state.get("supports_discard") or not episode.get("episode_id")
                or state.get("phase") not in {"starting", "recording", "awaiting_result"}
                or episode.get("requested_result") not in (None, "discard")):
            self.set_notice("当前没有可删除的条目，或录制器尚未就绪。")
            return
        if not messagebox.askyesno(
                "失败并删除", f"将 {episode['episode_id']} 标记为失败并移到本批次回收站。\n"
                "本条会从正式示范中移除，遥操继续运行。确认删除这条吗？", default="no"):
            return
        self.control.request("episode_discard", session_root=state["session_root"],
                             episode_id=episode["episode_id"], started_unix_s=episode["started_unix_s"])

    def on_close_session(self) -> None:
        if not self.power_down_succeeded and standard_home_busy(self.teleop.snapshot()):
            self.set_notice('标准回位尚未结束，请点击对应侧的停止回位按钮并等待确认。')
            return
        if self.teleop_start_busy or self.teleop_start_confirming:
            self.set_notice("正在启动遥操，请等待结果后退出。")
            return
        if self.power_down_busy or self.power_down_confirming:
            self.set_notice("正在停止遥操并失能，请等待结果后关闭。")
            return
        teleop = self.teleop.snapshot()
        if not self.power_down_succeeded and self.right_master_alignment_busy(teleop):
            self.on_motion('right_master_pause')
            self.set_notice('正在停止右主臂对齐，确认伺服解除且右从臂保持后，再次关闭。')
            return
        if not self.power_down_succeeded and self.master_alignment_busy(teleop):
            self.on_motion('left_master_pause')
            self.set_notice('正在请求停止主臂对齐；需确认左从臂保持、左主臂伺服解除后，再次结束会话。')
            return
        left_align_uncertain = bool(teleop.get("left_align_may_be_active", self.left_align_may_be_active))
        if not self.power_down_succeeded and ((teleop.get("collection") or {}).get("left_align_active") is True or left_align_uncertain):
            self.on_motion("left_align_pause")
            self.set_notice("正在请求停止从臂对齐，请等待控制器确认保持后再次结束会话。")
            return
        if not self.power_down_succeeded and self.teleop.snapshot().get("collection", {}).get("right_mode") == "RETURNING":
            self.on_motion("right_pause")
            self.set_notice("正在停止右臂回位，确认保持后再结束会话。")
            return
        state, _, pending = self.control.snapshot()
        if state.get("running"):
            messagebox.showwarning("本条尚未保存", "请先使用成功、失败或安全结束按钮封口当前 episode。")
            return
        if pending:
            self.set_notice("请等待当前操作完成。")
            return
        if not self.args.automated_smoke_test and not messagebox.askyesno(
                "结束本次采集会话", "结束会话只关闭采集界面，不会停止机械臂遥操。是否继续？"):
            return
        self.close_requested = self.control.request("session_close")

    def on_window_close(self) -> None:
        if not self.power_down_succeeded and standard_home_busy(self.teleop.snapshot()):
            self.set_notice('标准回位尚未结束，请点击对应侧的停止回位按钮并等待确认。')
            return
        if self.teleop_start_busy or self.teleop_start_confirming:
            self.set_notice("正在启动遥操，请等待结果后退出。")
            return
        if self.power_down_busy or self.power_down_confirming:
            self.set_notice("正在停止遥操并失能，请等待结果后关闭。")
            return
        teleop = self.teleop.snapshot()
        if not self.power_down_succeeded and self.right_master_alignment_busy(teleop):
            self.on_motion('right_master_pause')
            self.set_notice('正在停止右主臂对齐，确认伺服解除且右从臂保持后，再次关闭。')
            return
        if not self.power_down_succeeded and self.master_alignment_busy(teleop):
            self.on_motion('left_master_pause')
            self.set_notice('正在请求停止主臂对齐；需确认左从臂保持、左主臂伺服解除后，再次关闭窗口。')
            return
        left_align_uncertain = bool(teleop.get("left_align_may_be_active", self.left_align_may_be_active))
        if not self.power_down_succeeded and ((teleop.get("collection") or {}).get("left_align_active") is True or left_align_uncertain):
            self.on_motion("left_align_pause")
            self.set_notice("正在请求停止从臂对齐，请等待控制器确认保持后再次关闭窗口。")
            return
        if not self.power_down_succeeded and self.teleop.snapshot().get("collection", {}).get("right_mode") == "RETURNING":
            self.on_motion("right_pause")
            self.set_notice("正在停止右臂回位，确认保持后再关闭窗口。")
            return
        state, _, _ = self.control.snapshot()
        if (not self.power_down_succeeded and not state.get("running")
                and not self.args.automated_smoke_test and not messagebox.askyesno(
                    "退出采集界面", "关闭窗口不会停止遥操，机械臂可能仍会跟随。\n"
                    "收工请先取消，点击“停止遥操并失能…”。\n是否仅关闭界面？")):
            return
        if state.get("running"):
            if not messagebox.askyesno("本条尚未保存", "关闭窗口会把当前条标记为中止并封口，遥操继续运行。是否关闭？"):
                return
            self.control.abort_synchronously("collection_window_closed")
        else:
            # Closing an idle window is an intentional end of this collection
            # batch.  Unexpected process termination never reaches this code,
            # so crash recovery remains intact.
            self.control.close_session_synchronously()
        self.preview.stop.set(); self.teleop.stop.set(); self.root.destroy()

    def confirm_power_down(self):
        dialog = tk.Toplevel(self.root)
        dialog.title("确认停止遥操并失能")
        dialog.transient(self.root); dialog.resizable(False, False)
        dialog.configure(bg=PANEL)
        confirmed = {"value": False}
        text = ("主从四臂及夹爪将失去驱动力。\n请先放下夹持物、安置并支撑好四臂。\n\n"
                "正在录制的本条将中止并保存；已在封装的条目保留原结果。\n"
                "录制服务在线时先保存数据。连接中断时会先停止可连接的一端，并标明保存结果待核验。\n"
                "硬件电源可以保持开启。一端缺少反馈时，恢复供电或通信后再点停止复核。")
        tk.Label(dialog, text=text, justify="left", bg=PANEL, fg=TEXT,
                 font=("Noto Sans CJK SC", 12), padx=24, pady=20).pack()
        buttons = tk.Frame(dialog, bg=PANEL); buttons.pack(fill="x", padx=20, pady=(0, 18))
        def accept():
            confirmed["value"] = True
            dialog.destroy()
        cancel = tk.Button(buttons, text="取消", command=dialog.destroy, width=14)
        cancel.pack(side="left", padx=8)
        tk.Button(buttons, text="确认停止并失能", command=accept, width=18,
                  bg="#933a35", fg="white").pack(side="right", padx=8)
        dialog.bind("<Escape>", lambda _event: dialog.destroy())
        dialog.protocol("WM_DELETE_WINDOW", dialog.destroy)
        dialog.grab_set(); cancel.focus_set()
        self.root.wait_window(dialog)
        return confirmed["value"]

    def on_power_down(self):
        if self.reboot_cleanup_active or self.teleop_start_confirming:
            self.set_notice("请先完成当前确认或断电清理。")
            return
        if (self.power_down_busy or self.power_down_confirming
                or self.power_down.pending or self.close_requested):
            return
        self.power_down_confirming = True
        try:
            confirmed = self.confirm_power_down()
        finally:
            self.power_down_confirming = False
        if not confirmed:
            return
        self.power_down_busy = True
        self.power_down_succeeded = False
        self.lifecycle_action_taken = True
        self.power_down_locked = True
        self.power_down_message = "正在确认录制状态…"
        self.power_down_detail.set("保存数据 → 停止跟随 → 主从电机失能 → 核验结果\n" + self.power_down_message)
        if self.power_down_dialog is None or not self.power_down_dialog.winfo_exists():
            self.power_down_dialog = tk.Toplevel(self.root)
            self.power_down_dialog.title("停止遥操并失能进度")
            self.power_down_dialog.transient(self.root)
            self.power_down_dialog.configure(bg=PANEL)
            tk.Label(self.power_down_dialog, textvariable=self.power_down_detail,
                     bg=PANEL, fg=TEXT, font=("Noto Sans CJK SC", 12), justify="left",
                     wraplength=650, padx=24, pady=24).pack()
            tk.Button(self.power_down_dialog, text="关闭此提示", command=self.close_power_down_dialog).pack(pady=(0, 16))
            self.power_down_dialog.protocol("WM_DELETE_WINDOW", self.close_power_down_dialog)
        self.power_down_dialog.lift()
        self.power_down_queued = True
        self.teleop_start.cancel_for_stop()
        self.dispatch_queued_stop()

    def dispatch_queued_stop(self):
        if not self.power_down_queued:
            return
        if self.teleop_start_busy or self.teleop_start.pending:
            self.power_down_message = "已请求取消启动。正在等待启动程序交还控制权，随后执行双端停止。"
            self.power_down_detail.set(self.power_down_message)
            return
        _, _, pending = self.control.snapshot()
        if pending or getattr(self.teleop, "pending", False):
            self.power_down_message = "已接收停止请求，等上一条采集或遥操请求结束后立即执行。"
            self.power_down_detail.set(self.power_down_message)
            return
        self.power_down_queued = False
        if not self.power_down.start():
            self.power_down_busy = False
            self.power_down_message = "已有停止并失能操作正在执行，请等待结果。"

    def close_power_down_dialog(self):
        if not self.power_down_busy and self.power_down_dialog is not None:
            self.power_down_dialog.destroy()
            self.power_down_dialog = None

    def poll_power_down(self):
        self.dispatch_queued_stop()
        try:
            while True:
                event = self.power_down.events.get_nowait()
                if event["event"] == "device_result":
                    continue  # The final result below includes both endpoints.
                self.power_down_message = event.get("message", "停止并失能结果未知")
                detail = self.power_down_message
                if event["event"] == "complete":
                    self.power_down_busy = False
                    self.power_down_succeeded = stop_verified(event)
                    if event.get("ok") is True and not self.power_down_succeeded:
                        event = dict(event, message="双端失能回执不完整，请保持支撑并重新核验。")
                        self.power_down_message = detail = event["message"]
                    self.stop_verification_pending = event.get("verification_pending") is True
                    if event.get("independent_stop"):
                        self.stopped_session = event.get("leader_session_id")
                    elif self.power_down_succeeded:
                        try:
                            self.stopped_session = json.loads((Path.home() /
                                ".local/state/openarm/last-power-down.json").read_text())["leader_session_id"]
                        except (OSError, ValueError, KeyError):
                            self.stopped_session = None
                    for side, label in (("host", "主端双臂"), ("follower", "从端双臂")):
                        report = event.get("devices", {}).get(side, {})
                        text = "已确认失能" if report.get("ok") and report.get("verified") else report.get("error") or "未确认失能"
                        if report.get("control_stopped"):
                            text = "控制已退出，" + text
                        detail += f"\n{label}：{text}"
                    if not self.power_down_succeeded and not self.stop_verification_pending:
                        detail += "\n不会自动使能或归位。处理问题后可再次点击“停止遥操并失能…”重试。"
                    endpoints = event.get("devices", {})
                    disable_verified = all(
                        endpoints.get(side, {}).get("ok") is True and
                        endpoints.get(side, {}).get("verified") is True
                        for side in ("host", "follower"))
                    self.lifecycle_message.set(
                        event["message"] if event.get("independent_stop") else
                        "遥操已停止 · 32/32 电机已确认失能" if self.power_down_succeeded else
                        "32/32 电机失能已核验 · 停止流程待完成，请重试停止" if disable_verified else
                        "停止未完成 · " + event.get("message", "失能未完全确认，请查看详情"))
                self.power_down_detail.set("保存数据 → 停止跟随 → 主从电机失能 → 核验结果\n" + detail)
        except queue.Empty:
            pass

    def show_teleop_recovery(self):
        """Explain recovery without issuing any robot or recorder commands."""
        existing = getattr(self, "recovery_help_dialog", None)
        if existing is not None and existing.winfo_exists():
            existing.lift()
            return
        dialog = tk.Toplevel(self.root)
        self.recovery_help_dialog = dialog
        dialog.title("启动失败自助恢复")
        dialog.transient(self.root)
        dialog.configure(bg=PANEL)
        dialog.geometry("760x580")
        dialog.minsize(620, 480)
        tk.Label(dialog, text="先查看原因，再恢复遥操", bg=PANEL, fg=TEXT,
                 font=("Noto Sans CJK SC", 16, "bold")).pack(anchor="w", padx=20, pady=(16, 8))
        reason = tk.Label(dialog, textvariable=self.lifecycle_message, bg=PANEL, fg="#ffcc80",
                          justify="left", anchor="w", wraplength=700,
                          font=("Noto Sans CJK SC", 10))
        reason.pack(fill="x", padx=20, pady=(0, 12))
        reason.bind("<Configure>", lambda event: reason.configure(wraplength=max(200, event.width)))
        steps = (
            "1. 先读上方具体原因，停止反复点击开始。启动失败不代表电机已失能，从臂可能仍在保持。\n\n"
            "2. 点击“开始主从遥操”后会先检查两端 32 个电机；缺电、无反馈或电机故障会在新控制器启动前拦截。"
            "已识别且无控制进程占用的停用 CAN 接口会尝试自动启用，权限不足会明确提示。"
            "主臂 CAN 盒重连后，若仅一路完全无反馈且控制已退出，会尝试单独重连该接口一次。仍无反馈时请检查该臂供电和接线。"
            "上次启动失败留下的可核验会话，会在本次确认后优先保持供电恢复，再核验和归位，"
            "不必先关闭整机或另点清理按钮。恢复会解除驱动力，四臂必须提前可靠安置，且不阻挡归位路径。\n\n"
            "也可以单独停止：放下夹持物、稳固支撑四臂，再点击下方“停止遥操并失能”。"
            "主从一端掉电、重启或失联时，可以保持另一端供电。按停止后分别查看主端和从端结果。"
            "恢复供电和通信后，可以再点停止，仅核验失能。"
            "若要恢复工作，也可直接点击“开始主从遥操”，系统会先补完上次停止的核验，再启动。\n\n"
            "3. 若原因是“电机使能或反馈未通过核验”：区分主臂（笔记本）和从臂（Jetson），"
            "检查对应电机电源、急停和 CAN 接头。USB 盒亮灯不代表电机已通电；"
            "无有效反馈时，日志中的角度不是可靠实测值，不要修改零点或增大力度。"
            "需要拔插 CAN 接头时，先支撑并关闭对应电机电源；补电或插好线不会自动恢复遥操。\n\n"
            "4. 若有反馈但归位仍超时：检查姿态、机械阻挡及负载，先停止并失能，勿反复强推。"
            "只有在需要隔离电源检修、且界面提供清理操作时，才使用断电清理："
            "支撑四臂，实际关闭主从电机电源，电脑保持开机，然后点击“断电后清理遥操故障”。"
            "没有反馈不能证明已断电。仅清理机械臂会话，不处理底盘、升降、导航程序。\n\n"
            "5. 断电清理后等到“旧会话已清理”，再给电机上电。若提示 CAN 未就绪，保持电机断电，"
            "检查原双通道盒并重新打开桌面的“启动蘑菇采集控制台”配置接口。"
            "从臂双通道盒原接法是 CAN0 接右从臂、CAN1 接左从臂；互换测试后必须恢复。"
            "不要改动底盘、升降使用的四通道盒。\n\n"
            "恢复后需单独确认开始，四臂可能归位；仅在明确显示遥操就绪后操作。"
            "软件不能修复松线、缺电或机械故障，也不会在状态不明时自动使能。"
        )
        content = tk.Frame(dialog, bg=PANEL)
        content.pack(fill="both", expand=True, padx=16)
        body = tk.Text(content, wrap="word", bg=PANEL, fg=TEXT, relief="flat",
                       font=("Noto Sans CJK SC", 11), padx=4, pady=4)
        body.insert("1.0", steps)
        body.configure(state="disabled")
        scrollbar = tk.Scrollbar(content, command=body.yview)
        body.configure(yscrollcommand=scrollbar.set)
        scrollbar.pack(side="right", fill="y")
        body.pack(side="left", fill="both", expand=True)
        footer = tk.Frame(dialog, bg=PANEL)
        footer.pack(fill="x", padx=20, pady=16)
        tk.Button(footer, text="停止遥操并失能…", command=self.on_power_down,
                  bg="#28694b", fg="white", padx=10).pack(side="left", padx=(0, 8))
        self.reboot_cleanup_button = tk.Button(footer, text="断电后清理遥操故障…", command=self.on_reboot_cleanup,
                                              bg="#933a35", fg="white", padx=12)
        self.reboot_cleanup_button.pack(side="left")
        tk.Button(footer, text="关闭指引", command=dialog.destroy, padx=12).pack(side="right")

    def on_reboot_cleanup(self):
        state, _, pending = self.control.snapshot()
        if (self.teleop_start_busy or self.teleop_start_confirming or self.power_down_busy
                or self.power_down_confirming or self.teleop_start.pending or self.power_down.pending
                or self.reboot_cleanup.pending or self.close_requested or pending
                or getattr(self.teleop, "pending", False)):
            self.set_notice("请等待当前操作完成。")
            return
        if (state.get("running") is not False or state.get("active_episode") is not None
                or state.get("phase") not in ("idle", "error")):
            self.set_notice("请先保存当前条目并等待录制器空闲，再清理旧会话。")
            return
        if self.teleop.snapshot().get("teleop_ready"):
            self.set_notice("遥操正在正常运行，请使用正常停止流程。")
            return
        self.teleop_start_confirming = True
        try:
            confirmed = messagebox.askyesno("确认电机电源已关闭",
                "用于启动失败后停止按钮不可用，或 Jetson 重启后遗留旧遥操会话。\n\n"
                "请先放下夹持物并稳固支撑四臂，然后关闭主从两端的机械臂电机电源。\n"
                "笔记本和 Jetson 保持开机。电机无反馈不能证明已经断电。\n\n"
                "确认后只清理机械臂遥操旧会话；不退出建图、RViz、导航等其他程序。\n"
                "清理不会启动遥操或自动归位。完成后需重新通电，再单独点击开始。\n"
                "是否已完成支撑并实际关闭两端电机电源？", default="no")
        finally:
            self.teleop_start_confirming = False
        if not confirmed:
            return
        # Revalidate UI state after the modal dialog; the backend independently
        # rechecks recorder, reboot, motor observations and service identity.
        state, _, pending = self.control.snapshot()
        if (pending or state.get("running") is not False or state.get("active_episode") is not None
                or state.get("phase") not in ("idle", "error")
                or self.teleop.snapshot().get("teleop_ready") or getattr(self.teleop, "pending", False)):
            self.set_notice("确认期间状态已改变，未提交清理。")
            return
        self.teleop_start_busy = True
        self.reboot_cleanup_active = True
        self.lifecycle_action_taken = True
        self.teleop_start_failed = False
        self.power_down_locked = True
        self.power_down_succeeded = False
        self.power_down_message = "正在清理旧会话，请保持两端电机电源关闭。"
        self.lifecycle_message.set(self.power_down_message)
        if not self.reboot_cleanup.start():
            self.teleop_start_busy = False
            self.reboot_cleanup_active = False
            self.teleop_start_failed = True
            self.lifecycle_message.set("清理请求未提交；保持电机电源关闭并查看状态")

    def poll_reboot_cleanup(self):
        try:
            while True:
                event = self.reboot_cleanup.events.get_nowait()
                self.power_down_message = event.get("message", "清理结果未知")
                self.lifecycle_message.set(self.power_down_message)
                if event["event"] == "complete":
                    self.teleop_start_busy = False
                    self.reboot_cleanup_active = False
                    self.teleop_start_failed = True  # Keep the next-step message visible.
                    self.power_down_locked = True  # Cleanup never grants readiness.
                    self.power_down_succeeded = False  # No motor-disable receipt.
                    self.set_notice(self.power_down_message, 30)
        except queue.Empty:
            pass

    def on_start_teleop(self):
        state, _, pending = self.control.snapshot()
        if (self.teleop_start_busy or self.teleop_start_confirming or self.power_down_busy
                or self.power_down_confirming or self.teleop_start.pending
                or self.power_down.pending or self.close_requested or pending
                or getattr(self.teleop, "pending", False)):
            self.set_notice("请等待当前操作完成。")
            return
        if (state.get("running") is not False or state.get("active_episode") is not None
                or state.get("phase") not in ("idle", "error")):
            self.set_notice("请先保存当前条目并等待录制器空闲，再启动遥操。")
            return
        if self.teleop.snapshot().get("teleop_ready") and not (self.power_down_succeeded or self.stop_verification_pending):
            self.set_notice("主从遥操已经运行，无需重复启动。")
            return
        self.teleop_start_confirming = True
        try:
            confirmed = messagebox.askyesno("开始主从遥操",
                "启动目标：左右主从臂七关节全零，标准自然垂落位置。\n"
                "先检查两端供电和 32 个电机反馈；主臂单路失联时可能重连一次，核验不通过不归位。\n"
                "若发现可恢复的旧会话，会保持供电，先停止并失能，再重新使能、归位和对齐。\n\n"
                "请确认：无夹持物，四臂已可靠安置，失能时不会坠落；\n"
                "左右 CAN 线已恢复原接法，支撑物不阻挡归位，运动路径无人且无障碍，急停可用且有人监护。\n"
                "不要手扶机械臂等待自动归位。\n\n是否检查、恢复并开始？", default="no")
        finally:
            self.teleop_start_confirming = False
        if not confirmed:
            return
        self.teleop_start_busy = True
        self.lifecycle_action_taken = True
        self.teleop_start_failed = False
        self.power_down_locked = True
        self.power_down_succeeded = False
        self.power_down_message = "正在启动遥操 · 电机可能使能和运动，请等待核验。"
        self.close_power_down_dialog()
        self.lifecycle_message.set(self.power_down_message)
        if not self.teleop_start.start():
            self.teleop_start_busy = False
            self.teleop_start_failed = True
            self.lifecycle_message.set("启动请求未提交，请查看状态")

    def poll_teleop_start(self):
        self.poll_reboot_cleanup()
        try:
            while True:
                event = self.teleop_start.events.get_nowait()
                if self.power_down_queued:
                    if event["event"] == "complete":
                        self.teleop_start_busy = False
                    continue
                self.lifecycle_message.set(event.get("message", "启动结果未知"))
                self.power_down_message = event.get("message", "启动结果未知")
                if event["event"] == "complete":
                    self.teleop_start_busy = False
                    success = event.get("ok") is True
                    self.teleop_start_failed = not success
                    # Even a failed start may have enabled some motors.
                    self.power_down_succeeded = False
                    self.power_down_locked = not success
                    if success:
                        self.stop_verification_pending = False
                        self.power_down_message = ""
                        self.target_confirmed.set(False)
                        self.close_power_down_dialog()
                    else:
                        self.show_teleop_recovery()
                    self.set_notice(event.get("message", "启动结果未知"), 20)
        except queue.Empty:
            pass

    def _set_button_states(self, state: dict[str, Any], pending: bool) -> None:
        running = bool(state.get("running")); phase = str(state.get("phase", "idle"))
        # Keep buttons physically clickable whenever no request is in flight.
        # Their callbacks explain unmet prerequisites (target confirmation, camera health or
        # no active episode). A grey inert button was indistinguishable from a
        # broken UI to operators and provided no corrective guidance.
        motion_active = ((self.teleop.snapshot().get("collection") or {}).get("left_align_active") is True
                         or self.left_align_may_be_active or self.master_alignment_busy())
        motion_active = motion_active or standard_home_busy(self.teleop.snapshot())
        can_start = (not running and not pending and not motion_active and not state.get("active_episode")
                     and phase not in {"starting", "stopping", "awaiting_result"})
        can_finish = running and not pending and phase in {"recording", "awaiting_result"}
        requested = (state.get("active_episode") or {}).get("requested_result")
        can_finish = can_finish and requested is None
        can_discard = state.get("supports_discard") and requested in (None, "discard") and running and not pending and phase in {"starting", "recording", "awaiting_result"}
        for button in self.start_buttons.values():
            button.configure(state="normal" if can_start else "disabled")
        for button in (self.success_button, self.failure_button): button.configure(state="normal" if can_finish else "disabled")
        self.discard_button.configure(state="normal" if can_discard else "disabled")
        self.close_button.configure(state="normal" if not running and not pending else "disabled")
        self.power_down_button.configure(state="disabled" if (
            self.power_down_busy or self.power_down_confirming
            or self.power_down.pending or self.reboot_cleanup_active or self.teleop_start_confirming
            or self.close_requested) else "normal")
        teleop_running = bool(self.teleop.snapshot().get("teleop_ready")) and not (self.power_down_succeeded or self.stop_verification_pending)
        starting = self.teleop_start_busy or self.teleop_start_confirming
        self.teleop_start_button.configure(
            text=("正在清理…" if self.reboot_cleanup_active else "正在启动…") if starting else ("遥操运行中" if teleop_running else "开始主从遥操…"),
            state="disabled" if (starting or teleop_running or running or pending or self.power_down_busy
                or self.power_down_confirming or self.power_down.pending
                or self.close_requested or getattr(self.teleop, "pending", False)) else "normal")
        if self.reboot_cleanup_button is not None and self.reboot_cleanup_button.winfo_exists():
            self.reboot_cleanup_button.configure(state="disabled" if (
                starting or teleop_running or running or pending or state.get("active_episode") is not None
                or phase not in ("idle", "error") or self.power_down_busy or self.power_down_confirming
                or self.power_down.pending or self.teleop_start.pending or self.reboot_cleanup.pending
                or self.close_requested or getattr(self.teleop, "pending", False)) else "normal")
        if not (starting or self.teleop_start_failed or self.power_down_locked):
            self.lifecycle_message.set("遥操运行中 · 仅 FOLLOW 手臂跟随" if teleop_running
                                       else "遥操未就绪 · 开始前会检查现有状态")
        if starting:
            for button in (self.close_button, *self.start_buttons.values(), *self.motion_buttons.values()):
                button.configure(state="disabled")
        if self.power_down_locked or self.power_down_confirming:
            for button in (*self.start_buttons.values(), *self.motion_buttons.values()):
                button.configure(state="disabled")
        if self.power_down_busy or self.power_down_confirming:
            for button in (self.success_button, self.failure_button,
                           self.discard_button, self.close_button):
                button.configure(state="disabled")

    def _tick_once(self) -> None:
        try:
            while True:
                result = self.lifecycle_status.events.get_nowait()
                if (result.get("event") == "complete" and not self.lifecycle_action_taken
                        and (result.get("stopped") is True or result.get("verification_pending") is True)):
                    self.stop_verification_pending = result.get("verification_pending") is True
                    self.power_down_succeeded = result.get("stopped") is True and not self.stop_verification_pending
                    self.power_down_locked = True
                    self.stopped_session = result.get("leader_session_id")
                    self.power_down_message = result["message"]
                    self.lifecycle_message.set(result["message"])
        except queue.Empty:
            pass
        current = self.teleop.snapshot()
        if ((self.power_down_succeeded or (self.stop_verification_pending and self.stopped_session is not None))
                and not self.power_down_busy and not self.teleop_start_busy and current.get("teleop_ready")
                and current.get("leader_session_id") not in (None, self.stopped_session)):
            self.stop_verification_pending = False
            self.power_down_succeeded = self.power_down_locked = False
            self.power_down_message = ""
        self.poll_teleop_start()
        self.poll_power_down()
        if hasattr(self.teleop, "results"):
            try:
                while True:
                    command, reply = self.teleop.results.get_nowait()
                    if command in {"left_align_follow", "left_align_pause"}:
                        self.left_align_notice = reply.get("error") or ""
                        self.set_notice(self.left_align_notice or "控制器已回复，正在核实左臂对齐状态。", 8)
                    elif command == "left_follow":
                        self.manual_left_result = reply.get("error") or "控制器已回复，正在等待真实 FOLLOW 和平滑衔接完成。"
                        self.set_notice(self.manual_left_result, 8)
                    elif command in {'left_master_align', 'left_master_pause'}:
                        self.left_master_align_notice = reply.get('error') or ''
                        self.set_notice(self.left_master_align_notice or '控制器已回复，正在核实主臂对齐及伺服释放状态。', 8)
                    else:
                        self.set_notice(reply.get("error") or reply.get("collection", {}).get("note", "操作已确认"), 8)
                    if command == "left_return":
                        error = reply.get("error")
                        self.left_return_error = (reply.get("leader_session_id"), error) if error else None
            except queue.Empty:
                pass
        now = time.time(); latest = self.preview.latest()
        if latest:
            frames, metrics = latest
            for role in ROLES:
                frame = frames[role]
                if role == "left_wrist":
                    frame = frame.copy(); w, h = frame.size
                    ImageDraw.Draw(frame).rectangle(
                        (int(w * .40), int(h * .30), int(w * .62), int(h * .66)),
                        outline=(65, 220, 80), width=2,
                    )
                image_label = getattr(self, role + "_image")
                target_w, target_h = image_label.winfo_width(), image_label.winfo_height()
                if min(target_w, target_h) < 2:
                    continue  # Tk has not allocated this panel yet.
                pil = ImageOps.contain(frame, (target_w, target_h), method=LANCZOS)
                photo = ImageTk.PhotoImage(pil); self.photos[role] = photo
                image_label.configure(image=photo, text="")
                self.camera_metric_vars[role].set(f"{metrics[role + '_fps']:.1f} FPS　{metrics[role + '_age_ms']:.0f} ms")
        preview_age = getattr(self.preview, "age_s", lambda: 0.0)()
        if preview_age > 1.5:
            for role in ROLES:
                getattr(self, role + "_image").configure(image="", text="实时画面已中断\n等待自动恢复…")
                self.camera_metric_vars[role].set("预览断线")
        previous_state, _, start_pending = self.control.snapshot()
        poll_interval = .2 if previous_state.get("phase") == "starting" or start_pending else 1.0
        if now - self.last_status >= poll_interval:
            if self.control.request("status"):
                self.last_status = now
        state, message, pending = self.control.snapshot(); health = state.get("camera_health", {})
        teleop = self.teleop.snapshot()
        self.left_align_may_be_active = bool(teleop.get('left_align_may_be_active', self.left_align_may_be_active))
        self.left_align_stop_requested = bool(teleop.get('left_align_stop_requested', self.left_align_stop_requested))
        self.left_master_align_may_be_active = bool(teleop.get('left_master_align_may_be_active', self.left_master_align_may_be_active))
        self.left_master_align_stop_requested = bool(teleop.get('left_master_align_stop_requested', self.left_master_align_stop_requested))
        self.right_master_align_may_be_active = bool(teleop.get('right_master_align_may_be_active', self.right_master_align_may_be_active))
        self.right_master_align_stop_requested = bool(teleop.get('right_master_align_stop_requested', self.right_master_align_stop_requested))
        self.update_manual_left_guide(teleop, state, pending)
        running = bool(state.get("running")); phase = str(state.get("phase", "idle"))
        active = state.get("active_episode") or {}
        free_gb = state.get("free_gb", "?"); camera_text = "3/3 健康" if health.get("ok") else "相机异常"
        teleop_running = teleop.get("state") == "RUNNING" and int(teleop.get("fault_bits") or 0) == 0
        collection = teleop.get("collection", {})
        labels = {"FOLLOW": "跟随主臂", "HOLD": "保持中", "RETURNING": "低速回位中"}
        for side in ("left", "right"):
            mode = collection.get(side + "_mode")
            error = collection.get(side + "_alignment_error_rad", 0.0)
            extra = f"；主从对齐差 {error:.3f} rad（需 ≤0.06）" if mode == "HOLD" else ""
            if side == 'left' and mode == 'HOLD':
                extra = f'；可保持此状态录右臂；录左臂前才需自动对齐并恢复左臂跟随（当前差 {error:.3f} rad）'
            if side in collection.get("transitioning_arms", []):
                extra = "；正在平滑衔接，请稍候再录制"
            if side == "right" and mode == "RETURNING":
                extra = {"resetting": "；准备双端回位，请松开右主臂",
                         "preparing": "；等待主臂控制确认，请松开右主臂",
                         "moving": "；主从一起运动，请勿触碰",
                         "releasing": "；已到位，确认恢复跟随中"}.get(collection.get("return_phase"), "")
            saved = ("；起始位已保存" if collection.get("saved") else "；尚未保存起始位") if side == "right" else ""
            motion_text = (labels.get(mode, "等待新版控制器") if teleop_running
                           else '不可确认可遥操（原模式 '+str(mode)+'）') + extra + saved
            if side == 'right':
                timeout = right_return_timeout_message(teleop)
                if timeout:
                    motion_text = timeout
                elif collection.get('right_servo_release_pending') is True:
                    motion_text = ('右从臂保持当前目标' if teleop_running else '右侧解除请求状态待确认')
                    motion_text += '；正在等待右主臂伺服解除确认，不会自动恢复跟随'
                elif right_servo_release_needed(teleop):
                    motion_text += '；' + (right_servo_release_reason(self.master_alignment_snapshot(teleop))
                        or '右主臂回位伺服尚未解除；可点击“解除右主臂回位伺服”')
                elif mode == 'HOLD':
                    motion_text += '\n' + right_recording_posture_reason(teleop)
                release_detail = collection.get('right_servo_release_detail') or {}
                if (not timeout and isinstance(release_detail, dict) and release_detail.get('message')
                        and release_detail['message'] == collection.get('note', release_detail['message'])):
                    motion_text += '；' + str(release_detail['message'])
            if side == "left":
                align_phase = collection.get("left_align_phase", "idle")
                detail = collection.get("left_align_detail") or {}
                detail_text = str(detail.get("message", "")) if isinstance(detail, dict) else str(detail)
                if self.left_align_may_be_active and collection.get("left_align_active") is not True:
                    motion_text = "左臂对齐请求状态待确认，可能仍在运动；可点击“停止从臂对齐”"
                elif collection.get("left_align_active") is True:
                    label = "等待从臂稳定到位" if align_phase == "settling" else "左从臂及夹爪正在低速对齐"
                    motion_text = label + ("：" + detail_text if detail_text else "")
                    if isinstance(detail, dict) and isinstance(detail.get("progress"), (int, float)):
                        motion_text += f"；进度 {max(0., min(1., detail['progress'])):.0%}"
                    if teleop_running:
                        self.left_align_notice = ""
                    else:
                        motion_text = "状态待核实（上次状态）：" + motion_text
                elif align_phase in {"failed", "paused"}:
                    motion_text = ("左臂仍保持；对齐失败" if align_phase == "failed" else "左臂仍保持；已停止对齐")
                    motion_text += "：" + detail_text if detail_text else ""
                    if not teleop_running:
                        motion_text = "状态待核实（上次状态）：" + motion_text
                elif align_phase == "completed":
                    if mode == "FOLLOW" and "left" not in collection.get("transitioning_arms", []) and teleop_running:
                        motion_text = "左臂已恢复跟随（对齐及平滑衔接完成）"
                        self.left_align_notice = ""
                    else:
                        motion_text = "对齐后正在核实跟随衔接，尚未确认恢复完成"
                if self.left_align_notice:
                    motion_text += "；" + self.left_align_notice
                if self.left_align_stop_requested:
                    motion_text += "；已请求停止，尚未确认保持，可再次点击停止"
                elif self.manual_left_result:
                    motion_text += "；" + self.manual_left_result
                master_phase = collection.get('left_master_align_phase', 'idle')
                master_detail = collection.get('left_master_align_detail') or {}
                if not isinstance(master_detail, dict):
                    master_detail = {}
                if self.master_alignment_busy(teleop):
                    if self.left_master_align_stop_requested or master_phase in {'stopping', 'releasing'}:
                        motion_text = '左从臂保持；等待左主臂伺服解除确认，尚不能按重力补偿状态操作'
                    elif master_phase == 'failed':
                        motion_text = '对齐失败，轨迹已停止；左从臂保持，左主臂伺服尚未确认解除，请点击“停止左主臂对齐”'
                    elif collection.get('left_master_align_active') is True and teleop_running:
                        motion_text = '左主臂及夹爪正在低速对齐；左从臂保持不动'
                        progress = master_detail.get('progress')
                        if type(progress) in (int, float) and math.isfinite(progress):
                            motion_text += f'；进度 {max(0., min(1., progress)):.0%}'
                    else:
                        motion_text = '主臂对齐状态待确认，可能仍在运动；请使用“停止左主臂对齐”'
                    if master_detail.get('message'):
                        motion_text += '；' + str(master_detail['message'])
                elif master_phase in {'paused', 'failed'} and mode == 'HOLD':
                    if left_master_servo_free(teleop):
                        motion_text = ('主臂对齐已停止' if master_phase == 'paused' else '主臂对齐未完成')
                        motion_text += '；左从臂保持，左主臂伺服已解除（重力补偿）'
                    else:
                        motion_text = '上次主臂对齐已结束；当前伺服释放状态待确认'
                    if master_detail.get('message'):
                        motion_text += '；' + str(master_detail['message'])
                elif master_phase == 'completed' and mode == 'FOLLOW':
                    if (teleop_running and teleop.get('teleop_ready') is True and left_master_servo_free(teleop)
                            and 'left' not in collection.get('transitioning_arms', ['left'])):
                        motion_text = '左主臂及夹爪已对齐，伺服已解除；左臂已恢复跟随'
                    else:
                        motion_text = '主臂对齐后正在核实跟随及释放状态，尚未确认恢复完成'
                elif mode == 'HOLD':
                    blocked = left_master_start_reason(self.master_alignment_snapshot(teleop))
                    if blocked:
                        motion_text += '；' + blocked
                if self.left_master_align_notice:
                    motion_text += '；' + self.left_master_align_notice
                static_phase = collection.get('left_static_hold_phase', 'idle')
                if static_phase != 'idle':
                    if left_static_hold_confirmed(teleop):
                        motion_text = '左主臂、左从臂及夹爪均已保持（电机保持）'
                    elif static_phase == 'releasing':
                        motion_text = '等待左主臂解除保持确认；左从臂和夹爪继续保持'
                    elif static_phase == 'failed':
                        motion_text = '左主臂保持异常或不可确认；请检查并显式解除保持'
                    else:
                        motion_text = '左从臂保持；等待左主臂保持确认，请勿松手'
            if side == 'right' and (self.right_master_alignment_busy(teleop)
                    or collection.get('right_master_align_phase') in {'paused', 'failed', 'completed'}):
                detail = collection.get('right_master_align_detail') or {}
                motion_text = str(detail.get('message') or '右主臂对齐状态待确认')
                right_align_phase = collection.get('right_master_align_phase')
                if right_align_phase == 'completed':
                    if (teleop_running and teleop.get('teleop_ready') is True and right_master_servo_free(teleop)
                            and mode == 'FOLLOW' and 'right' not in collection.get('transitioning_arms', ['right'])):
                        motion_text = '右主臂及夹爪已自动对齐，伺服已解除；右臂已恢复跟随'
                    else:
                        motion_text = '右主臂对齐后正在核实释放和跟随衔接，尚未确认恢复完成'
                elif right_align_phase in {'paused', 'failed'} and not self.right_master_alignment_busy(teleop):
                    motion_text = ('右主臂对齐已停止' if right_align_phase == 'paused' else '右主臂对齐未完成')
                    motion_text += '；右从臂保持，右主臂伺服已解除' if right_master_servo_free(teleop) else '；伺服释放状态待确认'
                if self.right_master_alignment_busy(teleop):
                    motion_text += '；需中断时点击“停止右主臂对齐”'
                if self.right_master_align_stop_requested:
                    motion_text += '；已请求停止，尚未确认释放'
                if not teleop_running:
                    motion_text = '状态待确认：' + motion_text
            home = collection.get('standard_home') or {}
            home_visible = (home.get('busy') or
                (home.get('phase') in {'failed', 'paused', 'alignment_required'} and mode == 'HOLD'
                 and not collection.get(side+'_master_align_active')) or
                (home.get('phase') == 'completed' and mode == 'FOLLOW'))
            if home.get('side') == side and home_visible:
                motion_text = str(home.get('message') or '正在恢复标准启动位置')
                motion_text = arm_teleop_label(teleop, side)+'；'+motion_text
                if home.get('busy') and 'progress' in home:
                    motion_text += f"；进度 {home['progress']:.0%}"
            if teleop.get('standard_home_uncertain_side') == side and not home.get('busy'):
                motion_text = '标准回位请求状态待确认；可点击对应侧的停止回位按钮'
            if side == 'left' and mode == 'FOLLOW' and right_master_busy(teleop):
                motion_text += '\n左臂回初始位前，请先点右侧“停止右主臂对齐”，等待伺服释放。'
            elif side == 'left' and mode == 'FOLLOW' and right_servo_release_needed(teleop):
                motion_text += '\n左臂回初始位前，需确认右主臂回位伺服已解除。'
            if side == 'left' and 'saved_left' in collection:
                motion_text += '；左臂初始位已保存' if collection['saved_left'] else '；尚未保存左臂初始位'
            if (mode == "HOLD" and teleop.get('teleop_ready') is True
                    and (collection.get('held_recording_ready') or {}).get(side) is True):
                motion_text = '从臂保持稳定，可录制当前位置。需要演示动作时，先恢复跟随。'
                if side == 'right' and not right_master_start_reason(self.right_master_alignment_snapshot(teleop)):
                    motion_text = '要遥操右臂，点击“主臂自动对齐并恢复右臂跟随”。'
                if side == 'right' and (collection.get('saved_return_timeout') or {}).get('side') == 'right':
                    motion_text += '\n' + right_return_timeout_message(teleop)
            if side == 'left' and collection.get('saved_left'):
                if running or state.get('active_episode') or collection.get('recording'):
                    motion_text += '\n录制或封装期间已锁定左臂回位，保存本条并等待录制器空闲后可重试。'
                elif collection.get('right_mode') == 'RETURNING':
                    motion_text += '\n右臂正在回位，等右臂恢复跟随后再点左臂回初始位。'
            if (side == 'left' and self.left_return_error and not home.get('busy')
                    and self.left_return_error[0] == teleop.get('leader_session_id')):
                motion_text += '\n上次左臂回位请求：' + self.left_return_error[1]
            self.motion_vars[side].set(motion_text)
        for command, button in self.motion_buttons.items():
            visible = True
            available = (not getattr(self.teleop, "pending", False) and teleop_running and bool(collection)
                         and not running and not pending and not collection.get("recording"))
            if command == 'right_master_pause':
                visible = available = self.right_master_alignment_busy(teleop)
            elif command == 'right_master_align':
                available = available and not state.get('active_episode') and not right_master_start_reason(self.right_master_alignment_snapshot(teleop))
            elif command == "right_pause":
                releasing = collection.get('right_servo_release_pending') is True
                visible = (releasing or right_servo_release_needed(teleop) or collection.get("right_mode") == "RETURNING")
                if releasing:
                    button.configure(text='正在解除右主臂伺服…')
                    available = False
                elif right_servo_release_needed(teleop):
                    button.configure(text='解除右主臂回位伺服')
                    available = (available and not state.get('active_episode')
                                 and not right_servo_release_reason(self.master_alignment_snapshot(teleop)))
                else:
                    button.configure(text='停止右臂回位')
                    available = collection.get("right_mode") == "RETURNING" and not getattr(self.teleop, "pending", False)
            elif command == "left_align_pause":
                available = (collection.get("left_align_supported") is True
                             and (collection.get("left_align_active") is True or self.left_align_may_be_active))
                visible = available
            elif command == 'left_master_pause':
                static_active = collection.get('left_static_hold_phase', 'idle') != 'idle'
                visible = static_active or self.master_alignment_busy(teleop)
                button.configure(text='解除左主臂保持' if static_active else '停止左主臂对齐')
                available = (available if static_active else self.master_alignment_busy(teleop))
            elif command == 'left_master_align':
                available = available and not state.get('active_episode') and not left_master_start_reason(self.master_alignment_snapshot(teleop))
            elif self.master_alignment_busy(teleop) or self.right_master_alignment_busy(teleop):
                available = False
            elif collection.get("left_align_active") is True or self.left_align_may_be_active:
                available = False
            if command == 'right_pause' and self.right_master_alignment_busy(teleop):
                visible = False  # The dedicated alignment stop is visible.
            if standard_home_busy(teleop):
                available = False
            if command in {'left_save', 'left_return'}:
                available = (not standard_home_start_reason(teleop, command) and not running and not pending
                             and not state.get('active_episode') and not getattr(self.teleop, 'pending', False))
            elif command in {'left_home_stop', 'right_home_stop'}:
                home = collection.get('standard_home') or {}
                side = command.split('_')[0]
                available = ((home.get('side') == side and home.get('busy'))
                             or teleop.get('standard_home_uncertain_side') == side)
                visible = available
            if command in {'right_return', 'left_return'}:
                side = command.split('_')[0]
                label = '左' if side == 'left' else '右'
                ticket = collection.get('saved_return_timeout') or {}
                if ticket.get('side') == side:
                    button.configure(text=f'从当前位置接回{label}臂遥操')
                    available = (teleop.get('teleop_ready') is True and not self.teleop.pending
                                 and (side != 'right' or right_handoff_gap(teleop) is None)
                                 and not running and not state.get('active_episode') and not pending
                                 and not self.power_down_locked and not self.power_down_confirming)
                else:
                    button.configure(text=f'{label}臂回初始位')
            if visible and not button.winfo_manager():
                button.grid()
            elif not visible and button.winfo_manager():
                button.grid_remove()
            button.configure(state="normal" if available else "disabled")
        # Background lifecycle actions take precedence over an old RUNNING sample.
        self.teleop_status_label.configure(fg="#79d65a" if teleop_running and not self.power_down_locked else "#ff5656")
        recording_label = {
            "starting": "录制准备中",
            "recording": "正在录制，可以开始动作" if state.get("pairing_version") else "服务待更新",
            "awaiting_result": "本条已中断，等待保存",
            "stopping": "正在封装",
            "error": "录制异常",
        }.get(phase, "未录制")
        display_state = ("清理旧会话中" if self.reboot_cleanup_active else
                         "启动中" if self.teleop_start_busy else
                         "正在停止并核验" if self.power_down_busy else
                         "停止待核验" if self.stop_verification_pending else
                         "已停止 · 电机已失能" if self.power_down_succeeded else
                         teleop.get('state', 'CHECKING'))
        arm_display = dict(teleop, teleop_ready=False) if self.power_down_locked else teleop
        self.status_var.set(
            f"遥操 {display_state}　｜　{arm_teleop_label(arm_display, 'left')}　｜　"
            f"{arm_teleop_label(arm_display, 'right')}　｜　相机 {camera_text}　｜　"
            f"磁盘 {free_gb} GB　｜　{recording_label}"
        )
        # Teleoperation diagnostics never choose an episode result. The
        # operator owns success/failure; real capture failures are reported by
        # the recorder as awaiting_result while preserving this episode.
        if not teleop_running and not running:
            message = '禁止开始采集：'+teleop.get('readiness_reason',str(teleop.get('state','CHECKING')))
        if time.monotonic() < self.operator_notice_until:
            message = self.operator_notice
        home = collection.get('standard_home') or {}
        home_side = home.get('side')
        if home_side in {'left', 'right'} and (home.get('busy') or
                (home.get('phase') in {'alignment_required', 'paused', 'failed'}
                 and collection.get(home_side+'_mode') == 'HOLD')):
            message = arm_teleop_label(teleop, home_side)+'：'+str(home.get('message') or '回位状态待确认')
        if phase == "awaiting_result":
            reason = state.get("capture_interrupted") or active.get("capture_interrupted") or "录制已中断"
            message = f"本条已中断，等待保存：{reason}。请选择“成功并保存”或“失败并保存”；中断数据不会标为有效。"
        elif phase == "recording" and not teleop_running:
            reason = teleop.get('readiness_reason') or teleop.get('error') or str(teleop.get('state', 'CHECKING'))
            message = f"警告：遥操健康状态不可确认（{reason}）。本条录制继续，请手动点击“成功并保存”或“失败并保存”结束；请勿依据录制状态判断可遥操。"
        if active and active.get("requested_result") == "discard":
            message = (active.get("metadata_error") or "请再点失败并删除，以完成移入回收站。"
                       if phase == "awaiting_result" else "正在结束录制并移入本批次回收站…")
        elif not running and state.get("last_discarded"):
            message = f"{state['last_discarded']['episode_id']} 已移入本批次回收站，可以开始下一条。"
        if self.power_down_locked:
            message = self.power_down_message
        elapsed = ""
        recording_elapsed = state.get("recording_elapsed_s")
        if (phase == "recording" and type(recording_elapsed) in (int, float)
                and math.isfinite(recording_elapsed)):
            elapsed = f"已录制 {int(max(0.0, recording_elapsed))} 秒　"
        active_detail = ""
        if active:
            active_detail = f"　编号：{active.get('episode_id')}　任务：{active.get('task')}"
        saved = state.get("last_episode") or {}
        quality_message = (saved.get("data_quality") or {}).get("message")
        if quality_message and not running and saved.get("episode_root") != getattr(self, "_shown_quality", None):
            self._shown_quality = saved.get("episode_root")
            if not self.args.automated_smoke_test:
                report = tk.Toplevel(self.root)
                report.title("本条示范保存结果")
                label = {"success":"成功", "failure":"失败", "aborted":"中止"}.get(saved.get("result"), "未标注")
                tk.Label(report, text=f"{saved.get('episode_id')}　任务{label}").pack(padx=12, pady=8)
                body = tk.Text(report, width=74, height=9, wrap="char")
                body.pack(fill="both", expand=True, padx=12)
                body.insert("1.0", quality_message.replace("；", "\n"))
                body.configure(state="disabled")
                tk.Button(report, text="关闭", command=report.destroy).pack(pady=6)
        self.message_var.set(elapsed + message + active_detail)
        statistics = state.get("task_statistics", {})
        next_numbers = state.get("next_episode_by_task", {})
        active_group = active.get("task_group") or next(
            (TASK_GROUPS[key] for key, task in TASKS.items() if task[0] == active.get("task")), None)
        for key, button in self.start_buttons.items():
            group = TASK_GROUPS[key]
            values = statistics.get(group, {})
            current = running and active_group == group
            number = int((active.get("episode_number") if current else None) or next_numbers.get(group, 1))
            success = int(values.get("valid_success", 0))
            other_counts = f"失败 {int(values.get('failure', 0))}　中止 {int(values.get('aborted', 0))}"
            path = f"episodes/{group}/episode_{number:04d}"
            if current:
                action = {"recording": "正在录制", "starting": "正在准备", "stopping": "正在保存",
                          "awaiting_result": "本条已中断，等待保存"}.get(phase, "本条未保存")
            else:
                action = "请先保存当前条" if running else "开始录制"
            if key == "left":
                label = TASKS[key][1].replace("｜", "·")
                count = f"有效成功 {success} 条" if self.narrow else f"本批次有效成功：{success} 条"
                if current:
                    count += f"　当前第 {number:04d} 条" if self.narrow else f"　｜　当前第 {number:04d} 条（未保存）"
                elif not running:
                    count += f"　下一条 {number:04d}" if self.narrow else f"　｜　本批次下一条：第 {number} 条"
                if running and not current:
                    text = "左臂待录制｜请先保存当前条"
                elif current and phase in ("awaiting_result", "error"):
                    text = f"左臂{action}｜第{number:04d}条"
                else:
                    text = f"{action}{label}｜第{number:04d}条"
                self.left_subcount.set(other_counts)
                self.storage_vars[key].set("保存位置：" + path)
            else:
                label = "① 拉出菌棒" if key == "right" else "② 推回菌棒"
                count = f"有效成功 {success}　{other_counts}"
                self.storage_vars[key].set(path)
                if running and not current:
                    action = "待录制"
                elif current and phase == "awaiting_result" and self.narrow:
                    action = "待保存"
                text = f"{label}　{action} · {number:04d}"
            self.count_vars[key].set(count)
            inactive = running and not current
            button.configure(text=text, bg="#34434c" if inactive else TASKS[key][2],
                             disabledforeground=MUTED if inactive else "#162930")
        self._set_button_states(state, pending)
        # Close only after the manager acknowledges that the session is gone.
        # A rejected/failed request must leave the UI open with its error.
        if self.close_requested and not pending and not state.get("session_id"):
            if not self.closing:
                if self.args.automated_smoke_test:
                    print("UI_SMOKE_TEST: PASS", flush=True)
                self.closing = True
                self.preview.stop.set(); self.teleop.stop.set(); self.root.after(250, self.root.destroy)

    def tick(self) -> None:
        """Keep the operator controls alive even if one preview frame is bad."""
        try:
            self._tick_once()
        except Exception as exc:
            self.set_notice(f"画面刷新异常，控制按钮仍可使用：{exc}")
            print(f"UI_REFRESH_ERROR: {exc}", file=sys.stderr, flush=True)
        if not self.closing:
            self.root.after(50, self.tick)

    def smoke_tick(self) -> None:
        """Exercise the exact Tk button callbacks against live Jetson services."""
        state, _, pending = self.control.snapshot(); phase = str(state.get("phase", "idle")); now = time.monotonic()
        if now - self.smoke_started > 150:
            print("UI_SMOKE_TEST: TIMEOUT", file=sys.stderr, flush=True)
            self.preview.stop.set(); self.teleop.stop.set(); self.root.destroy(); return
        teleop = self.teleop.snapshot()
        teleop_ready = teleop.get("state") == "RUNNING" and int(teleop.get("fault_bits") or 0) == 0
        if (self.smoke_phase == 0 and state.get("session_id")
                and state.get("camera_health", {}).get("ok") and teleop_ready and not pending):
            self.target_confirmed.set(True); self.start_left_button.invoke(); self.start_left_button.invoke(); self.smoke_phase = 1
        elif self.smoke_phase == 1 and state.get("running") and phase == "recording":
            self.smoke_recording_at = now; self.smoke_phase = 2
        elif self.smoke_phase == 2 and now - self.smoke_recording_at >= 3:
            self.control.request("episode_stop", result="aborted", failure_code="smoke_test")
            self.smoke_phase = 3
        elif self.smoke_phase == 3 and not state.get("running") and not pending and (state.get("last_episode") or {}).get("result") == "aborted":
            # Call the same callback directly.  A freshly-finalized manager
            # state can arrive a few milliseconds before Tk redraws the button
            # from disabled to normal; invoke() on that stale visual state is
            # ignored and used to make the smoke test wait forever.
            self.target_confirmed.set(True); self.on_start("right"); self.smoke_phase = 4
        elif self.smoke_phase == 4 and state.get("running") and phase == "recording":
            self.smoke_recording_at = now; self.smoke_phase = 5
        elif self.smoke_phase == 5 and now - self.smoke_recording_at >= 3:
            self.failure_button.invoke(); self.smoke_phase = 6
        elif self.smoke_phase == 6 and not state.get("running") and not pending and (state.get("last_episode") or {}).get("result") == "failure":
            print("UI_SMOKE_TEST: EPISODE_BUTTONS_PASS", flush=True)
            self.close_button.invoke(); self.smoke_phase = 7
        self.root.after(200, self.smoke_tick)


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--jetson", default="192.0.2.2")
    parser.add_argument("--jetson-ssh", default="openarm-jetson")
    parser.add_argument("--preview-port", type=int, default=5556)
    parser.add_argument("--record-port", type=int, default=5557)
    parser.add_argument("--teleop-profile", choices=("jetson", "host-test"),
                        default=os.environ.get("OPENARM_TELEOP_PROFILE", "jetson"))
    parser.add_argument("--automated-smoke-test", action="store_true", help=argparse.SUPPRESS)
    args = parser.parse_args()
    root = tk.Tk()
    # A Toplevel's geometry is relative to its Tk root on X11.  When the root
    # is withdrawn before it has ever been placed, GNOME may assign it an
    # off-screen position (especially after a monitor/layout change).  The
    # chooser then exists and has the correct size, but is translated outside
    # the visible desktop.  Anchor the hidden owner at the global origin first.
    root.geometry("1x1+0+0")
    root.update_idletasks()
    root.withdraw()
    # GNOME already applies desktop scaling. Conda/system Tk reported ~2.25
    # and scaled point fonts a second time, clipping every footer control.
    root.tk.call("tk", "scaling", 1.0)
    endpoint = f"tcp://{args.jetson}:{args.record_port}"
    if not choose_collection_session(root, endpoint):
        root.destroy(); return
    root.deiconify()
    MushroomCollectionApp(root, args); root.mainloop()


if __name__ == "__main__":
    main()
