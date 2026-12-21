"""Read the production camera snapshots and the existing Humble feedback reader."""
from collections import deque
from dataclasses import dataclass
import fcntl
import json
import os
from pathlib import Path
import re
import socket
import subprocess
import threading
import time

import numpy as np


HOME = Path.home()
RUNTIME = HOME / "openarm-rgbd-runtime"
CAMERA_SOCKET = RUNTIME / "maturity-frames.sock"
CAMERA_LOCK = Path("/tmp/openarm-rgbd-camera-service.lock")
ROLES = ("left_wrist", "right_wrist", "chest")
SIDES = ("left", "right")
SIZE = (640, 480)
FRESH_NS = 350_000_000
CAMERA_SKEW_NS = 65_000_000
JOINT_SKEW_NS = 100_000_000
MATCH_WAIT_NS = 45_000_000


@dataclass(frozen=True)
class RGBD:
    header: dict
    rgb: np.ndarray
    depth: np.ndarray

    @property
    def stamp(self):
        return self.header["host_monotonic_ns"]


@dataclass(frozen=True)
class Sample:
    cameras: dict
    joints: dict

    @property
    def stamp(self):
        return self.cameras["left_wrist"].stamp


def ensure_capture_services():
    """Start installed data services after a reboot, under the daily launcher's lock."""
    scripts = HOME / "dev/openarm-rgbd-preview/scripts"
    python = HOME / "miniconda3/envs/lerobot/bin/python"
    RUNTIME.mkdir(exist_ok=True)
    with (RUNTIME / "startup.lock").open("a") as lock:
        try:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            raise RuntimeError("现场采集服务正在初始化") from None

        for name, entry, launcher in (
            ("camera-service", "jetson_orbbec_rgbd_service.py", "start_jetson_rgbd_service.sh"),
            ("record-manager", "jetson_record_manager.py", "start_jetson_record_manager.sh"),
        ):
            pattern = rf"^{re.escape(str(python))} {re.escape(str(scripts / entry))}( |$)"
            found = subprocess.run(["pgrep", "-f", "--", pattern], capture_output=True, text=True, check=False)
            if found.returncode == 0:
                continue
            if found.returncode != 1:
                raise RuntimeError(f"无法检查现场 {name} 进程")
            if name == "camera-service":
                with CAMERA_LOCK.open("a") as handle:
                    try:
                        fcntl.flock(handle, fcntl.LOCK_EX | fcntl.LOCK_NB)
                    except BlockingIOError:
                        raise RuntimeError("请先结束直连相机的旧录像或标定程序") from None
            with (RUNTIME / f"{name}.log").open("ab") as log:
                process = subprocess.Popen([str(scripts / launcher)], cwd=RUNTIME, stdin=subprocess.DEVNULL,
                                           stdout=log, stderr=log, start_new_session=True)
            (RUNTIME / f"{name}.pid").write_text(f"{process.pid}\n")
            # Let the launcher exec before releasing the shared startup lock.
            time.sleep(.15)
            if process.poll() is not None:
                raise RuntimeError(f"现场 {name} 启动失败，请检查 Jetson 采集服务日志")


def read_cameras(serials):
    with socket.socket(socket.AF_UNIX) as peer:
        peer.settimeout(.35)
        peer.connect(str(CAMERA_SOCKET))
        with peer.makefile("rb") as stream:
            headers = json.loads(stream.readline(32_768))
            frames = {}
            for header in headers:
                role = header["role"]
                if (role in frames or role not in serials or header.get("serial") != serials[role]
                        or (header["width"], header["height"]) != SIZE or header["rgb_format"] != "rgb8"
                        or header.get("aligned_depth_to_rgb") is not True or header.get("depth_unit") != "mm"
                        or header.get("depth_scale_mm_per_unit") != 1):
                    raise ValueError("现场相机序列号、RGB 或对齐深度格式不符")
                width, height = SIZE
                pixels = width * height
                rgb = np.frombuffer(stream.read(pixels * 3), np.uint8).reshape(height, width, 3)
                depth = np.frombuffer(stream.read(pixels * 2), "<u2").reshape(height, width)
                frames[role] = RGBD(header, rgb, depth)
    return frames


def feedback_time(row):
    return row.get("drive_sample_ns", row["host_monotonic_ns"])


class JointReader:
    def __init__(self, capture_dir):
        self.rows = {side: deque(maxlen=180) for side in SIDES}
        self.lock = threading.Lock()
        env = {key: val for key, val in os.environ.items() if key not in ("PYTHONPATH", "PYTHONHOME", "LD_LIBRARY_PATH")}
        env.setdefault("ROS_LOCALHOST_ONLY", "1")
        self.process = subprocess.Popen(
            ["bash", "-c", 'source /opt/ros/humble/setup.bash && exec /usr/bin/python3 -B "$1" "$2"',
             "wrist-joints", str(capture_dir / "ros_reader.py"), str(capture_dir / "config.json")],
            stdout=subprocess.PIPE, text=True, encoding="utf-8", errors="replace", env=env, start_new_session=True,
        )
        self.thread = threading.Thread(target=self.read, daemon=True)
        self.thread.start()

    def read(self):
        for line in self.process.stdout:
            try:
                row = json.loads(line)
                if row.get("type") == "feedback" and row.get("side") in self.rows:
                    with self.lock:
                        self.rows[row["side"]].append(row)
            except (ValueError, AttributeError):
                continue

    def history(self):
        with self.lock:
            return {side: tuple(rows) for side, rows in self.rows.items()}

    def close(self):
        if self.process.poll() is None:
            self.process.terminate()
        try:
            self.process.wait(timeout=3)
        except subprocess.TimeoutExpired:
            self.process.kill()
            self.process.wait()
        self.thread.join()
        self.process.stdout.close()


def match(anchor, histories, joints):
    cameras = {"left_wrist": anchor}
    for role in ROLES[1:]:
        closest = min(histories[role], key=lambda frame: abs(frame.stamp - anchor.stamp), default=None)
        if closest is None:
            return None
        cameras[role] = closest
    stamps = [frame.stamp for frame in cameras.values()]
    if max(stamps) - min(stamps) > CAMERA_SKEW_NS:
        return None
    associated = {}
    for role, frame in cameras.items():
        associated[role] = {}
        for side, rows in joints.items():
            row = min(rows, key=lambda row: abs(feedback_time(row) - frame.stamp), default=None)
            if row is None:
                return None
            delta = feedback_time(row) - frame.stamp
            if abs(delta) > JOINT_SKEW_NS:
                return None
            associated[role][side] = {**row, "feedback_minus_camera_ns": delta}
    return Sample(cameras, associated)


def receive(station, reader, serials, stop):
    histories = {role: deque(maxlen=16) for role in ROLES}
    last_anchor = 0
    next_bootstrap = 0
    startup_error = ""
    while not stop.is_set():
        latest = {}
        error = ""
        try:
            latest = read_cameras(serials)
        except OSError:
            error = startup_error or "等待现场三路 RGB-D 相机服务"
        except (TypeError, ValueError, KeyError) as exc:
            error = f"相机数据无效 · {exc}"
        if time.monotonic() >= next_bootstrap:
            next_bootstrap = time.monotonic() + 4
            try:
                ensure_capture_services()
                startup_error = ""
            except (OSError, RuntimeError) as exc:
                startup_error = str(exc)
                if not latest:
                    error = startup_error

        now = time.monotonic_ns()
        for role, frame in latest.items():
            history = histories[role]
            # An incomplete or empty depth pairing must not become a recorded RGB-D frame.
            if (0 <= now - frame.stamp <= FRESH_NS and frame.header["rgb_depth_pair_delta_us"] <= 33_334
                    and (not history or frame.stamp > history[-1].stamp) and frame.depth.any()):
                history.append(frame)
        for history in histories.values():
            while history and now - history[0].stamp > FRESH_NS:
                history.popleft()
        joints = reader.history()
        samples = []
        for anchor in histories["left_wrist"]:
            if last_anchor < anchor.stamp <= now - MATCH_WAIT_NS:
                sample = match(anchor, histories, joints)
                if sample is not None:
                    last_anchor = anchor.stamp
                    samples.append(sample)
        missing = [role for role in ROLES if not histories[role]]
        if reader.process.poll() is not None:
            error = "ROS 关节反馈进程已退出"
        elif not error and missing:
            error = "等待有效 RGB-D · " + "、".join({"left_wrist": "左腕", "right_wrist": "右腕", "chest": "胸前"}[r] for r in missing)
        elif not error and any(not rows or not 0 <= now - feedback_time(rows[-1]) <= FRESH_NS for rows in joints.values()):
            error = "等待左右从臂实测关节反馈 · 请检查遥操和 ROS"
        station.update(latest, samples, error)
        stop.wait(.012)
