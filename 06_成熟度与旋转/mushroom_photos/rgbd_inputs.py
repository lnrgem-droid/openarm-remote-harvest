"""Read the production camera snapshots and the existing Humble feedback reader."""
from collections import deque
from dataclasses import dataclass
import fcntl
import json
import math
import os
from pathlib import Path
import socket
import subprocess
import threading

import numpy as np


HOME = Path.home()
RUNTIME = HOME / "openarm-rgbd-runtime"
CAMERA_SOCKET = RUNTIME / "maturity-frames.sock"
CAMERA_LOCK = Path("/tmp/openarm-rgbd-camera-service.lock")
ROLES = ("chest", "left_wrist", "right_wrist")
SIDES = ("left", "right")
SIZE = (640, 480)
FRESH_NS = 350_000_000
CAMERA_SKEW_NS = 65_000_000
JOINT_SKEW_NS = 100_000_000


@dataclass(frozen=True)
class RGBD:
    header: dict
    rgb: np.ndarray
    depth: np.ndarray

    @property
    def stamp(self):
        return self.header["host_monotonic_ns"]


def read_cameras(serials):
    with socket.socket(socket.AF_UNIX) as peer:
        peer.settimeout(.35)
        peer.connect(str(CAMERA_SOCKET))
        with peer.makefile("rb") as stream:
            headers = json.loads(stream.readline(32_768))
            frames = {}
            if not isinstance(headers, list):
                raise ValueError("无效相机帧头")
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


def open_source(stack, capture_dir, serials):
    """Use the local paired RGB-D socket if the field camera service owns USB."""
    handle = stack.enter_context(CAMERA_LOCK.open("a"))
    try:
        fcntl.flock(handle, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except BlockingIOError:
        return lambda: read_cameras(serials), "相机服务"

    from camera_feed import start_feed
    return start_feed(stack, capture_dir, serials), "相机直连"


def feedback_time(row):
    return row["drive_sample_ns"] if "drive_sample_ns" in row else row["host_monotonic_ns"]


class JointReader:
    def __init__(self, capture_dir):
        self.rows = {side: deque(maxlen=180) for side in SIDES}
        self.lock = threading.Lock()
        env = {key: val for key, val in os.environ.items() if key not in ("PYTHONPATH", "PYTHONHOME", "LD_LIBRARY_PATH")}
        env.setdefault("ROS_LOCALHOST_ONLY", "1")
        self.process = subprocess.Popen(
            ["bash", "-c", 'source /opt/ros/humble/setup.bash && exec /usr/bin/python3 -B "$1" "$2"',
             "maturity-joints", str(capture_dir / "ros_reader.py"), str(capture_dir / "config.json")],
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


def usable(frame, now):
    return (0 <= now - frame.stamp <= FRESH_NS
            and frame.rgb.shape == (480, 640, 3) and frame.rgb.dtype == np.uint8
            and frame.depth.shape == (480, 640) and frame.depth.dtype == np.dtype("<u2")
            and frame.header.get("depth_scale_mm_per_unit") == 1
            and 0 <= frame.header.get("rgb_depth_pair_delta_us", -1) <= 33_334
            and frame.depth.any())


def select(frames, roles, now):
    names = {"chest": "胸前", "left_wrist": "左腕", "right_wrist": "右腕"}
    missing = [names[r] for r in roles if r not in frames or not 0 <= now - frames[r].stamp <= FRESH_NS]
    if missing:
        raise ValueError("等待有效 RGB-D 画面 · " + "、".join(missing))
    selected = {r: frames[r] for r in roles}
    times = [f.stamp for f in selected.values()]
    if max(times) - min(times) > CAMERA_SKEW_NS:
        raise ValueError("等待三路相机同步")
    return selected


def initial_pose(frames, histories, now):
    """Freeze one measured pose for the whole clip, aligned to its first chest frame."""
    anchor = frames["chest"].stamp
    pose = {}
    for side, label in (("left", "左"), ("right", "右")):
        rows = histories.get(side, ())
        row = min(rows, key=lambda r: abs(feedback_time(r) - anchor), default=None)
        if (row is None or not 0 <= now - feedback_time(row) <= FRESH_NS
                or any(abs(feedback_time(row) - f.stamp) > JOINT_SKEW_NS for f in frames.values())):
            raise ValueError(f"等待{label}从臂初始关节反馈，请检查 ROS 和从臂状态")
        pos = row.get("position")
        if (not isinstance(pos, (list, tuple)) or len(pos) != 8
                or not all(type(x) in (int, float) and math.isfinite(x) for x in pos)):
            raise ValueError(f"{label}从臂的关节坐标无效")
        pose[side] = {"position": list(pos), "sample_monotonic_ns": feedback_time(row),
                      "feedback_minus_chest_ns": feedback_time(row) - anchor,
                      "ros_stamp_ns": row.get("ros_stamp_ns"),
                      "names": [f"openarm_{side}_joint{i}" for i in range(1, 8)]
                               + [f"openarm_{side}_finger_joint1"]}
    return {"mode": "fixed_at_start", "source": "/follower/joint_states",
            "reference_frame_index": 0, "chest_host_monotonic_ns": anchor,
            "position_units": ["rad"] * 7 + ["m"], "arms": pose}


class OdomReader:
    """Pair by Jetson receipt clock. Absent/stale feedback is never interpreted as zero."""
    def __init__(self):
        self.rows = deque(maxlen=300)
        self.lock = threading.Lock()
        env = {key: val for key, val in os.environ.items() if key not in ("PYTHONPATH", "PYTHONHOME", "LD_LIBRARY_PATH")}
        env.setdefault("ROS_LOCALHOST_ONLY", "1")
        self.process = subprocess.Popen(
            ["bash", "-c", 'source /opt/ros/humble/setup.bash && exec /usr/bin/python3 -B "$1"',
             "maturity-odometry", str(Path(__file__).with_name("odom_reader.py").resolve())],
            stdout=subprocess.PIPE, text=True, encoding="utf-8", errors="replace", env=env, start_new_session=True)
        self.thread = threading.Thread(target=self.read, daemon=True)
        self.thread.start()

    def read(self):
        for line in self.process.stdout:
            try:
                row = json.loads(line)
                if row.get("type") == "odom" and type(row.get("received_ns")) is int:
                    with self.lock:
                        self.rows.append(row)
            except (ValueError, AttributeError):
                pass

    def at(self, stamp):
        with self.lock:
            for row in reversed(self.rows):
                age = stamp - row["received_ns"]
                if age >= 0:
                    return dict(row, age_ms=age / 1e6) if age <= 150_000_000 else None
        return None

    def close(self):
        JointReader.close(self)
