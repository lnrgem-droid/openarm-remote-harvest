"""Maturity videos with a shared frame index, metric depth and one initial pose."""
from collections import deque
from concurrent.futures import ThreadPoolExecutor
from contextlib import ExitStack
from dataclasses import dataclass
from datetime import datetime
import json
from pathlib import Path
import queue
import shutil
from tempfile import mkdtemp
import threading
import time
from uuid import uuid4

import ctypes as C

import cv2
import numpy as np

from depth_codec import compress, read_depth
from rgbd_inputs import CAMERA_SKEW_NS, JOINT_SKEW_NS, SIZE

FPS = 30
GAP_NS = 1_000_000_000
MARK_MAX_AGE_NS = 1_000_000_000
MAX_PENDING = 48
MIN_FREE = 2 * 1024**3
NEAR, FAR = 150, 1500
RAW_MJPEG = hasattr(cv2, "VIDEOWRITER_PROP_RAW_VIDEO")


def write_json(path, value):
    stage = path.with_suffix(".tmp")
    stage.write_text(json.dumps(value, indent=2, ensure_ascii=False, allow_nan=False) + "\n", encoding="utf-8")
    stage.replace(path)


def palette(depth):
    levels = cv2.subtract(depth, NEAR)
    return cv2.applyColorMap(cv2.convertScaleAbs(levels, alpha=255 / (FAR - NEAR)), cv2.COLORMAP_JET)


try:
    _blend = C.CDLL(str(Path(__file__).with_name("blend.so").resolve())).blend_depth
except OSError:
    _blend = None
else:
    _blend.argtypes = [C.c_void_p] * 4 + [C.c_size_t]
    _blend.restype = None
    _palette = palette(np.arange(65536, dtype=np.uint16).reshape(256, 256))


def overlay(bgr, depth):
    if (_blend and bgr.dtype == np.uint8 and depth.dtype == np.uint16
            and depth.ndim == 2 and bgr.shape == depth.shape + (3,)
            and bgr.flags.c_contiguous and depth.flags.c_contiguous):
        out = np.empty_like(bgr)
        _blend(bgr.ctypes.data, depth.ctypes.data, _palette.ctypes.data, out.ctypes.data, depth.size)
        return out
    colors = palette(depth)
    blended = cv2.addWeighted(bgr, .5, colors, .5, 0)
    cv2.copyTo(bgr, cv2.compare(depth, 0, cv2.CMP_EQ), blended)
    return blended


def open_video(path):
    codec = cv2.VideoWriter_fourcc(*"MJPG")
    if RAW_MJPEG:
        # Jetson can mux pre-encoded frames, so filling a short gap costs no extra JPEG encodes.
        video = cv2.VideoWriter(str(path), cv2.CAP_FFMPEG, codec, FPS, SIZE,
                                [cv2.VIDEOWRITER_PROP_RAW_VIDEO, 1, cv2.VIDEOWRITER_PROP_KEY_INTERVAL, 1])
    else:
        video = cv2.VideoWriter(str(path), codec, FPS, SIZE)
    if not video.isOpened():
        raise OSError(f"无法创建视频 {path.name}")
    return video


def encode_frame(frame):
    bgr = cv2.cvtColor(frame.rgb, cv2.COLOR_RGB2BGR)
    views = {"rgb": bgr, "rgbd": overlay(bgr, frame.depth)}
    if RAW_MJPEG:
        for kind, image in views.items():
            ok, packet = cv2.imencode(".jpg", image, [cv2.IMWRITE_JPEG_QUALITY, 92])
            if not ok:
                raise OSError("视频编码失败")
            views[kind] = packet.reshape(1, -1)
    return views, compress(frame.depth)


@dataclass(frozen=True)
class Recorded:
    index: int
    frames: dict
    cameras: dict
    odom: dict | None = None

    @property
    def stamp(self):
        return self.frames["chest"].stamp


def next_slot(previous, frame, scheduled, start_stamp):
    """Use capture intervals, not fluctuating USB delivery latency, for cadence."""
    if previous is None:
        return 0
    before = previous.header.get("rgb_device_timestamp_us")
    stamp = frame.header.get("rgb_device_timestamp_us")
    if before is not None and stamp is not None and 0 < stamp - before < GAP_NS // 1000:
        return scheduled + max(1, round((stamp - before) * FPS / 1e6))
    return max(scheduled + 1, round((frame.stamp - start_stamp) * FPS / 1e9))


class Clip:
    def __init__(self, root, display_root, first, pose, shutter_ms, odom=None):
        self.odom = odom
        self.with_odom = 0
        if shutil.disk_usage(root).free < MIN_FREE:
            raise OSError("录像盘可用空间不足 2 GiB")
        date = datetime.fromtimestamp(shutter_ms / 1000).astimezone()
        name = date.strftime("%Y-%m-%d_%H%M%S_%f_") + uuid4().hex[:8]
        self.folder, self.display = root / name, display_root / name
        self.roles = tuple(first)
        self.pose = pose
        self.start_stamp = self.last_stamp = first["chest"].stamp
        self.info = {
            "schema": "maturity_video_v1", "id": name, "status": "recording",
            "console_started_ms": shutter_ms, "jetson_started_realtime_ns": time.time_ns(),
            "jetson_boot_id": Path("/proc/sys/kernel/random/boot_id").read_text().strip(),
            "first_frame_host_monotonic_ns": self.start_stamp,
            "frame_index": "frames.jsonl", "frame_index_base": 0, "fps": FPS, "codec": "MJPEG",
            "width": SIZE[0], "height": SIZE[1], "joint_mode": "fixed_at_start",
            "initial_joints": "initial_joints.json", "max_initial_joint_skew_ns": JOINT_SKEW_NS,
            "max_camera_skew_ns": CAMERA_SKEW_NS, "depth_unit": "mm", "invalid_depth": 0,
            "depth_format": "aligned uint16 LE, independent Zstandard blocks",
            "rgbd_overlay": {"palette": "JET", "near_mm": NEAR, "far_mm": FAR, "alpha": .5},
            "cameras": {role: {"serial": frame.header["serial"], "rgb_video": f"{role}_rgb.avi",
                               "rgbd_video": f"{role}_rgbd.avi", "depth_file": f"depth_mm/{role}.u16le.zst"}
                        for role, frame in first.items()},
            "keyframes": [],
        }
        self.pending = queue.Queue(maxsize=MAX_PENDING)
        self.recent = deque(maxlen=FPS + 3)
        self.lock = threading.Lock()
        self.ending = threading.Event()
        self.count = self.repeated = self.peak = 0
        self.timing = {role: {"intervals_over_50ms": 0, "max_interval_us": 0,
                              "timestamp_samples": 0} for role in self.roles}
        self.error = ""
        self.videos, self.depth = {}, {}
        self.files = ExitStack()
        self.folder.mkdir()
        try:
            (self.folder / "depth_mm").mkdir()
            for role, files in self.info["cameras"].items():
                self.depth[role] = self.files.enter_context((self.folder / files["depth_file"]).open("xb", buffering=1024 * 1024))
                for kind in ("rgb", "rgbd"):
                    video = open_video(self.folder / files[kind + "_video"])
                    self.files.callback(video.release)
                    self.videos[role, kind] = video
            self.timeline = self.files.enter_context((self.folder / "frames.jsonl").open("x", encoding="utf-8"))
            write_json(self.folder / "initial_joints.json", self.pose)
            write_json(self.folder / "session.json", self.info)
            self.pending.put_nowait(first)
            self.worker = threading.Thread(target=self.write, name="maturity-writer")
            self.worker.start()
        except Exception:
            self.files.close()
            shutil.rmtree(self.folder, ignore_errors=True)  # only this new, never-started clip
            raise

    def offer(self, frames):
        stamp = frames["chest"].stamp
        if stamp <= self.last_stamp:
            return
        if stamp - self.last_stamp >= GAP_NS:
            raise RuntimeError("RGB-D 画面中断超过 1 秒")
        try:
            self.pending.put_nowait(frames)
        except queue.Full:
            raise RuntimeError("录像写入积压，已停止接收新帧") from None
        self.last_stamp = stamp
        self.peak = max(self.peak, self.pending.qsize())

    def append(self, recorded, packets, repeat):
        if self.count % FPS == 0 and shutil.disk_usage(self.folder).free < MIN_FREE:
            raise OSError("录像盘可用空间不足 2 GiB")
        for key, video in self.videos.items():
            video.write(packets[key])
        row = {"frame_index": self.count, "video_time_s": self.count / FPS,
               "chest_host_monotonic_ns": recorded.stamp, "repeated_from": recorded.index if repeat else None,
               "joints_file": "initial_joints.json", "cameras": recorded.cameras}
        row["chassis_odom"] = recorded.odom
        if not repeat and recorded.odom is not None:
            self.with_odom += 1
        self.timeline.write(json.dumps(row, ensure_ascii=False, allow_nan=False, separators=(",", ":")) + "\n")
        if (self.count + 1) % 15 == 0:
            self.timeline.flush()
        with self.lock:
            self.count += 1
            if repeat:
                self.repeated += 1
            else:
                for role, camera in recorded.cameras.items():
                    timestamp = camera.get("rgb_device_timestamp_us")
                    if timestamp is None:
                        continue
                    stats = self.timing[role]
                    stats["timestamp_samples"] += 1
                    if self.recent:
                        last = self.recent[-1].cameras[role].get("rgb_device_timestamp_us")
                        if last is not None:
                            interval = timestamp - last
                            stats["max_interval_us"] = max(stats["max_interval_us"], interval)
                            stats["intervals_over_50ms"] += int(interval > 50_000)
                self.recent.append(recorded)

    def write(self):
        # Overlap JPEG / depth encoding for the next samples with ordered file writes.
        # The bounded window retains only a few extra frames even on a slow disk.
        previous = packets = None
        scheduled = -1
        prev_chest = None
        inflight = deque()
        try:
            with self.files, ThreadPoolExecutor(max_workers=3, thread_name_prefix="encode") as pool:
                while inflight or not self.ending.is_set() or not self.pending.empty():
                    while len(inflight) < 3:
                        try:
                            frames = self.pending.get(timeout=0 if inflight else .05)
                        except queue.Empty:
                            break
                        chest = frames["chest"]
                        slot = next_slot(prev_chest, chest, scheduled, self.start_stamp)
                        prev_chest = chest
                        scheduled = slot
                        jobs = {role: pool.submit(encode_frame, frames[role]) for role in self.roles}
                        inflight.append((slot, frames, jobs))
                    if not inflight:
                        continue
                    slot, frames, jobs = inflight.popleft()
                    while self.count < slot:
                        self.append(previous, packets, True)
                    cameras, packets = {}, {}
                    for role, future in jobs.items():
                        views, block = future.result()
                        packets.update({(role, k): image for k, image in views.items()})
                        stream = self.depth[role]
                        offset = stream.tell()
                        stream.write(block)
                        cameras[role] = dict(frames[role].header, depth_offset_bytes=offset,
                                             depth_nbytes=len(block), depth_file=self.info["cameras"][role]["depth_file"])
                    odom = self.odom.at(frames["chest"].stamp) if self.odom else None
                    previous = Recorded(slot, frames, cameras, odom)
                    self.append(previous, packets, False)
        except Exception as exc:
            self.error = f"录像写入失败 · {exc}"

    def preview(self):
        with self.lock:
            return self.count, self.recent[-1] if self.recent else None

    def mark(self, token, shutter_ms):
        with self.lock:
            row = next((r for r in reversed(self.recent) if str(r.stamp) == token), None)
        if row is None or not 0 <= time.monotonic_ns() - row.stamp <= MARK_MAX_AGE_NS:
            raise ValueError("预览帧已过期，请等新画面再保存")
        marks = self.info["keyframes"]
        if any(m["video_frame_index"] == row.index for m in marks):
            raise ValueError("这帧已经保存，请等待新画面")
        key = f"key_{len(marks) + 1:03d}"
        parent = self.folder / "keyframes"
        parent.mkdir(exist_ok=True)
        stage = Path(mkdtemp(prefix=f".{key}-", dir=parent))
        record = {"path": f"keyframes/{key}", "video_frame_index": row.index,
                  "video_time_s": row.index / FPS, "console_marked_ms": shutter_ms}
        details = dict(record, session=self.folder.name, cameras={}, joints_file="joints.json",
                       joint_mode="fixed_at_start", chassis_odom=row.odom)
        try:
            for role, frame in row.frames.items():
                rgb = cv2.cvtColor(frame.rgb, cv2.COLOR_RGB2BGR)
                camera = details["cameras"][role] = dict(row.cameras[role])
                for kind, image in (("rgb", rgb), ("depth_mm", frame.depth), ("rgbd", overlay(rgb, frame.depth))):
                    filename = f"{role}_{kind}.png"
                    if not cv2.imwrite(str(stage / filename), image, [cv2.IMWRITE_PNG_COMPRESSION, 1]):
                        raise OSError("无法写入关键帧 " + filename)
                    camera[kind + "_snapshot"] = filename
            write_json(stage / "frame.json", details)
            write_json(stage / "joints.json", self.pose)
            stage.rename(parent / key)
        finally:
            if stage.exists():
                shutil.rmtree(stage)
        marks.append(record)
        write_json(self.folder / "session.json", self.info)
        return f"已保存第 {len(marks)} 组关键帧 · 视频 {row.index / FPS:.2f} 秒 · 帧号 {row.index}"

    def finish(self, reason=""):
        self.ending.set()
        self.worker.join()
        errors = [e for e in (reason, self.error) if e]
        for role, files in self.info["cameras"].items():
            if self.recent:
                try:
                    read_depth(self.folder, self.recent[-1].cameras[role])
                except (ValueError, OSError) as exc:
                    errors.append(f"{role} 深度读取失败 · {exc}")
            for kind in ("rgb", "rgbd"):
                path = self.folder / files[kind + "_video"]
                video = cv2.VideoCapture(str(path))
                try:
                    if self.count == 0 or int(video.get(cv2.CAP_PROP_FRAME_COUNT)) != self.count or not video.read()[0]:
                        errors.append(f"{path.name} 帧数或可读性校验失败")
                finally:
                    video.release()
        self.info.update(status="interrupted" if errors else "complete", error=" · ".join(dict.fromkeys(errors)),
                         video_frames=self.count, captured_groups=self.count - self.repeated,
                         duration_s=self.count / FPS, repeated_frames=self.repeated,
                         jetson_ended_realtime_ns=time.time_ns(), peak_pending_groups=self.peak,
                         camera_timing=self.timing, groups_with_chassis_odom=self.with_odom)
        write_json(self.folder / "session.json", self.info)
        return self.info
