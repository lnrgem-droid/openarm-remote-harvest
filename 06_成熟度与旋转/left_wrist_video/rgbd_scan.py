"""Record synchronized RGB-D and joint feedback, with individually saved keyframes."""
import argparse
import base64
from collections import deque
from contextlib import ExitStack, contextmanager
from dataclasses import dataclass
from datetime import datetime
from http.server import ThreadingHTTPServer
import json
import math
import os
from pathlib import Path
import queue
import re
import shutil
import signal
from tempfile import mkdtemp
import threading
import time
from uuid import uuid4

import cv2
import numpy as np

from rgbd_inputs import CAMERA_SKEW_NS, FRESH_NS, JOINT_SKEW_NS, ROLES, SIDES, SIZE, JointReader, Sample, receive
from depth_codec import compress
from scan import Handler, write_json


FPS = 30
GAP_NS = 1_000_000_000
PNG_FAST = [cv2.IMWRITE_PNG_COMPRESSION, 1]
JPEG_VIDEO = [cv2.IMWRITE_JPEG_QUALITY, 92]
MAX_PENDING_GROUPS = 48
MIN_FREE_BYTES = 2 * 1024**3
ROTATION_DISK = Path("/dev/disk/by-uuid/EXAMPLE-DISK")
ROTATION_FOLDER = "右臂菌棒旋转采集"


@contextmanager
def rotation_destination():
    """Keep writes on the selected external filesystem even if its mount path changes."""
    unavailable = "请在 Jetson 连接并挂载可写硬盘「DATA_DISK」后再开始录像"
    try:
        device = ROTATION_DISK.stat().st_rdev
    except OSError as exc:
        raise OSError(unavailable) from exc
    device_id = f"{os.major(device)}:{os.minor(device)}"
    for line in Path("/proc/self/mountinfo").read_text().splitlines():
        fields = line.split()
        if fields[2:4] != [device_id, "/"] or "rw" not in fields[5].split(","):
            continue
        mount = Path(re.sub(r"\\([0-7]{3})", lambda match: chr(int(match[1], 8)), fields[4]))
        try:
            fd = os.open(mount, os.O_RDONLY | os.O_DIRECTORY)
        except OSError:
            continue
        try:
            if os.fstat(fd).st_dev != device:
                continue
            pinned = Path(f"/proc/self/fd/{fd}") / ROTATION_FOLDER
            if pinned.is_symlink():
                raise OSError("DATA_DISK上的采集父文件夹是符号链接，请检查保存位置")
            pinned.mkdir(exist_ok=True)
            if not os.access(pinned, os.W_OK):
                raise OSError(unavailable)
            yield pinned, mount / ROTATION_FOLDER
            return
        finally:
            os.close(fd)
    raise OSError(unavailable)


def capture_date(console_ns):
    if type(console_ns) is int and 946684800_000_000_000 <= console_ns < 7258118400_000_000_000:
        return datetime.fromtimestamp(console_ns / 1e9).astimezone()
    return datetime.now().astimezone()


def save_png(path, image):
    if not cv2.imwrite(str(path), image, PNG_FAST):
        raise OSError(f"无法保存图片 {path.name}")


@dataclass(frozen=True)
class Recorded:
    sample: Sample
    index: int
    cameras: dict


class Clip:
    def __init__(self, output, first, console_ns, *, display_output=None):
        if not hasattr(cv2, "VIDEOWRITER_PROP_RAW_VIDEO"):
            raise OSError("当前 OpenCV 缺少 MJPEG 写入支持，请使用 Jetson 上的 lerobot 环境")
        output.mkdir(parents=True, exist_ok=True)
        if shutil.disk_usage(output).free < MIN_FREE_BYTES:
            raise OSError("录像盘剩余空间不足 2 GiB")
        date = capture_date(console_ns)
        token = f"{date:%H%M%S_%f}_{uuid4().hex[:8]}"
        subdir = Path(f"{date:%Y-%m-%d}_{token}") if display_output is not None else Path(f"{date:%Y-%m-%d}") / token
        self.folder = output / subdir
        self.display_folder = (display_output or output) / subdir
        self.folder.mkdir(parents=True)
        self.writers = {}
        self.depth_streams = {}
        self.timeline = None
        self.boot_id = Path("/proc/sys/kernel/random/boot_id").read_text().strip()
        self.info = {
            "schema_version": 2, "id": self.folder.name, "status": "recording", "fps": FPS,
            "console_started_realtime_ns": console_ns, "jetson_started_realtime_ns": time.time_ns(),
            "first_frame_host_monotonic_ns": first.stamp, "jetson_boot_id": self.boot_id,
            "frame_index": "frames.jsonl", "depth_unit": "mm", "invalid_depth": 0,
            "depth_format": "Zstandard-compressed independent u16le frames, pixel-aligned with RGB", "frame_index_base": 0,
            "max_camera_skew_ns": CAMERA_SKEW_NS, "max_joint_offset_ns": JOINT_SKEW_NS,
            "joint_names": {side: [f"openarm_{side}_joint{i}" for i in range(1, 8)] +
                            [f"openarm_{side}_finger_joint1"] for side in SIDES},
            "joint_position_units": ["rad"] * 7 + ["m"], "joint_source": "/follower/joint_states",
            "cameras": {role: {"serial": first.cameras[role].header["serial"],
                               "rgb_video": f"{role}_rgb.avi", "depth_file": f"depth_mm/{role}.u16le.zst"} for role in ROLES},
            "keyframes": [],
        }
        self.pending = queue.Queue(maxsize=MAX_PENDING_GROUPS)
        self.peak_pending = 1
        self.writer_ns = {"rgb_encode": 0, "depth_compress": 0, "output": 0}
        self.recent = deque(maxlen=30)
        self.lock = threading.Lock()
        self.is_ending = threading.Event()
        self.count = 0
        self.repeated = 0
        self.error = ""
        self.first_stamp = self.last_offered = first.stamp
        try:
            (self.folder / "depth_mm").mkdir()
            for role, files in self.info["cameras"].items():
                self.depth_streams[role] = (self.folder / files["depth_file"]).open("xb")
                # Write already encoded MJPEG packets. Every JPEG is a keyframe.
                writer = cv2.VideoWriter(
                    str(self.folder / files["rgb_video"]), cv2.CAP_FFMPEG,
                    cv2.VideoWriter_fourcc(*"MJPG"), FPS, SIZE,
                    [cv2.VIDEOWRITER_PROP_RAW_VIDEO, 1, cv2.VIDEOWRITER_PROP_KEY_INTERVAL, 1],
                )
                self.writers[role] = writer
                if not writer.isOpened():
                    raise OSError(f"无法创建 {role} 的 RGB 视频")
            self.timeline = (self.folder / "frames.jsonl").open("x", encoding="utf-8")
            write_json(self.folder / "session.json", self.info)
        except Exception:
            self.close_files()
            raise
        self.pending.put_nowait(first)
        self.worker = threading.Thread(target=self.write, name="rgbd-writer")
        self.worker.start()

    def offer(self, sample):
        if sample.stamp <= self.last_offered:
            return
        if sample.stamp - self.last_offered >= GAP_NS:
            raise RuntimeError("同步数据中断超过 1 秒")
        try:
            self.pending.put_nowait(sample)
        except queue.Full:
            self.peak_pending = MAX_PENDING_GROUPS
            raise RuntimeError(f"录像后台积压达到 {MAX_PENDING_GROUPS} 组，已停止接收新帧") from None
        self.peak_pending = max(self.peak_pending, self.pending.qsize())
        self.last_offered = sample.stamp

    def close_files(self):
        for writer in self.writers.values():
            writer.release()
        for stream in self.depth_streams.values():
            stream.close()
        if self.timeline is not None:
            self.timeline.close()

    def append(self, recorded, packets, repeat):
        started = time.perf_counter_ns()
        if self.count % FPS == 0 and shutil.disk_usage(self.folder).free < MIN_FREE_BYTES:
            raise OSError("录像盘剩余空间不足 2 GiB")
        for role in ROLES:
            self.writers[role].write(packets[role])
        row = {"frame_index": self.count, "video_time_s": self.count / FPS,
               "left_wrist_host_monotonic_ns": recorded.sample.stamp,
               "repeated_from": recorded.index if repeat else None, "cameras": recorded.cameras,
               "joints_by_camera": recorded.sample.joints}
        self.timeline.write(json.dumps(row, ensure_ascii=False, allow_nan=False, separators=(",", ":")) + "\n")
        self.timeline.flush()
        self.writer_ns["output"] += time.perf_counter_ns() - started
        with self.lock:
            self.count += 1
            if repeat:
                self.repeated += 1
            else:
                self.recent.append(recorded)

    def write(self):
        previous = previous_packets = None
        try:
            while not self.is_ending.is_set() or not self.pending.empty():
                try:
                    sample = self.pending.get(timeout=.08)
                except queue.Empty:
                    continue
                slot = round((sample.stamp - self.first_stamp) * FPS / 1e9)
                if slot < self.count:
                    continue
                while self.count < slot:
                    self.append(previous, previous_packets, repeat=True)
                packets = {}
                cameras = {}
                for role, frame in sample.cameras.items():
                    started = time.perf_counter_ns()
                    bgr = cv2.cvtColor(frame.rgb, cv2.COLOR_RGB2BGR)
                    ok, jpeg = cv2.imencode(".jpg", bgr, JPEG_VIDEO)
                    if not ok:
                        raise OSError(f"无法编码 {role} 的 RGB 画面")
                    packets[role] = jpeg.reshape(1, -1)
                    self.writer_ns["rgb_encode"] += time.perf_counter_ns() - started

                    started = time.perf_counter_ns()
                    depth = compress(frame.depth)
                    self.writer_ns["depth_compress"] += time.perf_counter_ns() - started

                    started = time.perf_counter_ns()
                    stream = self.depth_streams[role]
                    offset = stream.tell()
                    stream.write(depth)
                    self.writer_ns["output"] += time.perf_counter_ns() - started
                    cameras[role] = {**frame.header, "depth_file": self.info["cameras"][role]["depth_file"],
                                     "depth_offset_bytes": offset, "depth_nbytes": len(depth)}
                previous = Recorded(sample, slot, cameras)
                previous_packets = packets
                self.append(previous, packets, repeat=False)
        except Exception as exc:
            self.error = f"写盘失败 · {exc}"
        finally:
            try:
                self.close_files()
            except OSError as exc:
                self.error = self.error or f"写盘收尾失败 · {exc}"

    def preview(self):
        with self.lock:
            return self.count, self.recent[-1] if self.recent else None

    def mark(self, token, angle, console_ns):
        with self.lock:
            recorded = next((row for row in reversed(self.recent) if str(row.sample.stamp) == token), None)
        if recorded is None or time.monotonic_ns() - recorded.sample.stamp > 1_400_000_000:
            raise ValueError("该预览帧已过期，请等待下一组画面")
        marks = self.info["keyframes"]
        if any(row["video_frame_index"] == recorded.index for row in marks):
            raise ValueError("这一帧已经保存，请等待下一帧")
        key = f"key_{len(marks) + 1:03d}"
        parent = self.folder / "keyframes"
        parent.mkdir(exist_ok=True)
        stage = Path(mkdtemp(prefix=f".{key}-", dir=parent))
        frame_details = {"video_frame_index": recorded.index, "video_time_s": recorded.index / FPS,
                         "manual_angle_deg": angle, "console_marked_realtime_ns": console_ns,
                         "left_wrist_host_monotonic_ns": recorded.sample.stamp, "jetson_boot_id": self.boot_id,
                         "cameras": {}}
        try:
            for role, frame in recorded.sample.cameras.items():
                rgb = f"{role}_rgb.png"
                depth = f"{role}_depth_mm.png"
                save_png(stage / rgb, cv2.cvtColor(frame.rgb, cv2.COLOR_RGB2BGR))
                save_png(stage / depth, frame.depth)
                frame_details["cameras"][role] = {**recorded.cameras[role], "rgb_snapshot": rgb,
                                                          "depth_snapshot": depth}
            write_json(stage / "frame.json", frame_details)
            write_json(stage / "joints.json", {
                "video_frame_index": recorded.index, "video_time_s": recorded.index / FPS,
                "joint_source": self.info["joint_source"], "joint_names": self.info["joint_names"],
                "joint_position_units": self.info["joint_position_units"],
                "joints_by_camera": recorded.sample.joints,
            })
            stage.rename(parent / key)
        finally:
            if stage.exists():
                shutil.rmtree(stage)
        marks.append({"path": f"keyframes/{key}", "video_frame_index": recorded.index,
                      "video_time_s": recorded.index / FPS, "manual_angle_deg": angle})
        write_json(self.folder / "session.json", self.info)
        return f"已保存 {key} · 第 {recorded.index} 帧 · 视频 {recorded.index / FPS:.2f} 秒"

    def finish(self, reason):
        self.is_ending.set()
        self.worker.join()
        errors = [text for text in (reason, self.error) if text]
        for role, files in self.info["cameras"].items():
            video = cv2.VideoCapture(str(self.folder / files["rgb_video"]))
            try:
                if self.count == 0 or int(video.get(cv2.CAP_PROP_FRAME_COUNT)) != self.count or not video.read()[0]:
                    errors.append(f"{role} RGB 视频帧数或可读性校验失败")
            finally:
                video.release()
        self.info.update(status="interrupted" if errors else "complete", error=" · ".join(dict.fromkeys(errors)),
                         jetson_ended_realtime_ns=time.time_ns(), video_frames=self.count,
                         duration_s=self.count / FPS, repeated_frames=self.repeated,
                         writer_stats={"peak_pending_groups": self.peak_pending, "pending_limit_groups": MAX_PENDING_GROUPS,
                                       "seconds": {stage: round(ns / 1e9, 3) for stage, ns in self.writer_ns.items()}})
        write_json(self.folder / "session.json", self.info)
        result = "录像中断 · " + self.info["error"] if errors else "已保存三路录像、深度与关节数据"
        return f"{result} · {len(self.info['keyframes'])} 组关键帧 · {self.display_folder}"


class Station:
    def __init__(self, output):
        self.output = output
        self.lock = threading.Lock()
        self.clip = self.sample = None
        self.storage = None
        self.images = {}
        self.message = self.source_error = ""

    def finish(self, reason=""):
        clip, self.clip = self.clip, None
        if clip is not None:
            try:
                self.message = clip.finish(reason)
            except (OSError, cv2.error) as exc:
                self.message = f"录像收尾失败 · {exc} · {clip.display_folder}"
            finally:
                self.storage.close()
                self.storage = None

    def update(self, images, samples, error):
        with self.lock:
            self.images = images
            self.source_error = error
            if samples:
                self.sample = samples[-1]
            if self.clip:
                try:
                    if self.clip.error:
                        self.finish()
                        return
                    for sample in samples:
                        self.clip.offer(sample)
                    if time.monotonic_ns() - self.clip.last_offered >= GAP_NS:
                        self.finish(error or "三路 RGB-D 或关节同步数据中断超过 1 秒")
                except RuntimeError as exc:
                    self.finish(str(exc))

    def ready(self):
        return self.sample is not None and 0 <= time.monotonic_ns() - self.sample.stamp <= FRESH_NS and not self.source_error

    def preview(self):
        with self.lock:
            clip = self.clip
            count, recorded = clip.preview() if clip else (0, None)
            images = recorded.sample.cameras if recorded else self.images
            markable = recorded and time.monotonic_ns() - recorded.sample.stamp <= FRESH_NS
            result = {"session": clip.info["id"] if clip else None, "duration": count / FPS,
                      "marks": len(clip.info["keyframes"]) if clip else 0, "ready": self.ready(),
                      "message": self.message, "source_error": self.source_error,
                      "token": str(recorded.sample.stamp) if markable else None, "image": None}
        if images:
            tiles = [cv2.resize(cv2.cvtColor(images[role].rgb, cv2.COLOR_RGB2BGR), (320, 240),
                                interpolation=cv2.INTER_AREA) if role in images else np.zeros((240, 320, 3), np.uint8)
                     for role in ROLES]
            ok, jpg = cv2.imencode(".jpg", cv2.hconcat(tiles), [cv2.IMWRITE_JPEG_QUALITY, 75])
            if not ok:
                raise OSError("三路预览编码失败")
            result["image"] = base64.b64encode(jpg).decode("ascii")
        return result

    def action(self, name, data):
        with self.lock:
            if name == "start":
                if self.clip is not None or not self.ready():
                    raise ValueError(self.source_error or "需要三路 RGB-D 和左右从臂实测反馈，且当前无录像")
                with ExitStack() as storage:
                    if self.output is None:
                        output, display_output = storage.enter_context(rotation_destination())
                    else:
                        output, display_output = self.output, None
                    self.clip = Clip(output, self.sample, data.get("console_realtime_ns"), display_output=display_output)
                    self.storage = storage.pop_all()
                self.message = "三路录像中"
            elif self.clip is None or self.clip.info["id"] != data.get("session"):
                raise ValueError("这段录像已结束，请查看当前状态")
            elif name == "stop":
                self.finish()
            else:
                angle = data.get("angle")
                if angle is not None and (type(angle) not in (int, float) or (type(angle) is float and not math.isfinite(angle))):
                    raise ValueError("角度请填数字或留空")
                self.message = self.clip.mark(data.get("token"), angle, data.get("console_realtime_ns"))
            return {"message": self.message}


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--capture-dir", type=Path, default=Path.home() / "dev/calibration_followup/capture")
    parser.add_argument("--output", type=Path, help="显式指定其他输出目录；默认使用DATA_DISK")
    parser.add_argument("--port", type=int, default=8767)
    args = parser.parse_args()
    cv2.setNumThreads(1)
    config = json.loads((args.capture_dir / "config.json").read_text())
    serials = {role: config["cameras"][role] for role in ROLES}
    station = Station(args.output)
    stop = threading.Event()
    for signum in (signal.SIGTERM, signal.SIGHUP, signal.SIGINT):
        signal.signal(signum, lambda *_: stop.set())
    with ThreadingHTTPServer(("127.0.0.1", args.port), Handler) as server:
        server.station = station
        reader = JointReader(args.capture_dir)

        def read_inputs():
            try:
                receive(station, reader, serials, stop)
            except Exception as exc:
                with station.lock:
                    station.source_error = f"采集输入中断 · {exc}"
                    station.finish(station.source_error)
                raise

        worker = threading.Thread(target=read_inputs, name="rgbd-input")
        worker.start()
        print(f"三路 RGB-D 和关节录像 · http://127.0.0.1:{args.port} · "
              f"{args.output or 'DATA_DISK / ' + ROTATION_FOLDER}", flush=True)
        server.timeout = .25
        try:
            while not stop.is_set():
                server.handle_request()
        finally:
            stop.set()
            worker.join()
            with station.lock:
                station.finish("录像服务已关闭")
            reader.close()


if __name__ == "__main__":
    main()
