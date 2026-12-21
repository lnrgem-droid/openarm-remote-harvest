"""Jetson worker. Commands and compressed previews travel over an SSH stdio pipe."""
import base64
from collections import deque
from contextlib import contextmanager
from datetime import datetime
import fcntl
import json
import os
from pathlib import Path
import shutil
import socket
import subprocess
import sys
import tempfile
import time
import uuid

import cv2
import numpy as np

from maturity_frame_socket import SOCKET
from maturity_groups import log_folder

ROLES = ("left_wrist", "right_wrist", "chest")
ROOT = Path.home() / "dev/openarm-rgbd-preview"
DISK = Path("/dev/disk/by-uuid/EXAMPLE-DISK")
DATA = "蘑菇成熟度数据"
NEAR, FAR = 150, 1500
MAX_SKEW_MS = 65


def start_camera_service():
    runtime = SOCKET.parent
    runtime.mkdir(exist_ok=True)
    with (runtime / "startup.lock").open("a") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX)
        # Match the daily launcher's service process, including during recovery.
        script = ROOT / "scripts/jetson_orbbec_rgbd_service.py"
        pattern = "^/home/nvidia/miniconda3/envs/lerobot/bin/python " + str(script) + " "
        if subprocess.run(["pgrep", "-f", pattern], stdout=subprocess.DEVNULL).returncode == 1:
            with (runtime / "camera-service.log").open("ab") as log:
                proc = subprocess.Popen([str(ROOT / "scripts/start_jetson_rgbd_service.sh")],
                                        cwd=runtime, stdin=subprocess.DEVNULL, stdout=log,
                                        stderr=log, start_new_session=True)
            (runtime / "camera-service.pid").write_text(str(proc.pid) + "\n")


def read_frames():
    with socket.socket(socket.AF_UNIX) as sock:
        sock.settimeout(3)
        sock.connect(str(SOCKET))
        with sock.makefile("rb") as stream:
            headers = json.loads(stream.readline(32_768))
            frames = {}
            for h in headers:
                role = h["role"]
                size = h["width"] * h["height"]
                if (role not in ROLES or not 0 < size <= 1920 * 1080 or
                    h["aligned_depth_to_rgb"] is not True or h["depth_unit"] != "mm"
                    or h["depth_scale_mm_per_unit"] != 1):
                    raise ValueError("相机帧格式或深度单位不匹配")
                rgb = np.frombuffer(stream.read(size * 3), np.uint8).reshape(h["height"], h["width"], 3)
                depth = np.frombuffer(stream.read(size * 2), "<u2").reshape(rgb.shape[:2])
                frames[role] = (h, rgb, depth)
    return frames


def disk_mount():
    try:
        dev = DISK.stat().st_rdev
        device_id = f"{os.major(dev)}:{os.minor(dev)}"
        for line in Path("/proc/self/mountinfo").read_text().splitlines():
            fields = line.split()
            if fields[2] == device_id and fields[3] == "/" and "rw" in fields[5].split(","):
                mount = Path(fields[4].replace(r"\040", " ").replace(r"\134", "\\"))
                if mount.stat().st_dev == dev and os.access(mount, os.W_OK):
                    return mount
    except OSError:
        pass
    raise ValueError("请连接并挂载 Jetson 采集硬盘「DATA_DISK」，确认可写")


@contextmanager
def mounted_directory():
    mount = disk_mount()
    fd = os.open(mount, os.O_RDONLY | os.O_DIRECTORY)
    try:
        if os.fstat(fd).st_dev != DISK.stat().st_rdev:
            raise ValueError("硬盘挂载已改变，请重新连接")
        yield mount, Path(f"/proc/self/fd/{fd}")  # keep the target on this filesystem
    finally:
        os.close(fd)


def depth_views(rgb_bgr, depth):
    levels = np.uint8((np.clip(depth, NEAR, FAR).astype(np.float32) - NEAR) * (255 / (FAR - NEAR)))
    colors = cv2.applyColorMap(levels, cv2.COLORMAP_JET)
    colors[depth == 0] = 0
    overlay = cv2.addWeighted(rgb_bgr, .5, colors, .5, 0)
    overlay[depth == 0] = rgb_bgr[depth == 0]
    return colors, overlay


def group_status(frames):
    if set(frames) != set(ROLES):
        return None, "等待三路相机画面"
    if any(not depth.any() for _, _, depth in frames.values()):
        return None, "有相机未测得有效深度"
    times = [h["host_monotonic_ns"] for h, _, _ in frames.values()]
    skew = (max(times) - min(times)) / 1e6
    if skew > MAX_SKEW_MS:
        return skew, "三路帧时间差过大，等待下一组"
    return skew, ""


def preview(frames, mode):
    sheet = np.zeros((480, 960, 3), np.uint8)
    for i, role in enumerate(ROLES):
        if role not in frames:
            continue
        _, rgb, depth = frames[role]
        small = cv2.resize(rgb, (320, 240), interpolation=cv2.INTER_AREA)
        bgr = cv2.cvtColor(small, cv2.COLOR_RGB2BGR)
        depth = cv2.resize(depth, (320, 240), interpolation=cv2.INTER_NEAREST)
        colors, overlay = depth_views(bgr, depth)
        col = slice(i*320, (i+1)*320)
        sheet[:240, col] = bgr
        sheet[240:, col] = overlay if mode == "overlay" else colors
    ok, jpg = cv2.imencode(".jpg", sheet, [cv2.IMWRITE_JPEG_QUALITY, 76])
    if not ok:
        raise ValueError("预览编码失败")
    return base64.b64encode(jpg).decode()


def write_bytes(path, payload):
    with path.open("xb") as out:
        out.write(payload)
        out.flush()
        os.fsync(out.fileno())


def save_group(frames, log_id, maturity, clicked_at):
    skew, reason = group_status(frames)
    if reason:
        raise ValueError(reason)
    captured = datetime.fromtimestamp(min(h["host_realtime_ns"] for h, _, _ in frames.values()) / 1e9).astimezone()
    clicked = datetime.fromisoformat(clicked_at)
    if clicked.tzinfo is None:
        raise ValueError("采集时间缺少时区")
    name = clicked.strftime("%Y-%m-%d_%H%M%S_%f_") + uuid.uuid4().hex[:10]
    subdir = Path(DATA) / log_folder(log_id)
    with mounted_directory() as (mount, pinned):
        parent = pinned / subdir
        parent.mkdir(parents=True, exist_ok=True)
        temp = Path(tempfile.mkdtemp(prefix=".partial-", dir=parent))
        try:
            metadata = {"schema_version": 1, "console_clicked_at": clicked.isoformat(),
                        "jetson_captured_at": captured.isoformat(),
                        "log_id": log_id.strip(), "maturity": maturity.strip(),
                        "host_frame_skew_ms": skew, "colormap": "JET", "display_range_mm": [NEAR, FAR],
                        "overlay_depth_alpha": .5, "depth_invalid_value": 0, "cameras": {}}
            for role in ROLES:
                header, rgb, depth = frames[role]
                bgr = cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR)
                colors, overlay = depth_views(bgr, depth)
                files = {}
                for kind, image in (("rgb", bgr), ("depth_mm", depth), ("depth_color", colors), ("rgbd", overlay)):
                    filename = f"{role}_{kind}.png"
                    ok, png = cv2.imencode(".png", image, [cv2.IMWRITE_PNG_COMPRESSION, 1])
                    if not ok:
                        raise ValueError(f"{filename} 编码失败")
                    write_bytes(temp / filename, png)
                    files[kind] = filename
                metadata["cameras"][role] = dict(header, files=files)
            write_bytes(temp / "sample.json", json.dumps(metadata, ensure_ascii=False, indent=2).encode())
            for directory in (temp, parent):
                fd = os.open(directory, os.O_DIRECTORY)
                try:
                    if directory == parent:
                        temp.rename(parent / name)
                    os.fsync(fd)
                finally:
                    os.close(fd)
        finally:
            if temp.exists():
                shutil.rmtree(temp)
    return str(mount / subdir / name)


def main():
    cv2.setNumThreads(1)
    start_camera_service()
    cache = deque(maxlen=4)
    seq = 0
    started = time.monotonic()
    for line in sys.stdin:
        try:
            req = json.loads(line)
            if req["action"] == "preview":
                warning = ""
                try:
                    frames = read_frames()
                except (FileNotFoundError, ConnectionRefusedError):
                    frames = {}
                    warning = ("相机服务启动中…" if time.monotonic() - started < 35 else
                               "相机服务未就绪，请检查相机连接并重新连接")
                skew, reason = group_status(frames)
                try:
                    dest = str(disk_mount() / DATA)
                except ValueError as exc:
                    dest = ""
                    warning = str(exc)
                seq += 1
                if not reason and dest:
                    cache.append((seq, frames))
                result = dict(seq=seq, image=preview(frames, req["mode"]), roles=list(frames),
                              skew=skew, ready=bool(dest and not reason), disk=dest, status=warning or reason)
            elif req["action"] == "save":
                frames = next((v for k, v in cache if k == req["seq"]), None)
                if not frames or time.monotonic_ns() - min(h["host_monotonic_ns"] for h, _, _ in frames.values()) > 2_000_000_000:
                    raise ValueError("预览帧已过期，请重新拍摄")
                result = {"saved": save_group(frames, req["log_id"], req["maturity"], req["clicked_at"])}
                cache.clear()
            else:
                raise ValueError("未知操作")
        except Exception as exc:
            result = {"error": str(exc)}
        print(json.dumps(result), flush=True)


if __name__ == "__main__":
    main()
