"""Jetson RGB / aligned depth stills with per-shutter measured arm coordinates."""
import argparse
import base64
from collections import deque
from contextlib import ExitStack
from datetime import datetime
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
from pathlib import Path
import signal
import threading
import time
from uuid import uuid4

import cv2

from inputs import ROLES, JointReader, match_pose, open_source, select, usable
from storage import PHOTO_DIRECTORY, PHOTO_DISK, advance_stick, current_stick, disk_mount, save_group

HERE = Path(__file__).resolve().parent
VIEWS = {"chest": ("chest",), "all": ROLES}
MAX_PREVIEW_AGE_NS = 1_500_000_000
NEAR, FAR = 150, 1500


def images(frame):
    bgr = cv2.cvtColor(frame.rgb, cv2.COLOR_RGB2BGR)
    # Same palette and zero-depth handling as the field recorder's keyframes.
    levels = cv2.convertScaleAbs(cv2.subtract(frame.depth, NEAR), alpha=255 / (FAR - NEAR))
    colors = cv2.applyColorMap(levels, cv2.COLORMAP_JET)
    overlay = cv2.addWeighted(bgr, .5, colors, .5, 0)
    cv2.copyTo(bgr, cv2.compare(frame.depth, 0, cv2.CMP_EQ), overlay)
    return {"rgb": bgr, "rgbd": overlay, "depth_mm": frame.depth}


def thumbnail(bgr):
    small = cv2.resize(bgr, (320, 240), interpolation=cv2.INTER_AREA)
    ok, jpg = cv2.imencode(".jpg", small, [cv2.IMWRITE_JPEG_QUALITY, 64])
    if not ok:
        raise OSError("预览编码失败")
    return base64.b64encode(jpg).decode("ascii")


class Station:
    def __init__(self, latest, reader, serials, source, output=None):
        self.latest, self.reader, self.serials = latest, reader, serials
        self.source, self.output = source, output
        self.lock = threading.Lock()
        self.previews = deque(maxlen=10)
        self.stick = None

    def next_stick(self, data):
        with self.lock:
            if (not isinstance(data, dict) or not self.stick or data.get("stick") != self.stick):
                raise ValueError("菌棒编号或已拍组数已变化，请核对当前菌棒")
            self.stick = advance_stick(self.output, self.stick)
            self.previews.clear()
            return {"stick": self.stick}

    def live(self):
        frames = self.latest()
        now = time.monotonic_ns()
        return {role: f for role, f in frames.items() if usable(f, now)}

    def preview(self):
        stick = None
        issues, poses, pictures = {}, {}, {}
        try:
            if self.output is None:
                disk_mount(PHOTO_DISK)
            with self.lock:
                if self.stick is None:
                    self.stick = current_stick(self.output)
                stick = self.stick
        except (OSError, RuntimeError) as exc:
            issues = dict.fromkeys(VIEWS, str(exc))
        frames = self.live()
        histories = self.reader.history()
        now = time.monotonic_ns()
        if not issues and self.reader.process.poll() is not None:
            issues = dict.fromkeys(VIEWS, "关节反馈进程已退出，请重新打开拍照程序")
        if not issues:
            for view, roles in VIEWS.items():
                try:
                    selected = select(frames, roles, now)
                    poses[view] = match_pose(selected, histories, now)
                except ValueError as exc:
                    issues[view] = str(exc)
        for role, frame in frames.items():
            pair = images(frame)
            pictures[role] = {key: thumbnail(pair[key]) for key in ("rgb", "rgbd")}
        token = uuid4().hex
        with self.lock:
            if stick and stick["id"] == self.stick["id"]:
                self.previews.append((token, frames, poses))
        return dict(token=token, images=pictures, issues=issues, source=self.source, stick=stick)

    def capture(self, data):
        if not isinstance(data, dict) or data.get("view") not in ("chest", "all"):
            raise ValueError("请选择胸前或三路合拍")
        ms = data.get("shutter_ms")
        if type(ms) is not int or not 0 < ms < 253402300799000:
            raise ValueError("快门时间无效，请检查笔记本时间")
        date = datetime.fromtimestamp(ms / 1000).astimezone()
        view = data["view"]
        roles = VIEWS[view]
        with self.lock:
            if not self.stick or data.get("stick_id") != self.stick["id"]:
                raise ValueError("请刷新网页并确认当前菌棒编号，再拍照")
            for idx, (token, frames, poses) in enumerate(self.previews):
                if data.get("token") == token:
                    if view not in poses:
                        raise ValueError("这组图像与双臂关节未同步，请等待就绪")
                    del self.previews[idx]
                    break
            else:
                raise ValueError("画面已过期或已保存，请等待新画面")
        # Validate liveness again, but never replace displayed frames or their measured pose.
        live = self.live()
        histories = self.reader.history()
        now = time.monotonic_ns()
        if any(r not in live or not 0 <= now - frames[r].stamp <= MAX_PREVIEW_AGE_NS for r in roles):
            raise ValueError("预览过期或相机离线，请重拍")
        if self.reader.process.poll() is not None:
            raise ValueError("关节反馈已中断，请重新打开拍照程序")
        match_pose(select(live, roles, now), histories, now)
        selected = {role: frames[role] for role in roles}
        stamps = [f.stamp for f in selected.values()]
        metadata = dict(poses[view], saved_at=date.isoformat(), camera_source=self.source,
                        view_span_ms=(max(stamps) - min(stamps)) / 1e6,
                        rgbd_overlay=dict(palette="JET", near_mm=NEAR, far_mm=FAR, alpha=.5),
                        depth_invalid_value_mm=0, cameras={})
        for role, frame in selected.items():
            metadata["cameras"][role] = dict(
                serial=self.serials[role], host_monotonic_ns=frame.stamp,
                host_realtime_ns=frame.header["host_realtime_ns"],
                rgb_device_timestamp_us=frame.header["rgb_device_timestamp_us"],
                depth_device_timestamp_us=frame.header["depth_device_timestamp_us"])
        name = date.strftime("%Y-%m-%d_%H%M%S_%f_") + uuid4().hex[:8]
        # A switch and a completed write must never pass one another across tabs.
        with self.lock:
            if data["stick_id"] != self.stick["id"]:
                raise ValueError("菌棒已切换，请核对新画面后再拍")
            path = save_group(self.output, self.stick, name, metadata,
                              ((r, images(f)) for r, f in selected.items()))
            self.stick = dict(self.stick, groups=self.stick["groups"] + 1)
            return {"saved": str(path), "count": len(roles), "span_ms": metadata["view_span_ms"],
                    "stick": self.stick}


class Handler(BaseHTTPRequestHandler):
    timeout = 5

    def reply(self, code, content_type, body):
        self.send_response(code)
        self.send_header("Content-Type", content_type)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.send_header("X-Frame-Options", "DENY")
        self.end_headers()
        self.wfile.write(body)

    def api(self, fn):
        try:
            result = fn()
            status = 200
        except (ValueError, RuntimeError, OSError, KeyError, cv2.error) as exc:
            status = 400 if isinstance(exc, ValueError) else 503
            result = {"error": str(exc)}
        self.reply(status, "application/json", json.dumps(result, ensure_ascii=False).encode())

    def valid_host(self):
        return self.headers.get("Host") == f"127.0.0.1:{self.server.server_port}"

    def do_GET(self):
        if not self.valid_host():
            return self.send_error(403)
        if self.path == "/":
            self.reply(200, "text/html; charset=utf-8", (HERE / "index.html").read_bytes())
        elif self.path == "/preview":
            self.api(self.server.station.preview)
        elif self.path == "/ready":
            self.reply(200, "text/plain", b"maturity-stills")
        else:
            self.send_error(404)

    def do_POST(self):
        if self.path not in ("/capture", "/next-stick"):
            return self.send_error(404)
        if not self.valid_host() or self.headers.get("Origin") != "http://" + self.headers.get("Host"):
            return self.send_error(403)
        if self.headers.get_content_type() != "application/json":
            return self.send_error(415)

        def save():
            size = int(self.headers.get("Content-Length", "0"))
            if not 0 < size <= 4096:
                raise ValueError("请求长度无效")
            data = json.loads(self.rfile.read(size))
            if self.path == "/next-stick":
                return self.server.station.next_stick(data)
            return self.server.station.capture(data)
        self.api(save)

    def log_message(self, fmt, *args):
        if self.path not in ("/preview", "/ready"):
            super().log_message(fmt, *args)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--capture-dir", type=Path, default=Path.home() / "dev/calibration_followup/capture")
    parser.add_argument("--output", type=Path, help="仅供测试的独立输出目录")
    parser.add_argument("--port", type=int, default=8768)
    args = parser.parse_args()
    cv2.setNumThreads(1)
    config = json.loads((args.capture_dir / "config.json").read_text())
    serials = {r: config["cameras"][r] for r in ROLES}
    if config["ros"]["feedback"] != "/follower/joint_states":
        raise ValueError("请检查从臂关节反馈话题配置")
    stop = threading.Event()
    for sig in (signal.SIGTERM, signal.SIGHUP, signal.SIGINT):
        signal.signal(sig, lambda *_: stop.set())
    with ExitStack() as stack:
        latest, source = open_source(stack, args.capture_dir, serials)
        reader = JointReader(args.capture_dir)
        stack.callback(reader.close)
        server = stack.enter_context(ThreadingHTTPServer(("127.0.0.1", args.port), Handler))
        server.daemon_threads = False  # finish any in-flight write before releasing sensors
        server.timeout = .25
        server.station = Station(latest, reader, serials, source, args.output)
        print(f"{source} · 照片保存至 {args.output or 'DATA_DISK/' + PHOTO_DIRECTORY}", flush=True)
        while not stop.is_set():
            server.handle_request()


if __name__ == "__main__":
    main()
