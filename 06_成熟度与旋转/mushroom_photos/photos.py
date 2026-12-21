"""Jetson side of the OpenArm maturity recorder. Reads cameras and joint feedback only."""
import argparse
import base64
from contextlib import ExitStack
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
from pathlib import Path
import signal
import threading
import time
from urllib.parse import urlsplit

import cv2

from recording import Clip, FPS, GAP_NS
from rgbd_inputs import OdomReader, CAMERA_SKEW_NS, FRESH_NS, ROLES, JointReader, initial_pose, open_source, select, usable
from storage import output_directory, PHOTO_DIRECTORY

HERE = Path(__file__).resolve().parent
VIEWS = {"chest": ("chest",), "all": ROLES}


def preview_jpeg(role, frame):
    size = (240, 180) if role == "chest" else (120, 90)
    image = cv2.resize(frame.rgb, size, interpolation=cv2.INTER_AREA)
    ok, data = cv2.imencode(".jpg", cv2.cvtColor(image, cv2.COLOR_RGB2BGR), [cv2.IMWRITE_JPEG_QUALITY, 38])
    if not ok:
        raise OSError("预览画面编码失败")
    return base64.b64encode(data).decode("ascii")


class Station:
    def __init__(self, output, source):
        self.output, self.source = output, source
        # Serialize control requests, but never hold the input lock while saving PNGs.
        self.control = threading.Lock()
        self.lock = threading.Lock()
        self.frames = {}
        self.histories = {}
        self.clip = self.storage = None
        self.message = self.camera_error = self.joint_error = ""
        self.failed = self.closing = self.finalizing = False
        self.routes = self.odom = None
        self.last = None
        self.waiting = {}
        self.seen = {}

    def offer_synced(self, clip, valid, now):
        # Consume each capture once. A fast wrist must not replace a pending
        # sample just because another camera delivered its partner a bit later.
        for role, pending in self.waiting.items():
            frame = valid.get(role)
            if frame and frame.stamp > self.seen[role]:
                self.seen[role] = frame.stamp
                pending.append(frame)
            while pending and now - pending[0].stamp > FRESH_NS:
                pending.popleft()
        while all(self.waiting.values()):
            group = {role: q[0] for role, q in self.waiting.items()}
            oldest = min(group, key=lambda role: group[role].stamp)
            if max(f.stamp for f in group.values()) - group[oldest].stamp > CAMERA_SKEW_NS:
                self.waiting[oldest].popleft()
                continue
            clip.offer(group)
            for pending in self.waiting.values():
                pending.popleft()

    def update(self, frames, histories, camera_error="", joint_error=""):
        now = time.monotonic_ns()
        valid = {r: f for r, f in frames.items() if usable(f, now)}
        with self.lock:
            self.frames, self.histories = valid, histories
            self.camera_error, self.joint_error = camera_error, joint_error
            clip = self.clip
            if not clip:
                return
            reason = clip.error
            if not reason:
                try:
                    self.offer_synced(clip, valid, now)
                except RuntimeError as exc:
                    reason = str(exc)
                if now - clip.last_stamp >= GAP_NS:
                    reason = camera_error or "所选相机的同步 RGB-D 画面中断超过 1 秒"
        if reason:
            with self.control:
                if self.clip is clip:
                    self.finish(reason)

    def start_sample(self, view, now):
        if self.camera_error:
            raise ValueError(self.camera_error)
        frames = select(self.frames, VIEWS[view], now)
        if self.joint_error:
            raise ValueError(self.joint_error)
        return frames, initial_pose(frames, self.histories, now)

    def preview(self):
        with self.lock:
            now = time.monotonic_ns()
            clip = self.clip
            images = {r: f for r, f in self.frames.items() if 0 <= now - f.stamp <= FRESH_NS}
            result = dict(source=self.source, session=None, token=None, duration=0, marks=0,
                          message=self.message, failed=self.failed, last=self.last, issues={}, warning="")
            if self.finalizing:
                result["issues"] = {view: "正在检查上一段录像" for view in VIEWS}
            elif clip:
                count, recorded = clip.preview()
                result.update(session=clip.info["id"], duration=count / FPS, marks=len(clip.info["keyframes"]),
                              view="all" if len(clip.roles) == 3 else "chest")
                result.update(captured_groups=count - clip.repeated, repeated_frames=clip.repeated,
                              pending_groups=clip.pending.qsize())
                if (recorded and not clip.error and 0 <= now - recorded.stamp <= FRESH_NS
                        and all(r in images for r in clip.roles)):
                    images.update(recorded.frames)
                    result["token"] = str(recorded.stamp)
                else:
                    result["warning"] = clip.error or "正在等待同步视频帧"
            else:
                for view in VIEWS:
                    try:
                        self.start_sample(view, now)
                    except ValueError as exc:
                        result["issues"][view] = str(exc)
        if self.routes:
            result["route"] = "录像结束后估算行程" if clip else self.routes.status
            result["odom_online"] = bool(self.odom and self.odom.at(now))
        result["images"] = {role: preview_jpeg(role, f) for role, f in images.items()}
        return result

    def finish(self, reason=""):
        # Called under control. Detach the queue before draining and closing the video files.
        with self.lock:
            clip, self.clip = self.clip, None
            if not clip:
                return
            self.waiting.clear()
            self.finalizing = True
            self.message = "正在写入并检查录像…"
        try:
            info = clip.finish(reason)
            failed = info["status"] != "complete"
            text = ("录像中断 · " + info["error"]) if failed else "录像已保存"
            text += (f" · {info['duration_s']:.1f} 秒 · 实采 {info['captured_groups']} 组"
                     f" · 补帧 {info['repeated_frames']} · {len(info['keyframes'])} 组关键帧")
        except Exception as exc:
            failed, text = True, f"录像收尾失败 · {exc}"
        finally:
            self.storage.close()
            self.storage = None
        with self.lock:
            self.finalizing = False
            self.failed = failed
            self.message = f"{text} · {clip.display}"
            self.last = dict(path=str(clip.display), duration=clip.count / FPS, marks=len(clip.info["keyframes"]))

    def action(self, name, data):
        shutter = data.get("shutter_ms")
        if name in ("start", "mark") and (type(shutter) is not int or not 946684800000 <= shutter < 7258118400000):
            raise ValueError("请检查笔记本时间")
        with self.control:
            if self.closing:
                raise ValueError("录像服务正在退出")
            if name == "start":
                view = data.get("view", "chest")
                if view not in ("chest", "all"):
                    raise ValueError("请选择录制视角")
                if self.clip:
                    raise ValueError("当前正在录像")
                with ExitStack() as storage:
                    root, display = storage.enter_context(output_directory(self.output))
                    with self.lock:
                        frames, pose = self.start_sample(view, time.monotonic_ns())
                        self.clip = Clip(root, display, frames, pose, shutter, self.odom)
                        self.waiting = {r: deque(maxlen=16) for r in frames}
                        self.seen = {r: f.stamp for r, f in frames.items()}
                        self.last = None
                        self.storage = storage.pop_all()
                        self.message, self.failed = "已保存初始关节坐标，停车后可保存关键帧", False
            elif not self.clip or self.clip.info["id"] != data.get("session"):
                raise ValueError("这段录像已经结束，请确认当前录像状态")
            elif name == "mark":
                with self.lock:
                    select(self.frames, self.clip.roles, time.monotonic_ns())
                    if self.clip.error:
                        raise RuntimeError(self.clip.error)
                message = self.clip.mark(data.get("token"), shutter)
                with self.lock:
                    self.message = message
            elif name == "stop":
                self.finish()
            else:
                raise ValueError("未知操作")
            return {"message": self.message, "failed": self.failed,
                    "session": self.clip.info["id"] if self.clip else None,
                    "marks": len(self.clip.info["keyframes"]) if self.clip else self.last["marks"]}

    def close(self, reason):
        with self.control:
            self.closing = True
            self.finish(reason)


def receive(station, latest, reader, stop):
    cache = {}
    while not stop.is_set():
        try:
            frames = latest()
            camera_error = ""
        except (OSError, RuntimeError, ValueError, KeyError, TypeError) as exc:
            frames = {}
            camera_error = f"无法读取 RGB-D，请检查相机服务 · {exc}"
        joint_error = "ROS 关节反馈读取进程已退出" if reader.process.poll() is not None else ""
        # Skip duplicate snapshots but still run the gap watchdog when a camera freezes.
        stamps = {r: f.stamp for r, f in frames.items()}
        if stamps != cache or not stamps or time.monotonic_ns() - min(stamps.values()) > FRESH_NS:
            station.update(frames, reader.history(), camera_error, joint_error)
            cache = stamps
        if station.source != "相机直连" or camera_error:
            stop.wait(.009 if frames else .08)


class Handler(BaseHTTPRequestHandler):
    def reply(self, code, kind, body):
        try:
            self.send_response(code)
            self.send_header("Content-Type", kind)
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(body)
        except (ConnectionResetError, BrokenPipeError):
            pass

    def api(self, fn):
        try:
            result = fn()
            status = 200
        except (ValueError, RuntimeError, OSError, cv2.error) as exc:
            status = 400 if isinstance(exc, ValueError) else 503
            result = {"error": str(exc)}
        self.reply(status, "application/json", json.dumps(result, ensure_ascii=False).encode())

    def do_GET(self):
        if self.path == "/":
            self.reply(200, "text/html; charset=utf-8", (HERE / "index.html").read_bytes())
        elif self.path == "/routes" and self.server.station.routes:
            self.reply(200, "text/html; charset=utf-8", self.server.station.routes.page())
        elif self.path == "/preview":
            self.api(self.server.station.preview)
        else:
            self.send_error(404)

    def do_POST(self):
        if self.path not in ("/start", "/mark", "/stop"):
            return self.send_error(404)
        if self.headers.get_content_type() != "application/json":
            return self.send_error(415)
        if self.headers.get("Origin") and urlsplit(self.headers["Origin"]).netloc != self.headers.get("Host"):
            return self.send_error(403)

        def handle():
            size = int(self.headers.get("Content-Length", "0"))
            if not 0 < size <= 4096:
                raise ValueError("请求长度无效")
            data = json.loads(self.rfile.read(size))
            if not isinstance(data, dict):
                raise ValueError("请求格式有误")
            return self.server.station.action(self.path[1:], data)
        self.api(handle)

    def log_message(self, fmt, *args):
        if self.path != "/preview":
            super().log_message(fmt, *args)


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--capture-dir", type=Path, default=Path.home() / "dev/calibration_followup/capture")
    p.add_argument("--output", type=Path, help="显式指定测试输出目录")
    p.add_argument("--port", type=int, default=8766)
    args = p.parse_args()
    cv2.setNumThreads(1)
    config = json.loads((args.capture_dir / "config.json").read_text())
    serials = {r: config["cameras"][r] for r in ROLES}
    if config["ros"]["feedback"] != "/follower/joint_states":
        raise ValueError("请检查从臂关节反馈话题配置")
    stop = threading.Event()
    for sig in (signal.SIGTERM, signal.SIGHUP, signal.SIGINT):
        signal.signal(sig, lambda *_: stop.set())
    with ExitStack() as stack:
        server = stack.enter_context(ThreadingHTTPServer(("127.0.0.1", args.port), Handler))
        latest, mode = open_source(stack, args.capture_dir, serials)
        station = server.station = Station(args.output, mode)
        reader = JointReader(args.capture_dir)
        stack.callback(reader.close)
        try:
            station.odom = OdomReader()
            stack.callback(station.odom.close)
        except OSError as exc:
            print(f"底盘反馈不可用 · {exc}", flush=True)
        from route_jobs import RouteJobs
        station.routes = RouteJobs(args.output, station)
        stack.callback(station.routes.close)

        def run():
            try:
                receive(station, latest, reader, stop)
            except Exception as exc:
                stop.set()
                station.close(f"采集输入中断 · {exc}")
                raise

        worker = threading.Thread(target=run, name="maturity-input")
        worker.start()
        print(f"{mode} · http://127.0.0.1:{args.port}/ · 录像保存至 {args.output or 'DATA_DISK/' + PHOTO_DIRECTORY}", flush=True)
        server.timeout = .25
        try:
            while not stop.is_set():
                server.handle_request()
        finally:
            stop.set()
            worker.join()
            station.close("录像服务已关闭")


if __name__ == "__main__":
    main()
