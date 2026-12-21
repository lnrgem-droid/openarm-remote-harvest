"""Record one left-wrist RGB clip per scan and mark displayed video frames."""
import argparse
import base64
from collections import deque
from contextlib import ExitStack
from dataclasses import dataclass
from datetime import datetime
import fcntl
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import math
from pathlib import Path
import signal
import sys
import threading
import time
from urllib.parse import urlsplit
from uuid import uuid4

import cv2
import numpy as np

ROLE = "left_wrist"
FPS = 30
SIZE = (640, 480)
FRESH = 400_000_000
GAP = 1_000_000_000
DEVICE_LOCK = Path("/tmp/openarm-rgbd-camera-service.lock")
IPC = "ipc:///tmp/openarm_rgbd_raw.ipc"
PAGE = Path(__file__).with_name("index.html")


@dataclass
class Frame:
    bgr: np.ndarray
    stamp: int
    device_us: int
    unix_ns: int
    index: int = -1


def as_frame(rgb, header):
    return Frame(cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR), header["host_monotonic_ns"],
                 header["rgb_device_timestamp_us"], header["host_realtime_ns"])


def receive_frames(stack, capture_dir, serial, stop):
    handle = stack.enter_context(DEVICE_LOCK.open("a"))
    try:
        fcntl.flock(handle, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except BlockingIOError:
        import zmq
        context = stack.enter_context(zmq.Context())
        sock = stack.enter_context(context.socket(zmq.SUB))
        sock.setsockopt(zmq.SUBSCRIBE, b"rgb/left_wrist")
        sock.setsockopt(zmq.RCVHWM, 8)
        sock.connect(IPC)
        while not stop.is_set():
            if not sock.poll(100):
                yield None
                continue
            topic, meta, pixels = sock.recv_multipart()
            header = json.loads(meta)
            if topic != b"rgb/left_wrist":
                continue
            if (header["width"], header["height"], header["rgb_format"]) != (*SIZE, "rgb8"):
                raise ValueError("左腕相机的图像格式与现场配置不符")
            yield as_frame(np.frombuffer(pixels, np.uint8).reshape(480, 640, 3), header)
        return

    sys.path.insert(0, str(capture_dir))
    from camera import Camera, open_devices
    # Keep the SDK context alive while the camera worker is running.
    context, devices = open_devices({ROLE: serial})
    camera = Camera(devices[ROLE], serial)
    camera.start()
    stack.callback(camera.close)
    last = -1
    while not stop.is_set():
        history = camera.history()
        for item in history:
            stamp = item.header["host_monotonic_ns"]
            if stamp > last:
                yield as_frame(item.rgb, item.header)
                last = stamp
        yield None
        stop.wait(.004)


def write_json(path, value):
    temp = path.with_suffix(".tmp")
    temp.write_text(json.dumps(value, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    temp.replace(path)


class Clip:
    def __init__(self, output, serial, first):
        now = datetime.now().astimezone()
        self.folder = output / now.strftime("%Y-%m-%d") / (now.strftime("%H%M%S_%f") + "_" + uuid4().hex[:8])
        self.folder.mkdir(parents=True)
        self.path = self.folder / "left_wrist.avi"
        self.writer = cv2.VideoWriter(str(self.path), cv2.VideoWriter_fourcc(*"MJPG"), FPS, SIZE)
        self.info = {"id": self.folder.name, "camera": ROLE, "configured_serial": serial,
                     "started_at": now.isoformat(), "video": self.path.name, "fps": FPS,
                     "status": "recording", "keyframes": []}
        self.count = 0
        self.repeated = 0
        self.recent = deque(maxlen=55)
        self.start_ns = time.monotonic_ns()
        self.last_stamp = first.stamp
        try:
            if not self.writer.isOpened():
                raise RuntimeError("无法创建 MJPEG 视频，请检查 OpenCV 视频编码支持和输出目录")
            self.append(first, 0)
            self.manifest()
        except Exception:
            self.writer.release()
            raise

    def manifest(self):
        write_json(self.folder / "session.json", self.info)

    def append(self, frame, index):
        # Fill short sampling gaps with the previous image to retain real playback time.
        while self.count < index:
            self.writer.write(self.recent[-1].bgr)
            self.count += 1
            self.repeated += 1
        self.writer.write(frame.bgr)
        self.recent.append(Frame(frame.bgr, frame.stamp, frame.device_us, frame.unix_ns, self.count))
        self.count += 1

    def ingest(self, frame):
        if frame.stamp <= self.last_stamp:
            return
        if frame.stamp - self.last_stamp >= GAP:
            raise RuntimeError("左腕画面中断超过 1 秒")
        self.last_stamp = frame.stamp
        index = round((frame.stamp - self.start_ns) * FPS / 1e9)
        if index >= self.count:
            self.append(frame, index)

    def mark(self, token, angle):
        frame = next((f for f in reversed(self.recent) if str(f.stamp) == token), None)
        if frame is None or time.monotonic_ns() - frame.stamp > 1_500_000_000:
            raise ValueError("该预览帧已过期，请看清画面后再点一次")
        marks = self.info["keyframes"]
        if any(m["video_frame_index"] == frame.index for m in marks):
            raise ValueError("这一帧已经保存，请等待下一帧")
        name = f"key_{len(marks)+1:03d}.png"
        mark = {"file": name, "video_frame_index": frame.index, "video_time_s": frame.index / FPS,
                "host_monotonic_ns": frame.stamp, "host_realtime_ns": frame.unix_ns,
                "rgb_device_timestamp_us": frame.device_us, "manual_angle_deg": angle}
        path = self.folder / name
        partial = self.folder / (".writing-" + name)
        try:
            if not cv2.imwrite(str(partial), frame.bgr):
                raise OSError("关键帧图片写入失败")
            partial.replace(path)
            marks.append(mark)
            try:
                self.manifest()
            except Exception:
                marks.pop()
                path.unlink(missing_ok=True)
                raise
        finally:
            partial.unlink(missing_ok=True)
        return f"已保存 {name} · 视频 {frame.index / FPS:.2f} 秒"

    def finish(self, reason):
        self.writer.release()
        cap = cv2.VideoCapture(str(self.path))
        try:
            if not cap.isOpened() or int(cap.get(cv2.CAP_PROP_FRAME_COUNT)) != self.count or not cap.read()[0]:
                reason = (reason + " · " if reason else "") + "视频文件校验失败，请检查磁盘"
        finally:
            cap.release()
        self.info.update(status="interrupted" if reason else "complete", error=reason,
                         ended_at=datetime.now().astimezone().isoformat(), video_frames=self.count,
                         duration_s=self.count/FPS, repeated_frames=self.repeated)
        self.manifest()
        return ("录像中断 · " + reason if reason else "已保存视频") + f" · {len(self.info['keyframes'])} 张关键帧 · {self.folder}"


class Station:
    def __init__(self, output, serial):
        self.output, self.serial = output, serial
        self.lock = threading.RLock()
        self.frame = self.clip = None
        self.message = ""
        self.source_error = ""

    def finish(self, reason=""):
        with self.lock:
            if self.clip:
                clip, self.clip = self.clip, None
                try:
                    self.message = clip.finish(reason)
                except Exception as exc:
                    self.message = f"录像收尾失败 · {exc} · {clip.folder}"
                    raise

    def pump(self, frames):
        try:
            for frame in frames:
                with self.lock:
                    now = time.monotonic_ns()
                    if self.clip and now - self.clip.last_stamp >= GAP:
                        self.finish("左腕画面中断超过 1 秒")
                    if frame is None or not 0 <= now-frame.stamp <= FRESH:
                        continue
                    self.frame = frame
                    if self.clip:
                        try:
                            self.clip.ingest(frame)
                        except Exception as exc:
                            self.finish(str(exc))
        except Exception as exc:
            with self.lock:
                self.source_error = str(exc)
                self.finish(str(exc))

    def fresh(self):
        return self.frame is not None and time.monotonic_ns() - self.frame.stamp <= FRESH

    def preview(self):
        with self.lock:
            clip = self.clip
            frame = (clip.recent[-1] if clip else self.frame) if self.fresh() else None
            result = {"session": clip.info["id"] if clip else None,
                      "duration": clip.count/FPS if clip else 0,
                      "marks": len(clip.info["keyframes"]) if clip else 0,
                      "message": self.message, "source_error": self.source_error,
                      "token": str(frame.stamp) if frame else None, "image": None}
        if frame:
            ok, jpg = cv2.imencode(".jpg", frame.bgr, [cv2.IMWRITE_JPEG_QUALITY, 80])
            if not ok:
                raise OSError("预览编码失败")
            result["image"] = base64.b64encode(jpg).decode("ascii")
        return result

    def action(self, name, data):
        with self.lock:
            if name == "start":
                if self.clip or not self.fresh():
                    raise ValueError("请确认左腕画面在线，并先结束当前录像")
                self.clip = Clip(self.output, self.serial, self.frame)
                self.message = "录像中"
            else:
                if not self.clip or self.clip.info["id"] != data.get("session"):
                    raise ValueError("这段录像已结束，请刷新查看状态")
                if name == "stop":
                    self.finish()
                else:
                    if not self.fresh():
                        raise ValueError("左腕相机暂时没有新画面")
                    angle = data.get("angle")
                    if angle is not None and (type(angle) not in (float, int) or not math.isfinite(angle)):
                        raise ValueError("角度请填数字或留空")
                    self.message = self.clip.mark(data.get("token"), angle)
            return {"message": self.message}


class Handler(BaseHTTPRequestHandler):
    def send_data(self, status, kind, body):
        self.send_response(status)
        self.send_header("Content-Type", kind)
        self.send_header("Cache-Control", "no-store")
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def reply(self, operation):
        try:
            body, status = operation(), 200
        except (ValueError, OSError, RuntimeError, cv2.error) as exc:
            body, status = {"error": str(exc)}, 400 if isinstance(exc, ValueError) else 503
        self.send_data(status, "application/json", json.dumps(body, ensure_ascii=False).encode())

    def do_GET(self):
        if self.path == "/":
            self.send_data(200, "text/html; charset=utf-8", PAGE.read_bytes())
        elif self.path == "/preview":
            self.reply(self.server.station.preview)
        else:
            self.send_error(404)

    def do_POST(self):
        if self.path not in ("/start", "/mark", "/stop"):
            return self.send_error(404)
        if self.headers.get_content_type() != "application/json":
            return self.send_error(415)
        origin = self.headers.get("Origin")
        if origin and urlsplit(origin).netloc != self.headers.get("Host"):
            return self.send_error(403)

        def action():
            size = int(self.headers.get("Content-Length", 0))
            if not 0 < size < 4096:
                raise ValueError("请求长度无效")
            data = json.loads(self.rfile.read(size))
            if not isinstance(data, dict):
                raise ValueError("无效请求")
            return self.server.station.action(self.path[1:], data)
        self.reply(action)

    def log_message(self, fmt, *args):
        if self.path != "/preview":
            super().log_message(fmt, *args)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--capture-dir", type=Path, default=Path.home()/"dev/calibration_followup/capture")
    parser.add_argument("--output", type=Path, default=Path.home()/"mushroom_wrist_videos")
    parser.add_argument("--port", type=int, default=8767)
    args = parser.parse_args()
    serial = json.loads((args.capture_dir/"config.json").read_text())["cameras"][ROLE]
    station = Station(args.output, serial)
    stop = threading.Event()
    for sig in (signal.SIGTERM, signal.SIGHUP, signal.SIGINT):
        signal.signal(sig, lambda *_: stop.set())
    with ThreadingHTTPServer(("127.0.0.1", args.port), Handler) as server:
        server.station = station
        def run():
            with ExitStack() as stack:
                station.pump(receive_frames(stack, args.capture_dir, serial, stop))
        worker = threading.Thread(target=run)
        worker.start()
        server.timeout = .3
        print(f"左腕录像 · http://127.0.0.1:{args.port} · {args.output}", flush=True)
        try:
            while not stop.is_set():
                server.handle_request()
        finally:
            stop.set()
            worker.join()
            station.finish("采集服务已关闭")


if __name__ == "__main__":
    main()
