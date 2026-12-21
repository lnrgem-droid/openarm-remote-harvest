"""Serve the notebook controls and forward recording requests to Jetson."""
import argparse
from http.client import HTTPConnection, HTTPException
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import os
from pathlib import Path
import signal
import socket
import subprocess
from tempfile import TemporaryDirectory, TemporaryFile
import threading
import time


PAGE = Path(__file__).with_name("index.html")
HOST, PORT = "127.0.0.1", 8767
PEER = "openarm-jetson"
TELEOP_COMMAND = (
    "/usr/bin/python3", "-B",
    str(Path.home() / "dev/openarm-remote-harvest/scripts/start_teleop_from_console.py"),
    "--confirm", "--profile", "jetson", "--jetson", PEER,
    "--recorder", "tcp://192.0.2.2:5557",
)


class Teleop:
    def __init__(self, command=TELEOP_COMMAND):
        self.command = command
        self.process = self.report = None

    def busy(self):
        return self.process is not None and self.process.poll() is None

    def start(self):
        report = TemporaryFile()
        try:
            process = subprocess.Popen(self.command, stdin=subprocess.DEVNULL, stdout=report,
                                       stderr=subprocess.STDOUT, start_new_session=True)
        except OSError:
            report.close()
            raise
        if self.report is not None:
            self.report.close()
        self.process, self.report = process, report

    def status(self):
        if self.process is None:
            return {"busy": False, "message": "", "ok": None}
        code = self.process.poll()
        fd = self.report.fileno()
        tail = os.pread(fd, 16384, max(0, os.fstat(fd).st_size - 16384))
        for line in reversed(tail.splitlines()):
            try:
                event = json.loads(line)
            except ValueError:
                continue
            if not isinstance(event, dict) or not isinstance(event.get("message"), str):
                continue
            if code is None and event.get("event") in ("progress", "complete"):
                return {"busy": True, "message": event["message"], "ok": None}
            if code is not None and event.get("event") == "complete":
                return {"busy": False, "message": event["message"], "ok": code == 0 and event.get("ok") is True}
        if code is None:
            return {"busy": True, "message": "正在启动遥操，请等待核验…", "ok": None}
        return {"busy": False, "message": "启动结果未确认，请到原采集控制台核对现场状态。", "ok": False}


class RecordingConnection(HTTPConnection):
    def __init__(self, path, timeout):
        super().__init__(HOST, PORT, timeout=timeout)
        self.path = str(path)

    def connect(self):
        self.sock = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
        self.sock.settimeout(self.timeout)
        self.sock.connect(self.path)


def recording_request(socket_path, method, path, body=None):
    connection = RecordingConnection(socket_path, timeout=20 if path == "/stop" else 4)
    try:
        headers = {"Content-Type": "application/json"} if body is not None else {}
        connection.request(method, path, body, headers)
        with connection.getresponse() as response:
            return response.status, response.getheader("Content-Type"), response.read()
    finally:
        connection.close()


class ConsoleHandler(BaseHTTPRequestHandler):
    @property
    def local_host(self):
        return f"{HOST}:{self.server.server_port}"

    def send_data(self, status, content_type, body):
        try:
            self.send_response(status)
            self.send_header("Content-Type", content_type)
            self.send_header("Cache-Control", "no-store")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)
        except (BrokenPipeError, ConnectionResetError):
            pass

    def json_data(self, status, value):
        self.send_data(status, "application/json; charset=utf-8", json.dumps(value, ensure_ascii=False).encode())

    def recording(self, body=None):
        return recording_request(self.server.recording_socket, self.command, self.path, body)

    def do_GET(self):
        if self.headers.get("Host") != self.local_host:
            return self.send_error(403)
        if self.path == "/":
            self.send_data(200, "text/html; charset=utf-8", PAGE.read_bytes())
        elif self.path == "/preview":
            try:
                self.send_data(*self.recording())
            except (OSError, HTTPException):
                self.json_data(503, {"error": "Jetson 录像服务连接中断"})
        elif self.path == "/teleop":
            with self.server.operation_lock:
                result = self.server.teleop.status()
            self.json_data(200, result)
        else:
            self.send_error(404)

    def do_POST(self):
        if (self.headers.get("Host") != self.local_host
                or self.headers.get("Origin") != f"http://{self.local_host}"):
            return self.json_data(403, {"error": "请从本机录像页面操作"})
        if self.path not in ("/start", "/mark", "/stop", "/teleop/start"):
            return self.send_error(404)
        if self.headers.get_content_type() != "application/json":
            return self.json_data(415, {"error": "请求格式无效"})
        try:
            size = int(self.headers.get("Content-Length", 0))
            if not 0 < size < 4096:
                raise ValueError("请求长度无效")
            body = self.rfile.read(size)
            if self.path in ("/start", "/mark"):
                data = json.loads(body)
                if not isinstance(data, dict):
                    raise ValueError("无效请求")
                data["console_realtime_ns"] = time.time_ns()
                body = json.dumps(data).encode()
            with self.server.operation_lock:
                if self.path == "/teleop/start":
                    self.start_teleop(json.loads(body))
                elif self.path == "/start" and self.server.teleop.busy():
                    self.json_data(409, {"error": "请等待遥操启动核验完成，再开始录像"})
                else:
                    self.send_data(*self.recording(body))
        except ValueError as exc:
            self.json_data(400, {"error": str(exc)})
        except (OSError, HTTPException) as exc:
            self.json_data(503, {"error": f"请求未完成 · {exc}"})

    def start_teleop(self, data):
        if not isinstance(data, dict) or data.get("confirmed") is not True:
            return self.json_data(400, {"error": "请先确认现场具备遥操启动条件"})
        if self.server.teleop.busy():
            return self.json_data(409, {"error": "遥操启动正在核验，请等待结果"})
        status, _, body = recording_request(self.server.recording_socket, "GET", "/preview")
        recording = json.loads(body) if status == 200 else None
        if not isinstance(recording, dict) or "session" not in recording:
            return self.json_data(503, {"error": "无法确认录像是否空闲"})
        if recording["session"] is not None:
            return self.json_data(409, {"error": "请先结束并保存当前录像，再启动遥操"})
        self.server.teleop.start()
        self.json_data(202, self.server.teleop.status())

    def log_message(self, fmt, *args):
        if self.path not in ("/preview", "/teleop"):
            super().log_message(fmt, *args)


def wait_for_recorder(tunnel, socket_path):
    deadline = time.monotonic() + 12
    time.sleep(1)
    while time.monotonic() < deadline and tunnel.poll() is None:
        try:
            if recording_request(socket_path, "GET", "/")[0] == 200:
                return
        except (OSError, HTTPException):
            pass
        time.sleep(0.2)
    raise RuntimeError("Jetson 录像服务未就绪，请查看终端中的 SSH 信息。")


def stop_recorder(tunnel):
    if tunnel.poll() is not None:
        return
    try:
        tunnel.stdin.write(b"\x03")
        tunnel.stdin.flush()
        tunnel.wait(timeout=3)
    except (OSError, subprocess.TimeoutExpired):
        tunnel.terminate()
        try:
            tunnel.wait(timeout=2)
        except subprocess.TimeoutExpired:
            tunnel.kill()
            tunnel.wait()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--open", action="store_true")
    args = parser.parse_args()

    def stop_console(_signal, _frame):
        raise KeyboardInterrupt

    for signum in (signal.SIGHUP, signal.SIGTERM):
        signal.signal(signum, stop_console)
    with TemporaryDirectory(prefix="wrist-video-") as directory, ThreadingHTTPServer((HOST, PORT), ConsoleHandler) as server:
        server.recording_socket = Path(directory) / "recording.sock"
        server.operation_lock = threading.Lock()
        server.teleop = Teleop()
        command = ["ssh", "-tt", "-S", "none", "-o", "BatchMode=yes", "-o", "ConnectTimeout=5",
                   "-o", "ExitOnForwardFailure=yes", "-o", "ServerAliveInterval=15", "-o", "ServerAliveCountMax=3",
                   "-L", f"{server.recording_socket}:{HOST}:{PORT}", PEER,
                   'cd "$HOME/dev/left_wrist_video" && exec taskset -c 3-7 nice -n 5 "$HOME/miniconda3/envs/lerobot/bin/python" -B rgbd_scan.py']
        with subprocess.Popen(command, stdin=subprocess.PIPE, start_new_session=True) as tunnel:
            try:
                wait_for_recorder(tunnel, server.recording_socket)
                url = f"http://{HOST}:{PORT}/"
                print(f"菌棒旋转录像 {url}\n保存视频后按 Ctrl+C 关闭录像。收工请使用原采集控制台停止遥操并失能。", flush=True)
                if args.open:
                    subprocess.Popen(["xdg-open", url], start_new_session=True)
                server.timeout = .3
                while tunnel.poll() is None:
                    server.handle_request()
                raise RuntimeError("Jetson 录像连接已结束。")
            except KeyboardInterrupt:
                if server.teleop.busy():
                    print("遥操启动仍在运行，请使用原采集控制台核验现场状态。", flush=True)
            finally:
                stop_recorder(tunnel)


if __name__ == "__main__":
    try:
        main()
    except (OSError, RuntimeError) as exc:
        raise SystemExit(str(exc))
