"""Expose the Jetson maturity recorder and open the laptop's native teleoperation panel."""

import argparse
from http.client import HTTPConnection, HTTPException
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
from pathlib import Path
import socket
import subprocess
import sys
import threading


class TunnelingConnection(HTTPConnection):
    def __init__(self, tunnel, host):
        super().__init__(host, timeout=4)
        self.tunnel = tunnel

    def connect(self):
        self.sock = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
        self.sock.settimeout(self.timeout)
        self.sock.connect(self.tunnel)


class Handler(BaseHTTPRequestHandler):
    def reply(self, status, content_type, body):
        self.send_response(status)
        self.send_header("Content-Type", content_type)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        try:
            self.wfile.write(body)
        except (BrokenPipeError, ConnectionResetError):
            pass  # The browser timed out or left the page.

    def json_reply(self, status, payload):
        self.reply(status, "application/json", json.dumps(payload, ensure_ascii=False).encode())

    def expected_host(self):
        return f"127.0.0.1:{self.server.server_port}"

    def do_GET(self):
        if self.headers.get("Host") != self.expected_host():
            return self.send_error(403)
        if self.path in ("/", "/preview", "/routes"):
            return self.forward()
        self.send_error(404)

    def do_POST(self):
        host = self.expected_host()
        origin = self.headers.get("Origin")
        if self.headers.get("Host") != host or origin not in (None, f"http://{host}"):
            return self.send_error(403)
        if self.path == "/teleop-panel":
            if origin != f"http://{host}" or self.headers.get("X-OpenArm-Request") != "teleop-panel":
                return self.send_error(403)
            return self.open_panel()
        if self.path in ("/start", "/mark", "/stop"):
            if self.headers.get_content_type() != "application/json":
                return self.send_error(415)
            try:
                size = int(self.headers.get("Content-Length", "0"))
            except ValueError:
                size = 0
            if not 0 < size <= 4096:
                return self.json_reply(400, {"error": "录像请求长度无效"})
            return self.forward(self.rfile.read(size))
        self.send_error(404)

    def forward(self, body=None):
        conn = TunnelingConnection(self.server.tunnel, self.expected_host())
        if self.path == "/stop":
            conn.timeout = 30
        elif self.path in ("/start", "/mark"):
            conn.timeout = 10
        try:
            headers = {"Content-Type": "application/json"} if body is not None else {}
            conn.request(self.command, self.path, body=body, headers=headers)
            response = conn.getresponse()
            status, content_type, payload = response.status, response.headers["Content-Type"], response.read()
        except (OSError, HTTPException):
            return self.json_reply(503, {"error": "Jetson 录像服务暂未连接"})
        finally:
            conn.close()
        self.reply(status, content_type, payload)

    def open_panel(self):
        with self.server.panel_lock:
            panel = self.server.panel
            if panel is None or panel.poll() is not None:
                script = Path(__file__).with_name("teleop_panel.py")
                try:
                    self.server.panel = subprocess.Popen(
                        [sys.executable, "-B", str(script)], stdin=subprocess.DEVNULL,
                        start_new_session=True,
                    )
                except OSError:
                    return self.json_reply(503, {"error": "无法打开遥操窗口，请查看启动终端。"})
        self.json_reply(200, {"message": "请在笔记本的「OpenArm 主从遥操」窗口操作。"})

    def log_message(self, fmt, *args):
        if self.path != "/preview":
            super().log_message(fmt, *args)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("tunnel")
    parser.add_argument("port", type=int)
    args = parser.parse_args()
    with ThreadingHTTPServer(("127.0.0.1", args.port), Handler) as server:
        server.tunnel = args.tunnel
        server.panel = None
        server.panel_lock = threading.Lock()
        server.serve_forever()


if __name__ == "__main__":
    main()
