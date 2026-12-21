"""Local browser workbench for OpenArm calib_02."""
import argparse
from collections import deque
from datetime import datetime, timezone
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import mimetypes
import os
from pathlib import Path
import secrets
import shutil
import signal
import subprocess
import tempfile
import threading
from urllib.parse import unquote, urlsplit

import pose_control
from workbench_store import exclusive_file, export_bundle, get_state, keep_attachment, save_form, write

ROOT = Path(__file__).resolve().parent
UI = ROOT / "web"
PREFIX = "@CALIB_UI@"
ROLES = {"chest", "left_wrist", "right_wrist"}
CAPTURE = {
    "check": "检查设备", "mount": "拍夹爪遮挡", "zero-before": "断电前拍板",
    "zero-after": "断电后拍板", "tool": "拍夹爪几何", "daily": "日常复核",
}
TRACK = {"targets": "保存跟踪目标", "before": "录改前跟踪", "after": "录改后跟踪"}
COMMANDS = {**CAPTURE, **TRACK, "inspect": "读取现场 ROS 配置"}


class Busy(ValueError):
    pass


class Workbench:
    def __init__(self, session):
        self.session = session.resolve()
        self.lock = threading.RLock()
        self.token = secrets.token_urlsafe()
        self.process = None
        self.preview = None
        self.job = {}
        self.messages = deque(maxlen=35)
        self.prompt_no = 0
        self.exporting = False
        self.delivery = None
        self.export_error = ""

    def snapshot(self):
        with self.lock:
            return {
                **get_state(self.session),
                "job": dict(self.job), "logs": list(self.messages),
                "preview_active": self.preview is not None,
                "exporting": self.exporting,
                "delivery": self.delivery.name if self.delivery else None,
                "export_error": self.export_error,
            }

    def start(self, name):
        with self.lock:
            state = get_state(self.session)
            if self.process or self.exporting:
                raise Busy("现有操作结束后再启动")
            if name in CAPTURE:
                destination = self.session
                if name == "daily":
                    stamp = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%SZ")
                    destination = self.session / "daily" / stamp
                command = ["/bin/bash", str(ROOT / "run_capture.sh"), "--mode", name,
                           "--session", str(destination)]
            elif name in TRACK:
                form = state["forms"]["task3"]
                if name != "targets" and not (form.get("confirmed") and form.get("interface", "").strip()):
                    raise ValueError("先在任务 3 保存已确认的现场固定目标接口")
                if name == "after":
                    update = state["forms"]["task4"]
                    if not (update.get("applied") and update.get("params", "").strip()):
                        raise ValueError("先在任务 4 保存师兄参数并确认现场已应用")
                command = ["/bin/bash", str(ROOT / "run_tracking.sh"), name,
                           "--session", str(self.session)]
            elif name == "inspect":
                node = state["forms"]["task0"].get("node_name", "").strip() or "/follower_gravity_pd"
                command = ["/bin/bash", str(ROOT / "run_inspect_ros.sh"), "--session", str(self.session),
                           "--node", node]
            else:
                raise ValueError("没有这个操作")
            # Each job owns its preview files and discards them on exit.
            preview = Path(tempfile.mkdtemp(prefix="openarm-preview-")) if name in CAPTURE and name != "check" else None
            env = dict(os.environ, CALIB_WORKBENCH="1", PYTHONUNBUFFERED="1")
            if preview:
                env["CALIB_PREVIEW_DIR"] = str(preview)
            try:
                process = subprocess.Popen(
                    command, stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                    text=True, encoding="utf-8", errors="replace", cwd=ROOT, env=env, start_new_session=True,
                )
            except BaseException:
                if preview:
                    shutil.rmtree(preview)
                raise
            self.preview, self.process = preview, process
            self.messages.clear()
            self.job = {"name": name, "title": COMMANDS[name], "running": True,
                        "prompt": None, "warning": "", "saved": None, "ready": None}
            threading.Thread(target=self._follow, args=(process, name), daemon=True).start()

    def _follow(self, process, name):
        try:
            for line in process.stdout:
                with self.lock:
                    if not line.startswith(PREFIX):
                        if line.strip():
                            self.messages.append(line.strip())
                        continue
                    event = json.loads(line[len(PREFIX):])
                    kind = event.pop("kind")
                    if kind == "prompt":
                        self.prompt_no += 1
                        self.job["prompt"] = {"id": self.prompt_no, **event}
                        self.job.pop("countdown", None)
                    elif kind == "countdown":
                        self.job["countdown"] = {"id": self.prompt_no, **event}
                    elif kind == "warning":
                        self.job["warning"] = event["text"]
                    elif kind == "ready":
                        self.job["ready"] = event
                    elif kind == "saved":
                        self.job["saved"] = event
                        self.job["warning"] = ""
        finally:
            if process.poll() is None and not process.stdout.closed:
                process.stdout.close()
            status = process.wait()
            process.stdout.close()
            process.stdin.close()
            with self.lock:
                self.job.update(running=False, prompt=None, exit_code=status)
                self.job.pop("countdown", None)
                if name == "check":
                    write(self.session / "workbench" / "check.json", {
                        "passed": status == 0 and self.job["ready"] is not None,
                        "utc": datetime.now(timezone.utc).isoformat(),
                        "details": self.job["ready"], "log": list(self.messages),
                    })
                self.process = None
                if self.preview:
                    shutil.rmtree(self.preview, ignore_errors=True)
                self.preview = None

    def reply(self, identifier, value, skip):
        with self.lock:
            prompt = self.job.get("prompt")
            if not (self.process and prompt and prompt["id"] == identifier):
                raise Busy("这一项已处理，请看最新提示")
            if not isinstance(value, str) or "\n" in value or "\r" in value or len(value) > 500:
                raise ValueError("备注请填写一行，最多 500 字")
            if skip and prompt["action"] != "approach":
                raise ValueError("仅跟踪方向支持跳过")
            if prompt["action"] in ("skip_reason", "interface") and not value.strip():
                raise ValueError("请填写接口名称或跳过理由")
            if value.strip().lower() in ("q", "s"):
                raise ValueError("请使用界面按钮停止或跳过")
            if prompt["action"] in ("capture", "save_target"):
                value = ""
            self.process.stdin.write(("s" if skip else value) + "\n")
            self.process.stdin.flush()
            self.job["prompt"] = None

    def stop(self):
        with self.lock:
            if not self.process:
                return
            try:
                os.killpg(self.process.pid, signal.SIGINT)
            except ProcessLookupError:
                pass
            self.job["prompt"] = None

    def preview_image(self, role):
        with self.lock:
            if role not in ROLES or not self.preview:
                return None
            path = self.preview / f"{role}.jpg"
            try:
                return path.read_bytes()
            except FileNotFoundError:
                return None

    def export(self):
        with self.lock:
            if self.process or self.exporting:
                raise Busy("先结束采集或等当前 ZIP 生成")
            self.exporting = True
            self.export_error = ""
            self.delivery = None
            threading.Thread(target=self._archive, daemon=True).start()

    def _archive(self):
        try:
            output = export_bundle(self.session)
            with self.lock:
                self.delivery = output
        except (OSError, ValueError, RuntimeError) as exc:
            with self.lock:
                self.export_error = str(exc)
        finally:
            with self.lock:
                self.exporting = False


class Server(ThreadingHTTPServer):
    def __init__(self, port, workspace):
        super().__init__(("127.0.0.1", port), RequestHandler)
        self.workspace = workspace
        # SSH local forwards can use a different local port. The handler accepts
        # valid loopback Host ports and checks Origin against that exact Host.


class RequestHandler(BaseHTTPRequestHandler):
    def reply(self, status, data, content_type):
        self.send_response(status)
        self.send_header("Content-Type", content_type)
        self.send_header("Content-Length", str(len(data)))
        self.send_header("Cache-Control", "no-store")
        self.send_header("X-Content-Type-Options", "nosniff")
        self.send_header("Content-Security-Policy",
                         "default-src 'self'; img-src 'self' blob:; object-src 'none'; frame-ancestors 'none'")
        self.end_headers()
        self.wfile.write(data)

    def reply_json(self, data, status=200):
        self.reply(status, json.dumps(data, ensure_ascii=False).encode("utf-8"),
                   "application/json; charset=utf-8")

    def body_json(self):
        length = int(self.headers.get("Content-Length", "0"))
        if not 0 < length <= 80_000:
            raise ValueError("请求大小无效")
        return json.loads(self.rfile.read(length))

    def local_host(self):
        host = self.headers.get("Host", "")
        label, _, port = host.rpartition(":")
        return label in {"127.0.0.1", "localhost"} and port.isdigit()

    def do_GET(self):
        if not self.local_host():
            self.reply_json({"error": "请用本机浏览器或 SSH 端口转发连接"}, 403)
            return
        path = urlsplit(self.path).path
        work = self.server.workspace
        try:
            if path in ("/", "/app.js", "/style.css"):
                file = UI / ("index.html" if path == "/" else path[1:])
                content = mimetypes.guess_type(file)[0] or "application/octet-stream"
                self.reply(200, file.read_bytes(), content + "; charset=utf-8")
            elif path == "/api/state":
                self.reply_json({"token": work.token, **work.snapshot()})
            elif path.startswith("/api/preview/"):
                data = work.preview_image(path.rsplit("/", 1)[-1])
                self.reply(200, data, "image/jpeg") if data else self.reply(404, b"", "text/plain")
            elif path == "/api/download" and work.delivery:
                delivery = work.delivery
                with delivery.open("rb") as source:
                    self.send_response(200)
                    self.send_header("Content-Type", "application/zip")
                    self.send_header("Content-Length", str(delivery.stat().st_size))
                    self.send_header("Content-Disposition", f'attachment; filename="{delivery.name}"')
                    self.send_header("Cache-Control", "no-store")
                    self.end_headers()
                    shutil.copyfileobj(source, self.wfile)
            else:
                self.reply_json({"error": "没有这个文件"}, 404)
        except (BrokenPipeError, ConnectionResetError):
            pass
        except (OSError, ValueError) as exc:
            self.reply_json({"error": str(exc)}, 500)

    def do_POST(self):
        host = self.headers.get("Host", "")
        origin = self.headers.get("Origin")
        work = self.server.workspace
        if (not self.local_host() or (origin and origin != f"http://{host}")
                or not secrets.compare_digest(self.headers.get("X-Workbench-Token", ""), work.token)):
            self.reply_json({"error": "会话过期或来源不匹配，请重新打开工作台"}, 403)
            return
        path = urlsplit(self.path).path
        try:
            if path == "/api/pose":
                self.reply_json(pose_control.handle(work, self.body_json()))
                return
            if path == "/api/start":
                work.start(self.body_json()["name"])
            elif path == "/api/reply":
                body = self.body_json()
                work.reply(body["id"], body.get("value", ""), body.get("skip", False))
            elif path == "/api/stop":
                work.stop()
            elif path == "/api/export":
                work.export()
            elif path.startswith("/api/form/"):
                name = path.rsplit("/", 1)[-1]
                with work.lock:
                    if work.exporting:
                        raise Busy("等 ZIP 生成后再修改表单")
                    save_form(work.session, name, self.body_json())
            elif path.startswith("/api/files/"):
                _, _, _, group, slot = path.split("/")
                with work.lock:
                    if work.exporting:
                        raise Busy("等 ZIP 生成后再上传附件")
                    filename = unquote(self.headers.get("X-Filename", ""))
                    self.connection.settimeout(45)
                    saved = keep_attachment(work.session, group, slot, filename, self.rfile,
                                            int(self.headers.get("Content-Length", "0")))
                self.reply_json({"saved": saved})
                return
            else:
                self.reply_json({"error": "没有这个操作"}, 404)
                return
            self.reply_json({"ok": True})
        except Busy as exc:
            self.reply_json({"error": str(exc)}, 409)
        except (OSError, ValueError, KeyError, TypeError) as exc:
            self.reply_json({"error": str(exc)}, 400)

    def log_message(self, fmt, *args):
        if not self.path.startswith(("/api/preview/", "/api/state")):
            super().log_message(fmt, *args)


def main():
    parser = argparse.ArgumentParser(description="OpenArm calib_02 补测工作台")
    parser.add_argument("--port", type=int, default=8765)
    parser.add_argument("--session", type=Path, default=Path.home() / "openarm_calibration" / "calib_02")
    args = parser.parse_args()
    workspace = Workbench(args.session.resolve())
    with exclusive_file(workspace.session / ".workbench.lock", "当前会话已有工作台运行"), \
            Server(args.port, workspace) as server:
        print(f"补测工作台 http://127.0.0.1:{server.server_port}", flush=True)
        print(f"当前会话 {workspace.session}", flush=True)
        try:
            server.serve_forever()
        except KeyboardInterrupt:
            workspace.stop()
            with workspace.lock:
                process = workspace.process
            if process:
                process.wait(timeout=25)


if __name__ == "__main__":
    main()
