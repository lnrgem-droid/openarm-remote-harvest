"""Shared background clients for the collection UI and standalone panel."""
import json
import os
from pathlib import Path
import queue
import select
import subprocess
import threading
import time

_teleop_root = Path(__file__).resolve().parents[1]


class PowerDownClient:
    """Read coordinator progress off the Tk thread; never access robot hardware here."""
    script_name = "power_down_arms.py"
    timeout_s = 150
    operation_flag = "--confirm"
    cancel_on_stop = False

    def __init__(self, args):
        self.args = args
        self.events = queue.Queue()
        self.pending = False

    def start(self):
        if self.pending:
            return False
        if self.cancel_on_stop:
            reader, writer = os.pipe()
            self.cancel_reader = os.fdopen(reader, "rb")
            self.cancel_writer = os.fdopen(writer, "wb")
        self.pending = True
        threading.Thread(target=self._run, daemon=True, name="arm-power-down").start()
        return True

    def _run(self):
        process = None
        completed = False
        try:
            command = ["/usr/bin/python3", str(_teleop_root / "scripts" / self.script_name),
                       self.operation_flag, "--jetson", self.args.jetson_ssh,
                       "--profile", getattr(self.args, "teleop_profile", "jetson"),
                       "--recorder", f"tcp://{self.args.jetson}:{self.args.record_port}"]
            if self.cancel_on_stop:
                command.append("--cancel-on-stdin-close")
            process = subprocess.Popen(command, stdin=self.cancel_reader if self.cancel_on_stop else None,
                                       stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
            deadline = time.monotonic() + self.timeout_s
            buffer = b""
            detail = ""
            while time.monotonic() < deadline:
                if not select.select([process.stdout], [], [], .2)[0]:
                    continue
                chunk = os.read(process.stdout.fileno(), 65536)
                if not chunk:
                    break
                buffer += chunk
                while b"\n" in buffer:
                    line, buffer = buffer.split(b"\n", 1)
                    detail = line.decode(errors="replace")[-500:]
                    try:
                        event = json.loads(line)
                    except ValueError:
                        continue
                    if isinstance(event, dict) and event.get("event") in {"progress", "device_result", "complete"}:
                        self.events.put(event)
                        completed = completed or event["event"] == "complete"
            if not completed:
                raise RuntimeError("操作结果未确认（进程退出或超时），不会自动重试。" + detail)
        except Exception as exc:
            self.events.put({"event": "complete", "ok": False, "message": str(exc)})
        finally:
            if process is not None:
                if process.poll() is None:
                    process.terminate()  # The coordinator only; never kill a control service.
                try:
                    process.wait(timeout=3)
                except subprocess.TimeoutExpired:
                    process.kill(); process.wait(timeout=2)
                process.stdout.close()
            if self.cancel_on_stop:
                self.cancel_reader.close()
                self.cancel_writer.close()
            self.pending = False


class TeleopStartClient(PowerDownClient):
    cancel_on_stop = True

    def cancel_for_stop(self):
        if self.pending:
            self.cancel_writer.close()

    script_name = "start_teleop_from_console.py"
    timeout_s = 300


class RebootCleanupClient(PowerDownClient):
    script_name = "cleanup_rebooted_teleop.py"
    operation_flag = "--confirm-power-off"
    timeout_s = 90


class TeleopStatusClient(TeleopStartClient):
    cancel_on_stop = False
    operation_flag = "--status"
    timeout_s = 30


def arm_teleop_label(status, side):
    name = '左臂' if side == 'left' else '右臂'
    c = status.get('collection') or {}
    if status.get('teleop_ready') is not True:
        return name+'遥操未就绪'
    home = c.get('standard_home') or {}
    if home.get('side') == side and home.get('busy'):
        return name+('正在接回跟随' if home.get('phase') == 'handover' else '回位未完成')
    if side in c.get('transitioning_arms', []):
        return name+'正在接回跟随'
    if c.get(side+'_mode') == 'RETURNING':
        return name+'低速回位中'
    if c.get(side+'_mode') == 'FOLLOW' and (status.get('follow_enabled') or {}).get(side, True):
        return name+'可遥操'
    return name+'保持（不可遥操）'


class ReadOnlyMonitor:
    """No camera, recorder or posture-command dependencies in the standalone UI."""
    def __init__(self, peer):
        self.peer = peer
        self.stop = threading.Event()
        self.sample = (0., {})

    def start(self):
        threading.Thread(target=self._poll, name='teleop-read-only', daemon=True).start()

    def _poll(self):
        from read_remote_teleop_status import read_status
        from teleop_readiness import apply_current_report
        while not self.stop.is_set():
            started = time.monotonic()
            try:
                status = read_status(self.peer)
                value = dict(apply_current_report(status), connected=True)
            except (OSError, ValueError, TypeError, AttributeError, subprocess.SubprocessError):
                value = dict(connected=False, teleop_ready=False)
            self.sample = (started, value)
            self.stop.wait(.35 if value.get('connected') else .8)

    def snapshot(self):
        stamp, value = self.sample
        if time.monotonic() - stamp > 1.5:
            return dict(connected=False, teleop_ready=False)
        return dict(value)
