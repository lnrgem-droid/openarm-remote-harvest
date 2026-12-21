"""Process boundaries for both desktop clients. No motor commands here."""
from contextlib import contextmanager
import fcntl
import json
import os
from pathlib import Path
import select
import sys
import time
import uuid

STATE = Path.home() / '.local/state/openarm'
LIFECYCLE = Path('/tmp/openarm-teleop-lifecycle.lock')
DAILY = Path('/tmp/openarm-daily-teleop.lock')
_OPERATION = None


def begin(operation, profile):
    global _OPERATION
    _OPERATION = (operation, profile, uuid.uuid4().hex, time.monotonic())


def timed_event(event):
    if not _OPERATION:
        return event
    operation, profile, request_id, started = _OPERATION
    elapsed = round(time.monotonic() - started, 3)
    message = str(event.get('message') or '')
    if message:
        try:
            STATE.mkdir(mode=0o700, parents=True, exist_ok=True)
            record = dict(unix_s=round(time.time(), 3), operation=operation, profile=profile,
                          request_id=request_id, elapsed_s=elapsed, event=event.get('event'),
                          ok=event.get('ok'), message=message[:500])
            with (STATE / 'teleop-lifecycle.jsonl').open('a', encoding='utf-8') as stream:
                stream.write(json.dumps(record, ensure_ascii=False) + '\n')
        except OSError:
            pass  # Timing logs are optional. Disable receipts are handled separately.
        message = f'{elapsed:.1f} 秒 · {message}'
    return dict(event, elapsed_s=elapsed, message=message)


def lock_now(stream):
    fcntl.flock(stream, fcntl.LOCK_EX | fcntl.LOCK_NB)


@contextmanager
def operator_action(action, profile, progress, *, cancel_on_stdin_close=False):
    """A confirmed STOP in either window asks the START owner to yield.

    File locks disappear on exit. No stale stop flag, process signals or
    delayed restart. Keep existing global locks for old CLI/cleanup clients.
    """
    stopping = action == 'stop'
    priority = LIFECYCLE.with_name(f'openarm-teleop-stop-{os.getuid()}-{profile}.lock')
    with priority.open('a') as stop, LIFECYCLE.open('a') as owner, DAILY.open('a') as daily:
        if stopping:
            try:
                # A start may be in the short shared check below.
                try:
                    lock_now(stop)
                except BlockingIOError:
                    time.sleep(.02)
                    lock_now(stop)
            except BlockingIOError:
                raise RuntimeError('另一个窗口正在停止遥操，请等待其核验结果') from None

        def check_cancel():
            if cancel_on_stdin_close and select.select([sys.stdin], [], [], 0)[0]:
                raise RuntimeError('已收到停止请求，启动程序交还控制权')
            try:
                fcntl.flock(stop, fcntl.LOCK_SH | fcntl.LOCK_NB)
            except BlockingIOError:
                raise RuntimeError('另一窗口已请求停止，本次启动取消') from None
            fcntl.flock(stop, fcntl.LOCK_UN)

        deadline = time.monotonic() + 15
        announced = False
        for stream in (owner, daily):
            while True:
                try:
                    lock_now(stream)
                    break
                except BlockingIOError:
                    if not stopping:
                        raise RuntimeError('另一窗口正在启停或清理遥操，本次未重复启动') from None
                    if time.monotonic() >= deadline:
                        raise RuntimeError('旧操作尚未退出，未取得停止权限。请保持支撑，核实状态后再点停止') from None
                    if not announced:
                        progress('已请求停止，正在等待原操作交还控制权…')
                        announced = True
                    time.sleep(.05)
        if not stopping:
            check_cancel()
        yield check_cancel


def stop_verified(event):
    devices = event.get('devices') or {}
    return (event.get('ok') is True and not event.get('verification_pending')
            and all((devices.get(side) or {}).get('ok') is True
                    and (devices.get(side) or {}).get('verified') is True
                    and (devices.get(side) or {}).get('control_stopped', True) is True
                    for side in ('host', 'follower')))


def describe_pending(receipt):
    """Do not render a saved subprocess command or an earlier success as live proof."""
    labels = [('host', '主端'), ('follower', '从端')]
    devices = receipt.get('devices') or {}
    missing = [name for key, name in labels if (devices.get(key) or {}).get('verified') is not True]
    return '上次停止待核验 · ' + ('、'.join(missing) or '最终状态') + '未确认。请保持支撑，点击“停止遥操并失能”复核。'


def startup_stage(cursor):
    """Progress only, never evidence of successful startup."""
    if not cursor:
        return None
    path, identity, offset = cursor
    try:
        with path.open('rb') as stream:
            stat = os.fstat(stream.fileno())
            if (identity and identity != (stat.st_dev, stat.st_ino)) or stat.st_size < offset:
                return None
            stream.seek(max(offset, stat.st_size - 16384))
            lines = stream.read(16384).decode(errors='replace').splitlines()
    except OSError:
        return None
    for line in reversed(lines):
        if '正在等待本会话的持续电机健康检查' in line:
            return '正在核验本次会话的持续电机反馈'
        if '正在复查正常跟随增益' in line:
            return '正在复核实际跟随位置'
        if line.startswith('[') and '/6] ' in line:
            return line[:140]
        if line.startswith('启动前检查两端电机'):
            return '正在复核两端电机供电与反馈'
    return None
