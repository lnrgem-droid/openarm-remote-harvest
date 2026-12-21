#!/usr/bin/env python3
"""Retire the identified follower processes during an explicit operator stop.

Internal helper for cleanup_rebooted_teleop and stop_without_gateway. Callers
must confirm isolation, verify disabled drives, or obtain controller shutdown
acknowledgement and separately verify the drives. Never run standalone.
Uses pidfds to avoid signaling a reused PID. No CAN, ROS, or process-group kill.
"""
import json
import os
from pathlib import Path
import select
import signal
import sys


PAYLOAD = ('/home/nvidia/dev/openarm-remote-harvest/ros2_robot/install_act_saved_start/'
           'remote_teleop_runtime/lib/remote_teleop_runtime/right-payload-comp')


def payload_pid(identities):
    """Only the deployed node with this exact argv and a verified parent is optional."""
    found = None
    for pid, item in identities.items():
        args = item['argv']
        if not any(Path(a).name == 'right-payload-comp' for a in args):
            continue
        parent = identities.get(str(item.get('parent_pid'))) or {}
        argv = args[:-1] if args and args[-1] == '' else args
        if (found is not None or argv != ['/usr/bin/python3', PAYLOAD, '--ros-args',
                                          '-r', '__node:=right_payload_comp']
                or type(item.get('parent_pid')) is not int
                or parent.get('argv', [])[:5] != ['/usr/bin/python3', '/opt/ros/humble/bin/ros2',
                    'launch', 'remote_teleop_runtime', 'bimanual_follower.launch.py']
                or not 0 < parent['start_ticks'] <= item['start_ticks']):
            raise ValueError('右臂负载补偿的路径、参数或父进程不符，未清理')
        found = pid
    return found


def process_identity(pid):
    p = Path('/proc') / str(pid)
    try:
        stat = (p / 'stat').read_text().rsplit(')', 1)[1].split()
        args = (p / 'cmdline').read_bytes().decode().split('\0')
        item = {'start_ticks': int(stat[19]), 'argv': args}
        if any(Path(a).name == 'right-payload-comp' for a in args):
            item['parent_pid'] = int(stat[1])
        return item
    except FileNotFoundError:
        return None


def terminate_exact(e, *, audit_only=False):
    if Path('/proc/sys/kernel/random/boot_id').read_text().strip() != e['boot_id']:
        raise RuntimeError('Jetson 启动身份已变化，未清理')
    expected = e['process_identities']
    if not expected or len(expected) > 4 + int(payload_pid(expected) is not None):
        raise RuntimeError('待清理进程集合无效')
    handles = {}
    try:
        # Open handles before the final identity check, closing the PID reuse race.
        for pid, value in expected.items():
            handles[pid] = os.pidfd_open(int(pid), 0)
            if process_identity(pid) != value:
                raise RuntimeError('机械臂进程已替换，未清理')
        # A launch process must not own unlisted children, since its graceful
        # shutdown can signal children. Refuse instead of touching other work.
        for p in Path('/proc').iterdir():
            if not p.name.isdigit() or p.name in expected:
                continue
            try:
                parent = p.joinpath('stat').read_text().rsplit(')', 1)[1].split()[1]
                if parent in expected:
                    raise RuntimeError(f'遥操进程 {parent} 有未核验的子进程 PID {p.name}，未清理')
            except FileNotFoundError:
                pass
        for pid, value in expected.items():
            if process_identity(pid) != value:
                raise RuntimeError('信号发送前进程身份已变化，未清理')
        if audit_only:
            return {'checked_pids': sorted(expected)}
        for fd in handles.values():
            try:
                signal.pidfd_send_signal(fd, signal.SIGTERM)
            except ProcessLookupError:
                pass  # Exact process already exited; never signal its replacement.
        poll = select.poll()
        for fd in handles.values():
            poll.register(fd, select.POLLIN)
        import time
        pending = set(handles.values()); deadline = time.monotonic() + 16
        while pending and time.monotonic() < deadline:
            for fd, event in poll.poll(200):
                if event & select.POLLIN:
                    pending.discard(fd); poll.unregister(fd)
        if pending:
            raise RuntimeError('部分遥操进程尚未退出；未启动新控制器，可重新点击停止或清理重试')
        return {'stopped_pids': sorted(expected), 'started_controllers': False}
    finally:
        for fd in handles.values():
            os.close(fd)


if __name__ == '__main__':
    print(json.dumps(terminate_exact(json.load(sys.stdin), audit_only=sys.argv[1:] != ['--retire'])))
