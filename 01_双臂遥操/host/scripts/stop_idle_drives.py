"""Finish an explicit torque-off after this computer's teleop controllers exit."""
import errno
import json
import os
from pathlib import Path
import socket
import stat
import struct
import subprocess

from check_motor_enable import SO_TIMESTAMPNS
from preflight_motor_feedback import MissingFeedback, endpoint, read_motor_feedback


def check_idle(boot):
    if Path('/proc/sys/kernel/random/boot_id').read_text().strip() != boot:
        raise RuntimeError('电脑已重启，请重新点击停止')
    for proc in Path('/proc').glob('[0-9]*/cmdline'):
        try:
            args = proc.read_bytes().decode().split('\0')
        except (FileNotFoundError, ProcessLookupError, UnicodeDecodeError):
            continue
        names = {Path(arg).name for arg in args}
        if names & {'openarm_gravity_pd_node', 'remote-teleop-leader', 'remote-teleop-follower',
                    'remote-teleop-follower-watchdog', 'right-payload-comp', 'bimanual_leader.launch.py',
                    'bimanual_follower.launch.py', 'left_only_leader.launch.py', 'left_only_follower.launch.py',
                    'run_bimanual_remote_feedback.sh'}:
            raise RuntimeError('仍存在机械臂控制进程，未接管总线')


def remove_stale_runtime(boot, path=Path('/tmp/openarm_remote_runtime.sock')):
    """Only retire the dead gateway's socket after proving it cannot receive."""
    check_idle(boot)
    try:
        before = path.lstat()
    except FileNotFoundError:
        return
    if not stat.S_ISSOCK(before.st_mode) or before.st_uid != os.getuid():
        raise RuntimeError('遥操接口文件身份不符')
    with socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM) as sock:
        try:
            sock.connect(str(path))
        except FileNotFoundError:
            return
        except OSError as exc:
            if exc.errno != errno.ECONNREFUSED:
                raise
        else:
            raise RuntimeError('遥操接口仍在使用')
    check_idle(boot)
    after = path.lstat()
    if (after.st_dev, after.st_ino, after.st_ctime_ns) != (before.st_dev, before.st_ino, before.st_ctime_ns):
        raise RuntimeError('遥操接口已被替换')
    path.unlink()


def adapter(bus):
    device = Path('/sys/class/net') / bus / 'device'
    if not device.exists():
        raise RuntimeError(f'未检测到 {bus} 的 CAN 适配器，无法确认双通道接线和失能状态')
    usb = device.resolve().parent
    if ((usb / 'idVendor').read_text().strip(), (usb / 'idProduct').read_text().strip()) != ('0c72', '0011'):
        raise RuntimeError(f'{bus} 机械臂 CAN 盒身份不匹配')
    return usb


def bus_identity(bus):
    usb = adapter(bus)
    link = json.loads(subprocess.run(['ip', '-j', '-d', 'link', 'show', bus],
        capture_output=True, text=True, timeout=3, check=True).stdout)[0]
    data = link['linkinfo']['info_data']
    if ('UP' not in link['flags'] or data['state'] != 'ERROR-ACTIVE' or 'FD' not in data['ctrlmode']
            or data['bittiming']['bitrate'] != 1000000 or data['data_bittiming']['bitrate'] != 5000000):
        raise RuntimeError(f'{bus} CAN 通信不可用')
    return usb, link['ifindex']


def stop_motor(sock, bus, motor, arm, check, *, disable_enabled):
    def sample():
        return read_motor_feedback(sock, bus, motor, arm, {})

    states = [sample()]
    if states == [1] and disable_enabled:
        check()
        # Same disable-only CAN FD frame as OpenArm's CanPacketEncoder.
        sock.send(struct.pack('=IBBBB64s', motor, 8, 1, 0, 0, b'\xff' * 7 + b'\xfd'))
        states = [sample()]
    states.extend(sample() for _ in range(2))
    return {'states': states, 'disabled': states == [0, 0, 0]}


def finish_drives(side, buses, boot, *, disable_enabled=False):
    check_idle(boot)
    if (side, tuple(buses)) not in {('host', ('can0', 'can1')), ('follower', ('can1', 'can2')),
                                    ('follower', ('can0', 'can1'))}:
        raise RuntimeError('未识别的机械臂接线')
    if adapter(buses[0]) != adapter(buses[1]):
        raise RuntimeError('两路 CAN 不属于同一只双通道盒')
    motors = {}
    errors = []
    repaired = []
    if disable_enabled:
        # A re-enumerated USB adapter returns with both channels down.
        # Restore only idle, identified CAN links, then verify each drive below.
        links = endpoint(side, buses, repair=True)
        repaired = links['repaired']
        if not links['ok']:
            errors.append(links['error'])
        check_idle(boot)
    for bus, arm in zip(buses, ('右臂', '左臂')):
        try:
            before = bus_identity(bus)
            def check():
                check_idle(boot)
                if bus_identity(bus) != before:
                    raise RuntimeError('查询期间 CAN 盒已改变')
            with socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW) as sock:
                sock.setsockopt(socket.SOL_CAN_RAW, socket.CAN_RAW_FD_FRAMES, 1)
                sock.setsockopt(socket.SOL_SOCKET, SO_TIMESTAMPNS, 1)
                sock.setsockopt(socket.SOL_CAN_RAW, 2, struct.pack('=I', 0x1fffffff))
                sock.bind((bus,))
                sock.setblocking(False)
                for motor in range(1, 9):
                    key = f'{bus}/{motor}'
                    # Only the addressed drive's fresh feedback can prove its state.
                    sock.setsockopt(socket.SOL_CAN_RAW, socket.CAN_RAW_FILTER,
                                    struct.pack('=II', 0x10 + motor, 0xc00007ff))
                    try:
                        motors[key] = stop_motor(sock, bus, motor, arm, check, disable_enabled=disable_enabled)
                    except MissingFeedback as exc:
                        motors[key] = {'disabled': False, 'missing_feedback': True, 'error': str(exc)}
                    except (OSError, RuntimeError) as exc:
                        motors[key] = {'disabled': False, 'error': str(exc)}
            check()
        except (OSError, ValueError, RuntimeError, subprocess.SubprocessError) as exc:
            errors.append(f'{bus} {exc}')
            for motor in range(1, 9):
                motors[f'{bus}/{motor}'] = {'disabled': False, 'error': str(exc)}
    check_idle(boot)
    pending = [key for key, value in motors.items() if not value['disabled']]
    if pending:
        first = motors[pending[0]].get('error', '仍有使能反馈')
        errors.append(f'{16-len(pending)}/16 已确认失能。待核验 {", ".join(pending)}。{first}')
    return {'ok': not pending, 'verified': not pending, 'acknowledged': not pending,
            'motors': motors, 'repaired': repaired, 'error': '；'.join(errors) or None}
