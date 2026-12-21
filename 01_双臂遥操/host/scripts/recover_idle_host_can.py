"""One operator-initiated retry for a reconnected, silent leader channel.

Never reset a motor, change bit timing, enable a drive or start a controller.
The caller holds both lifecycle locks and must repeat normal startup checks.
"""
import json
import os
from pathlib import Path
import subprocess
import time

from preflight_motor_feedback import authorize_host_can
from stop_idle_drives import bus_identity, check_idle, finish_drives
from stop_faulted_teleop import empty_session, host_identity, follower_identity

BUSES = ('can0', 'can1')


def silent_bus(report):
    motors = report.get('motors') or {}
    if set(motors) != {f'{bus}/{j}' for bus in BUSES for j in range(1, 9)}:
        return None
    for bus, other in (BUSES, BUSES[::-1]):
        missing = [motors[f'{bus}/{j}'] for j in range(1, 9)]
        healthy = [motors[f'{other}/{j}'] for j in range(1, 9)]
        if (all(m.get('missing_feedback') is True and m.get('disabled') is False
                and 'states' not in m for m in missing)
                and all(m.get('disabled') is True and m.get('states') == [0, 0, 0]
                        and not m.get('error') for m in healthy)):
            return bus
    return None


def box_identity():
    pair = tuple(bus_identity(b) for b in BUSES)
    if pair[0][0] != pair[1][0] or pair[0][1] == pair[1][1]:
        raise RuntimeError('主臂双通道盒身份异常，未重连')
    return pair


def idle_link(bus):
    # No traffic since enumeration, failed transmissions and no other CAN subscribers.
    link = json.loads(subprocess.run(['ip', '-j', '-d', '-s', 'link', 'show', bus],
        check=True, capture_output=True, text=True, timeout=3).stdout)[0]
    stats = link['stats64']
    errors = link['linkinfo']['info_data']['berr_counter']
    return (stats['rx']['packets'] == 0 and stats['tx']['packets'] >= 24
            and errors['tx'] >= 128 and errors['rx'] == 0
            and any(line.split()[:2] == ['0', 'current'] and '(CRCV)' in line
                    for line in Path('/proc/net/can/stats').read_text().splitlines()))


def change_link(bus, state):
    return subprocess.run(['sudo', '-n', 'ip', 'link', 'set', 'dev', bus, state],
                          capture_output=True, text=True, timeout=5, env={**os.environ, 'LC_ALL': 'C'})


def retry_silent_host(config, evidence, inspect_fn, progress, check_cancel, *, report=None):
    if (config['profile'] != 'jetson' or tuple(config['host_interfaces']) != BUSES
            or not empty_session(evidence, config) or not evidence.get('host_boot_id')
            or not evidence['remote'].get('boot_id') or evidence['remote'].get('recorder_idle') is not True
            or evidence.get('host_can_ok') is not True or evidence['remote'].get('can_ok') is not True):
        return False
    boot = evidence['host_boot_id']
    check_cancel()
    if report is None:
        report = finish_drives('host', list(BUSES), boot, disable_enabled=False)
        if report.get('ok') is True:
            return True  # Feedback returned during the read-only check.
    bus = silent_bus(report)
    if not bus:
        return False
    label = ('右主臂' if bus == 'can0' else '左主臂') + ' ' + bus
    box = box_identity()

    def guard():
        now = inspect_fn(config['peer'])['evidence']
        if (not empty_session(now, config) or now['remote'].get('recorder_idle') is not True
                or now['remote'].get('can_ok') is not True or now.get('host_can_ok') is not True
                or host_identity(now) != host_identity(evidence)
                or follower_identity(now) != follower_identity(evidence)
                or now.get('power_down_receipt') != evidence.get('power_down_receipt')):
            raise RuntimeError('控制会话、录制状态或停止记录变化，已取消重连')
        check_idle(boot)
        check_cancel()
        if box_identity() != box or not idle_link(bus):
            raise RuntimeError(label + ' 接口状态改变或仍在使用，未重连。请检查电机供电和 CAN 线')

    progress({'message': label + ' 8/8 电机无反馈，正在检查是否可单独重连该接口…'})
    guard()
    result = change_link(bus, 'down')
    if result.returncode and 'a password is required' in result.stderr:
        progress({'message': '请在系统密码窗口授权恢复 ' + label + '，不会修改零点或控制参数。'})
        authorize_host_can()
        guard()
        result = change_link(bus, 'down')
    if result.returncode:
        raise RuntimeError(label + ' 重连未获授权或失败，请检查该臂供电、急停及 CAN 接线，并在桌面控制台重试')
    # Always restore the same link after bringing it down, even on a STOP request.
    # Do not configure or activate a replacement adapter.
    root = Path('/sys/class/net') / bus
    if ((root / 'device').resolve().parent, int((root / 'ifindex').read_text())) != box[BUSES.index(bus)]:
        raise RuntimeError(label + ' 设备已更换，已取消恢复')
    if change_link(bus, 'up').returncode or box_identity() != box:
        raise RuntimeError(label + ' 未能重新启用，请检查 CAN 盒后再开始')
    check_cancel()
    time.sleep(.35)
    check_idle(boot)
    check_cancel()
    fresh = finish_drives('host', list(BUSES), boot, disable_enabled=False)
    if fresh.get('ok') is not True:
        raise RuntimeError(label + ' 已重连一次，仍未确认失能。请检查该臂电源、急停及 CAN 插头。'
                           + str(fresh.get('error') or ''))
    progress({'message': label + ' 通信已恢复，正在重新核验两端全部电机。'})
    return True
