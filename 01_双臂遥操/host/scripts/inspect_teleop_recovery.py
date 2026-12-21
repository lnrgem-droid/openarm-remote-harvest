#!/usr/bin/env python3
"""Read-only recovery evidence. Never enables motors, resets faults or restarts.

A rebooted empty follower, or an all-drives-disabled old action-timeout session,
can be reinitialized ONLY after operator confirmation and a second observation.
"""
import argparse
import json
import math
import os
from pathlib import Path
import socket
import subprocess
import tempfile
import time
import uuid
import sys


POWER_DOWN_RECEIPT = Path.home() / '.local/state/openarm/last-power-down.json'


def connection_config():
    """One explicit wiring profile shared by start, stop and their evidence."""
    name = os.environ.get('OPENARM_TELEOP_PROFILE', 'jetson')
    if name not in ('jetson', 'host-test'):
        raise ValueError('unknown teleoperation profile')
    test = name == 'host-test'
    return {'profile': name,
            'service': 'openarm-host-test-teleop.service' if test else 'openarm-remote-teleop.service',
            'peer': 'openarm-follower-test' if test else 'openarm-jetson',
            'peer_ip': '192.0.2.3' if test else '192.0.2.2',
            'host_interfaces': ['can0', 'can1'],
            'follower_interfaces': ['can0', 'can1'] if test else ['can1', 'can2'],
            'recorder_python': ('/home/openarm' if test else '/home/nvidia') +
                               '/miniconda3/envs/lerobot/bin/python'}


def buses_by_side():
    config = connection_config()
    return (('host', config['host_interfaces']), ('follower', config['follower_interfaces']))


def read_power_down_receipt():
    try:
        value = json.loads(POWER_DOWN_RECEIPT.read_text())
        return value if isinstance(value, dict) else None
    except (OSError, ValueError):
        return None


def consume_power_down_receipt(expected_id):
    receipt = read_power_down_receipt()
    if not receipt or receipt.get('shutdown_id') != expected_id or receipt.get('consumed') is not False:
        raise RuntimeError('正常下电记录已改变，取消恢复')
    receipt['consumed'] = True
    receipt['consumed_unix_s'] = time.time()
    atomic_receipt(receipt)


def atomic_receipt(receipt):
    import os
    POWER_DOWN_RECEIPT.parent.mkdir(parents=True, exist_ok=True)
    temporary = POWER_DOWN_RECEIPT.with_suffix('.pending')
    with temporary.open('w') as stream:
        json.dump(receipt, stream, ensure_ascii=False, indent=2)
        stream.flush(); os.fsync(stream.fileno())
    temporary.replace(POWER_DOWN_RECEIPT)
    directory_fd = os.open(POWER_DOWN_RECEIPT.parent, os.O_RDONLY | os.O_DIRECTORY)
    try:
        os.fsync(directory_fd)
    finally:
        os.close(directory_fd)


def verified_endpoint(report, buses):
    if not isinstance(report, dict) or any(report.get(key) is not True for key in ('ok', 'verified', 'acknowledged')):
        return False
    motors = report.get('motors')
    expected = {f'{bus}/{motor}' for bus in buses for motor in range(1, 9)}
    if not isinstance(motors, dict) or set(motors) != expected:
        return False
    return all(isinstance(sample, dict) and sample.get('disabled') is True
               and sample.get('states') == [0, 0, 0]
               and all(type(value) is int for value in sample['states']) for sample in motors.values())


def verified_disable_reports(devices):
    return (isinstance(devices, dict) and set(devices) == {'host', 'follower'}
            and all(verified_endpoint(devices[side], buses) for side, buses in buses_by_side()))


def stopped_leader_receipt(receipt):
    unit = receipt.get('host_unit_before_stop') or {}
    return (receipt.get('schema_version') == 2
            and receipt.get('devices', {}).get('host', {}).get('verification_method') == 'stopped_leader_refresh'
            and unit.get('ActiveState') in ('inactive', 'failed')
            and unit.get('MainPID') == '0' and unit.get('ControlGroup') == ''
            and receipt.get('host_control_processes') == [])


def known_power_down_eligible(e, *, allow_active_checkpoint=False):
    """Historical disable evidence is valid only for the exact stopped session.

    This grants an operator-confirmed restart, never a current motor-health claim.
    Disabled motors may stop broadcasting; UNKNOWN alone grants no exception.
    """
    return _match_stop_evidence(e, allow_active_checkpoint=allow_active_checkpoint)


CLOCK_WORKER_ERROR = 'RuntimeError: kernel receive clock changed; explicit restart required'


def clock_worker_failed(status):
    return (isinstance(status, dict) and isinstance(status.get('io_diagnostics'), dict)
            and status.get('state') == 'FAULT' and type(status.get('fault_bits')) is int
            and status.get('fault_bits') == 16 and status.get('leader_session_id') is None
            and status.get('reason') == 'follower I/O worker stopped: ' + CLOCK_WORKER_ERROR
            and status['io_diagnostics'].get('worker_error') == CLOCK_WORKER_ERROR)


def clock_stop_identity(e):
    """Identify a dead receiver for verified shutdown only, never RUN or reset."""
    from recover_powered_session import known_owners
    try:
        r = e['remote']
        s = r['status']
        config = connection_config()
        unit = e['host_unit']
        if (not clock_worker_failed(s) or e.get('profile') != config['profile']
                or e.get('peer') != config['peer'] or e.get('ssh_ok') is not True
                or e.get('host_can_ok') is not True or r.get('can_ok') is not True
                or not e.get('host_boot_id') or not r.get('boot_id')
                or unit.get('LoadState') != 'loaded' or not unit.get('InvocationID')
                or r.get('recorder_idle') is not True or r.get('runtime_socket_exists') is not True
                or not known_owners(r, config, gateway=True)):
            return None
        active_host = (unit['ActiveState'] == 'active' and int(unit['MainPID']) > 1
                       and bool(unit['ControlGroup']) and bool(e['local_control_processes']))
        stopped_host = (unit['ActiveState'] in ('inactive', 'failed') and unit['MainPID'] == '0'
                        and unit['ControlGroup'] == '' and e['local_control_processes'] == [])
        if not (active_host or stopped_host):
            return None
        c = s['collection']
        if (c['recording'] is not None or c['transitioning_arms'] != []
                or c['return_phase'] != 'idle' or c['left_static_hold_phase'] != 'idle'
                or c['left_mode'] != 'FOLLOW' or c['right_mode'] != 'FOLLOW'
                or any(c[key] is not False for key in
                       ('left_align_active', 'left_master_align_active', 'right_master_align_active'))):
            return None
        w = r['clock_stop_watchdog']
        first = w['first_fault']
        hb = first['heartbeat']
        # A rejected diagnostic can coexist with the original heartbeat fault.
        # It permits explicit verified STOP only. START never consumes it live.
        reasons = {80: 'controller process heartbeat timeout',
                   88: 'local watchdog input rejected: unsupported local schema version'}
        if (w['reply_to'] != {'type': 'command', 'command': 'status'}
                or w['state'] != 'FAULT' or type(w['fault_bits']) is not int
                or w['fault_bits'] not in reasons or w['reason'] != reasons[w['fault_bits']]
                or first['state'] != 'FAULT' or first['fault_bits'] != 80
                or first['reason'] != reasons[80] or w['diagnostics']['heartbeat'] != hb
                or hb['can_ok'] is not True or hb['estop_active'] is not False
                or w['watchdog_session_id'] != first['watchdog_session_id']
                or w['leader_session_id'] != hb['leader_session_id']
                or not 0 <= s['io_diagnostics']['last_action_safe_rx_ns'] - hb['last_action_rx_ns'] < 150_000_000):
            return None
        ids = dict(watchdog=w['watchdog_session_id'], controller=hb['controller_session_id'],
                   leader=w['leader_session_id'], last_action=hb['last_action_rx_ns'],
                   first_fault=first['detected_monotonic_ns'], fault_bits=w['fault_bits'])
        return ids if all(type(v) is int and v > 0 for v in ids.values()) else None
    except (KeyError, TypeError, ValueError, AttributeError):
        return None


def stopped_watchdog_cleanup(e):
    """Admit only cleanup of the exact disabled session, never a RUN or reset."""
    if not _match_stop_evidence(e, cleanup_watchdog=True):
        return False
    from recover_powered_session import known_owners
    try:
        config = connection_config()
        remote = e['remote']
        status = remote['status']
        if e['power_down_receipt'].get('clock_stop_identity'):
            return True  # Exact session, disabled drives and stopped host checked above.
        first = status['first_fault']
        heartbeat = first['heartbeat']
        receipt = e['power_down_receipt']
        collection = status['collection']
        return (receipt.get('phase') == 'drives_disabled' and stopped_leader_receipt(receipt)
                and e.get('peer') == config['peer'] and receipt.get('peer') == config['peer']
                and e['host_unit'].get('LoadState') == 'loaded'
                and bool(receipt.get('host_boot_id')) and bool(receipt.get('remote_boot_id'))
                and status.get('state') == 'FAULT' and type(status['fault_bits']) is int
                and status['fault_bits'] == 210 and status.get('reason') == 'controller reports CAN failure'
                and type(first['fault_bits']) is int and first['fault_bits'] == 80
                and first.get('reason') == 'controller process heartbeat timeout'
                and heartbeat.get('can_ok') is True and heartbeat.get('estop_active') is False
                and type(heartbeat['leader_session_id']) is int and heartbeat['leader_session_id'] > 0
                and heartbeat['leader_session_id'] == receipt.get('leader_session_id')
                and collection.get('return_phase') == 'idle'
                and collection.get('left_static_hold_phase') == 'idle'
                and all(collection.get(key) is False for key in
                        ('left_align_active', 'right_master_align_active', 'left_master_align_active'))
                and remote.get('runtime_socket_exists') is True and known_owners(remote, config, gateway=True))
    except (KeyError, ValueError, TypeError, AttributeError):
        return False


def _match_stop_evidence(e, *, allow_active_checkpoint=False, cleanup_watchdog=False):
    try:
        receipt = e.get('power_down_receipt') or {}
        remote = e['remote']; status = remote['status']; collection = status['collection']
        unit = e['host_unit']
        if (receipt.get('profile', 'jetson') != connection_config()['profile']
                or e.get('profile', 'jetson') != connection_config()['profile']
                or receipt.get('peer', e.get('peer')) != e.get('peer')):
            return False
        version = receipt.get('schema_version')
        if (version not in (1, 2) or (version == 2 and receipt.get('phase') not in ('drives_disabled', 'complete'))
                or receipt.get('consumed') is not False
                or not receipt.get('shutdown_id') or not verified_disable_reports(receipt.get('devices'))):
            return False
        stopped = (unit.get('ActiveState') in ('inactive', 'failed')
                   and unit.get('MainPID') == '0' and unit.get('ControlGroup') == '')
        if stopped and version == 2 and e.get('local_control_processes') != []:
            return False
        resumable = (allow_active_checkpoint and version == 2
                     and receipt.get('phase') == 'drives_disabled'
                     and unit == receipt.get('host_unit_before_stop')
                     and unit.get('ActiveState') == 'active'
                     and sorted(e.get('local_control_processes', [])) ==
                         sorted(receipt.get('host_control_processes', [])))
        if (e.get('host_boot_id') != receipt.get('host_boot_id')
                or remote['boot_id'] != receipt.get('remote_boot_id')
                or not receipt.get('service_invocation_id')
                or unit.get('InvocationID') != receipt['service_invocation_id']
                or not (stopped or resumable)):
            return False
        identities = receipt.get('remote_process_identities')
        clock_id = receipt.get('clock_stop_identity')
        leader_id = status.get('leader_session_id')
        if clock_id is not None:
            if (version != 2 or receipt.get('phase') != 'drives_disabled'
                    or not (cleanup_watchdog or resumable) or clock_stop_identity(e) != clock_id):
                return False
            leader_id = clock_id['leader']
        no_session = (receipt.get('no_leader_session') is True and stopped_leader_receipt(receipt)
                      and receipt.get('leader_session_id') is None and status.get('leader_session_id') is None)
        if (not identities or remote.get('process_identities') != identities
                or (not receipt.get('leader_session_id') and not no_session)
                or leader_id != receipt['leader_session_id']):
            return False
        if (e.get('ssh_ok') is not True or e.get('host_can_ok') is not True
                or remote.get('can_ok') is not True or remote.get('recorder_idle') is not True):
            return False
        if status.get('state') == 'FAULT':
            if clock_id is None and not cleanup_watchdog and (type(status.get('fault_bits')) is not int or status['fault_bits'] not in (1, 2, 3)
                    or status.get('reason') not in ('controller reports CAN failure', 'leader action receive timeout')):
                return False
        elif status.get('state') == 'ALIGNING':
            # A failed leader startup may leave a live follower in explicit
            # HOLD. Admit only a new complete 32-drive stop receipt, with the
            # absent leader verified by fresh read-only queries on both sides
            # of the stop barrier. Never turn missing feedback into proof.
            previous_unit = receipt.get('host_unit_before_stop') or {}
            if (version != 2 or status.get('aligned') is not False
                    or type(status.get('fault_bits')) is not int or status['fault_bits'] != 0
                    or status.get('reason') != 'explicit HOLD accepted; fresh RUN request required'
                    or receipt['devices']['host'].get('verification_method') != 'stopped_leader_refresh'
                    or previous_unit.get('ActiveState') not in ('inactive', 'failed')
                    or previous_unit.get('MainPID') != '0' or previous_unit.get('ControlGroup') != ''
                    or receipt.get('host_control_processes') != []):
                return False
        elif status.get('state') != 'READY' or status.get('fault_bits') != 0:
            return False
        if (collection.get('recording', 'unknown') is not None
                or collection.get('return_phase') not in ('idle', 'hold')
                or collection.get('transitioning_arms') != []
                or collection.get('right_mode') not in ('FOLLOW', 'HOLD')
                or collection.get('left_mode') not in ('FOLLOW', 'HOLD')):
            return False
        # Missing feedback is expected after intentional disable. Positive
        # evidence of enabled/faulted motors invalidates the historical receipt.
        motors = e.get('motor_report') or {}
        if motors.get('result') not in ('UNKNOWN', 'DISABLED'):
            return False
        for side, buses in buses_by_side():
            part = motors.get(side) or {}; values = part.get('motors') or {}
            if part.get('result') not in ('UNKNOWN', 'DISABLED'):
                return False
            if set(values) != {f'{bus}/{motor}' for bus in buses for motor in range(1, 9)}:
                return False
            if any(any(state != 0 for state in value.get('states', [])) for value in values.values()):
                return False
        return True
    except (KeyError, TypeError, AttributeError, ValueError):
        return False


def save_disable_checkpoint(before, devices):
    """Persist actual command-window evidence BEFORE stopping either service.

    This is not restart permission. Admission separately rechecks identities,
    stopped service, recorder, fault state and all current passive feedback.
    """
    if not verified_disable_reports(devices):
        raise RuntimeError('32 个电机失能反馈未全部核验，不能保存失能检查点')
    remote = before['remote']; unit = before['host_unit']
    status = remote.get('status') or {}
    no_session = (status.get('leader_session_id') is None and 'leader_session_id' in status
                  and status.get('state') == 'ALIGNING' and status.get('aligned') is False
                  and type(status.get('fault_bits')) is int and status['fault_bits'] == 0
                  and status.get('reason') == 'explicit HOLD accepted; fresh RUN request required'
                  and stopped_leader_receipt({'schema_version': 2, 'devices': devices,
                      'host_unit_before_stop': unit, 'host_control_processes': before.get('local_control_processes')}))
    clock_id = clock_stop_identity(before)
    leader_id = clock_id['leader'] if clock_id else status.get('leader_session_id')
    required = [before.get('host_boot_id'), remote.get('boot_id'),
                remote.get('process_identities'), unit.get('InvocationID'),
                leader_id or no_session]
    if not all(required):
        raise RuntimeError('控制会话身份不完整，不能保存失能检查点')
    receipt = dict(schema_version=2, phase='drives_disabled', shutdown_id=uuid.uuid4().hex,
        consumed=False, profile=connection_config()['profile'], peer=before.get('peer'),
        disabled_unix_s=time.time(), host_boot_id=before['host_boot_id'],
        remote_boot_id=remote['boot_id'], service_invocation_id=unit['InvocationID'],
        leader_session_id=leader_id, no_leader_session=no_session,
        remote_process_identities=remote['process_identities'], devices=devices,
        host_unit_before_stop=unit, host_control_processes=before.get('local_control_processes', []))
    if clock_id:
        receipt['clock_stop_identity'] = clock_id
        receipt['clock_stop_watchdog'] = remote['clock_stop_watchdog']
    receipt = json.loads(json.dumps(receipt))  # Freeze caller-owned evidence.
    atomic_receipt(receipt)
    return receipt


def complete_disable_checkpoint(shutdown_id, after):
    receipt = read_power_down_receipt()
    if (not receipt or receipt.get('shutdown_id') != shutdown_id
            or receipt.get('schema_version') != 2 or receipt.get('consumed') is not False
            or not known_power_down_eligible({**after, 'power_down_receipt': receipt})):
        raise RuntimeError('失能证据已保存，但服务退出或会话核验未完成；可重试停止，不能直接使能')
    receipt.update(phase='complete', completed_unix_s=time.time())
    atomic_receipt(receipt)
    return receipt


def save_power_down_receipt(before, after, devices):
    if not verified_disable_reports(devices):
        raise RuntimeError('32 个电机失能反馈未全部核验，不能记录正常下电')
    for key in ('host_boot_id',):
        if not before.get(key) or before[key] != after.get(key):
            raise RuntimeError('下电期间主机身份改变')
    for key in ('boot_id', 'process_identities'):
        if not before['remote'].get(key) or before['remote'][key] != after['remote'].get(key):
            raise RuntimeError('下电期间从端控制进程身份改变')
    invocation = before['host_unit'].get('InvocationID')
    if not invocation or invocation != after['host_unit'].get('InvocationID'):
        raise RuntimeError('下电期间遥操服务实例改变')
    session = before['remote']['status'].get('leader_session_id')
    if not session or session != after['remote']['status'].get('leader_session_id'):
        raise RuntimeError('下电期间控制会话改变')
    receipt = {'schema_version': 1, 'shutdown_id': uuid.uuid4().hex, 'consumed': False,
               'profile': connection_config()['profile'], 'peer': before.get('peer'),
               'completed_unix_s': time.time(), 'host_boot_id': before['host_boot_id'],
               'remote_boot_id': before['remote']['boot_id'], 'service_invocation_id': invocation,
               'leader_session_id': session,
               'remote_process_identities': before['remote']['process_identities'], 'devices': devices}
    if not known_power_down_eligible({**after, 'power_down_receipt': receipt}):
        raise RuntimeError('下电后状态未满足可确认恢复条件，未写入正常下电记录')
    atomic_receipt(receipt)
    return receipt


def command(args, **kwargs):
    return subprocess.run(args, text=True, capture_output=True, timeout=8,
                          check=True, **kwargs).stdout


def can_links(interfaces):
    links=[json.loads(command(['ip','-j','-d','link','show',bus]))[0] for bus in interfaces]
    def valid(link):
        data=link['linkinfo']['info_data']
        return ('UP' in link['flags'] and data['state']=='ERROR-ACTIVE' and
                'FD' in data['ctrlmode'] and data['bittiming']['bitrate']==1000000 and
                data['data_bittiming']['bitrate']==5000000)
    return links, all(valid(link) for link in links)


def recorder_is_idle(reply):
    # The recorder's running flag includes active writers AND finalization.
    # A completed failed episode retains phase=error until the next recording;
    # it is idle for robot recovery, not evidence that recording succeeded.
    return (isinstance(reply, dict) and reply.get('ok') is True
            and reply.get('running') is False and reply.get('phase') in ('idle', 'error')
            and 'active_episode' in reply and reply['active_episode'] is None)


def remote_probe(*, owners_only=False):
    result = {'boot_id': Path('/proc/sys/kernel/random/boot_id').read_text().strip(),
              'uptime_s': float(Path('/proc/uptime').read_text().split()[0]),
              'processes': [], 'process_identities': {}, 'status': None, 'can_ok': False, 'recorder_idle': False}
    for proc in Path('/proc').iterdir():
        if not proc.name.isdigit():
            continue
        try:
            argv=proc.joinpath('cmdline').read_bytes().decode().split('\0')
            names={Path(a).name for a in argv if a}
            if names & {'openarm_gravity_pd_node', 'remote-teleop-follower',
                        'remote-teleop-follower-watchdog', 'bimanual_follower.launch.py', 'right-payload-comp'}:
                stat = proc.joinpath('stat').read_text().rsplit(')', 1)[1].split()
                item = {'start_ticks': int(stat[19]), 'argv': argv}
                if 'right-payload-comp' in names:
                    item['parent_pid'] = int(stat[1])
                result['processes'].append(int(proc.name))
                result['process_identities'][proc.name] = item
        except (OSError, UnicodeError):
            continue
    result['runtime_socket_exists']=Path('/tmp/openarm_remote_runtime.sock').exists()
    try:
        with tempfile.TemporaryDirectory(prefix='oa_recovery_') as tmp:
            with socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM) as s:
                s.bind(tmp+'/reply'); s.settimeout(.5)
                s.sendto(b'{"command":"status"}', '/tmp/openarm_remote_runtime.sock')
                result['status']=json.loads(s.recv(65536))
    except (OSError, ValueError):
        pass
    if owners_only:
        return result
    if clock_worker_failed(result['status']):
        # This is the independent watchdog protocol, not the runtime gateway's
        # shorter status command. Invalid datagrams would themselves latch a fault.
        try:
            with tempfile.TemporaryDirectory(prefix='oa_watchdog_status_') as tmp:
                with socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM) as sock:
                    sock.bind(tmp + '/reply')
                    sock.settimeout(.5)
                    sock.sendto(b'{"schema_version":1,"type":"command","command":"status"}',
                                '/tmp/openarm_follower_watchdog.sock')
                    result['clock_stop_watchdog'] = json.loads(sock.recv(65536))
        except (OSError, ValueError):
            pass
    try:
        links, result['can_ok']=can_links(connection_config()['follower_interfaces'])
        result['can']=links
    except (OSError, subprocess.SubprocessError, ValueError, KeyError, IndexError):
        pass
    try:
        code = '''import json,zmq
c=zmq.Context();s=c.socket(zmq.REQ);s.setsockopt(zmq.LINGER,0)
s.setsockopt(zmq.RCVTIMEO,2000);s.setsockopt(zmq.SNDTIMEO,2000)
s.connect("tcp://127.0.0.1:5557");s.send_json({"command":"status"})
print(json.dumps(s.recv_json()));s.close();c.term()
'''
        r=json.loads(command([connection_config()['recorder_python'],'-c',code]))
        result['recorder_idle'] = recorder_is_idle(r)
        result['recorder_status'] = {key: r.get(key) for key in
                                     ('ok', 'running', 'phase', 'active_episode', 'stop_reason')}
    except (OSError, subprocess.SubprocessError, ValueError):
        pass
    return result


def all_disabled(report):
    """Check every physical motor, not just a summary string or ROS state."""
    if not isinstance(report, dict) or report.get('result') != 'DISABLED':
        return False
    for role,buses in buses_by_side():
        part=report.get(role) or {}
        if not isinstance(part,dict): return False
        motors=part.get('motors') or {}
        if not isinstance(motors,dict): return False
        expected={f'{bus}/{j}' for bus in buses for j in range(1,9)}
        if part.get('result')!='DISABLED' or set(motors)!=expected:
            return False
        for value in motors.values():
            if not isinstance(value,dict): return False
            samples=value.get('samples')
            if (value.get('state')!=0 or value.get('states')!=[0] or
                value.get('fresh') is not True or type(samples) is not int or samples<3):
                return False
    return True


def disabled_timeout_eligible(e):
    """Narrow confirmed recovery, NOT automatic clearing of an arbitrary fault."""
    r=e.get('remote') or {}; s=r.get('status') or {}; c=s.get('collection') or {}
    if not isinstance(c,dict): return False
    if (s.get('state')!='FAULT' or type(s.get('fault_bits')) is not int or s['fault_bits']!=1
        or s.get('reason')!='leader action receive timeout'
        or s.get('feedback_fresh_for_control') is not True
        or set(s.get('enabled_arms') or [])!={'left','right'}):
        return False
    if (r.get('can_ok') is not True or e.get('host_can_ok') is not True
        or r.get('recorder_idle') is not True or not all_disabled(e.get('motor_report'))):
        return False
    if (not isinstance(r.get('processes'),list) or not r['processes']
        or r.get('runtime_socket_exists') is not True):
        return False
    for key in ('action_age_ms','feedback_age_ms'):
        age=s.get(key)
        if type(age) not in (int,float) or not math.isfinite(age) or not 0<=age<100:
            return False
    session=s.get('leader_session_id')
    if type(session) is not int or session<=0: return False
    try:
        uuid.UUID(r['boot_id'])
    except (ValueError,KeyError,TypeError,AttributeError):
        return False
    # HOLD is only permitted here because ALL motors are proved disabled, and
    # the prompt explicitly asks to clear objects and discard the old HOLD.
    return (c.get('left_mode') in ('FOLLOW','HOLD') and c.get('right_mode') in ('FOLLOW','HOLD')
            and 'recording' in c and c['recording'] is None
            and c.get('return_phase') in ('idle','hold') and c.get('transitioning_arms')==[])


def health_latch_recovery_eligible(e):
    """Only offer a confirmed new initialization, never clear the old latch."""
    from teleop_readiness import evaluate, session_id
    try:
        remote = e['remote']; status = remote['status']; health = e['health_report']
        collection = status['collection']; unit = e['host_unit']
        sid = session_id(status)
        if (e.get('ssh_ok') is not True or e.get('host_can_ok') is not True
                or remote.get('can_ok') is not True or remote.get('recorder_idle') is not True
                or e.get('health_report_fresh') is not True or sid is None
                or health.get('invalidated_session') != sid
                or session_id(health.get('status')) != sid
                or unit.get('ActiveState') != 'active' or int(unit.get('MainPID', 0)) <= 0):
            return False
        # A current motor fault, disable, stale action or changed controller is
        # not eligible for this narrow historical-health recovery path.
        if not evaluate(status, e.get('motor_report'))['teleop_ready']:
            return False
        return (collection.get('left_mode') == 'FOLLOW' and collection.get('right_mode') == 'FOLLOW'
                and 'recording' in collection and collection['recording'] is None
                and collection.get('return_phase') == 'idle'
                and collection.get('transitioning_arms') == [])
    except (KeyError, TypeError, ValueError, AttributeError):
        return False


def peer_reboot_cleanup_available(e):
    """Offer power-off cleanup, NEVER infer disabled motors or admit restart.

    Both computers' motor supplies must be isolated by the operator separately.
    Silent, complete probes only reject contrary evidence; they do not prove it.
    """
    try:
        r = e['remote']; unit = e['host_unit']; motors = e['motor_report']
        previous = uuid.UUID(e['previous_boot_id']); current = uuid.UUID(r['boot_id'])
        age = e['host_service_age_s']; uptime = r['uptime_s']
        if (previous == current or not all(type(v) in (int, float) and math.isfinite(v)
                                          for v in (age, uptime))
                or uptime < 0 or age <= uptime + 5
                or e.get('ssh_ok') is not True or e.get('host_can_ok') is not True
                or r.get('can_ok') is not True or r.get('recorder_idle') is not True
                or r.get('processes') != [] or r.get('process_identities') != {}
                or r.get('runtime_socket_exists') is not False or r.get('status') is not None
                or unit.get('LoadState') != 'loaded' or unit.get('ActiveState') != 'active'
                or int(unit['MainPID']) <= 0 or not unit.get('ControlGroup')
                or not unit.get('InvocationID') or not e.get('host_boot_id')
                or not isinstance(e.get('local_control_processes'), list)
                or motors.get('result') != 'UNKNOWN'):
            return False
        for side, buses in buses_by_side():
            part = motors[side]; values = part['motors']
            expected = {f'{bus}/{motor}' for bus in buses for motor in range(1, 9)}
            if part.get('result') != 'UNKNOWN' or part.get('error') or set(values) != expected:
                return False
            if any(v.get('states') != [] or type(v.get('samples')) is not int
                   or v['samples'] != 0 or v.get('fresh') is not False
                   or 'state' not in v or v['state'] is not None for v in values.values()):
                return False
        return True
    except (KeyError, TypeError, ValueError, AttributeError):
        return False


def power_off_can_observable(remote):
    """Present CAN sockets suffice for power-isolated cleanup, never for RUN.

    Requiring ERROR-ACTIVE here prevents removal of old senders after BUS-OFF.
    Missing interfaces and failed passive probes remain disqualifying.
    """
    if remote.get('can_ok') is True:
        return True
    try:
        links = remote['can']
        expected = set(connection_config()['follower_interfaces'])
        return (len(links) == len(expected) and {v['ifname'] for v in links} == expected
                and all(v['linkinfo']['info_kind'] == 'can'
                        and v['linkinfo']['info_data']['state'] in
                        {'STOPPED', 'BUS-OFF', 'ERROR-PASSIVE', 'ERROR-WARNING', 'ERROR-ACTIVE'}
                        for v in links))
    except (KeyError, TypeError):
        return False


def power_off_motor_silence(e):
    """Complete passive observations; silence does NOT prove power isolation."""
    try:
        motors = e['motor_report']
        if motors.get('result') != 'UNKNOWN':
            return False
        for side, buses in buses_by_side():
            part = motors[side]; values = part['motors']
            if (part.get('result') != 'UNKNOWN' or part.get('error')
                    or set(values) != {f'{bus}/{j}' for bus in buses for j in range(1, 9)}):
                return False
            if any(v.get('states') != [] or type(v.get('samples')) is not int or v['samples'] != 0
                   or v.get('fresh') is not False or 'state' not in v or v['state'] is not None
                   for v in values.values()):
                return False
        return True
    except (KeyError, TypeError, AttributeError):
        return False


def empty_power_off_stack(e):
    """Cleanup postcondition only; CAN recovery and motor start are separate."""
    r = e.get('remote') or {}; unit = e.get('host_unit') or {}
    return (e.get('ssh_ok') is True and e.get('host_can_ok') is True
            and power_off_can_observable(r) and r.get('recorder_idle') is True
            and unit.get('LoadState') == 'loaded' and unit.get('ActiveState') in ('inactive', 'failed')
            and unit.get('MainPID') == '0' and unit.get('ControlGroup') == ''
            and e.get('local_control_processes') == []
            and r.get('processes') == [] and r.get('process_identities') == {}
            and r.get('runtime_socket_exists') is False and r.get('status') is None
            and power_off_motor_silence(e))


def failed_start_cleanup_available(e):
    """Power-off recovery admission only; silence alone never grants restart."""
    try:
        r = e['remote']; unit = e['host_unit']; s = r.get('status')
        if (e.get('ssh_ok') is not True or e.get('host_can_ok') is not True
                or not power_off_can_observable(r) or r.get('recorder_idle') is not True
                or not e.get('host_boot_id') or not r.get('boot_id')
                or unit.get('LoadState') != 'loaded'
                or unit.get('ActiveState') not in ('failed', 'inactive')
                or unit.get('MainPID') != '0' or unit.get('ControlGroup') != ''
                or not unit.get('InvocationID') or e.get('local_control_processes') != []):
            return False
        # None covers a gateway that already exited during a partial cleanup.
        if s is not None:
            known_fault = (s.get('state') == 'FAULT' and type(s.get('fault_bits')) is int
                           and s['fault_bits'] in (1, 2, 3)
                           and s.get('reason') in ('leader action receive timeout', 'controller reports CAN failure'))
            # A failed follower homing stage exits the host launcher before a
            # leader session exists. Its cleanup requests HOLD, leaving the
            # follower in ALIGNING rather than FAULT. Admit power-isolated
            # cleanup only, never RUN/restart or automatic motor disable.
            interrupted_alignment = (
                s.get('state') == 'ALIGNING' and type(s.get('fault_bits')) is int
                and s['fault_bits'] == 0 and s.get('aligned') is False
                and 'leader_session_id' in s and s['leader_session_id'] is None
                and s.get('reason') == 'explicit HOLD accepted; fresh RUN request required')
            if not (known_fault or interrupted_alignment):
                return False
            c = s.get('collection') or {}
            if (c.get('recording') is not None or c.get('transitioning_arms') != []
                    or c.get('return_phase') != 'idle'
                    or c.get('left_static_hold_phase') != 'idle'
                    or c.get('left_mode') != 'FOLLOW' or c.get('right_mode') != 'FOLLOW'):
                return False
        from teleop_owners import known_owners
        if not known_owners(r, connection_config(), gateway=True, allow_subset=True):
            return False
        return power_off_motor_silence(e)
    except (KeyError, TypeError, ValueError, AttributeError):
        return False


def classify(e):
    def decision(code, reason, allow=False):
        return {'code':code,'reason':reason,'confirmation_required':allow,
                'automatic_restart_allowed':False}
    if not e.get('ssh_ok'):
        return decision('NETWORK_OR_SSH', '网络或SSH不可用；不能确认从端状态，不重启、不归位')
    r=e.get('remote') or {}; s=r.get('status') or {}
    if not isinstance(s, dict):
        return decision('INVALID_STATUS', '从端状态格式异常，禁止恢复')
    if known_power_down_eligible(e):
        return decision('OPERATOR_POWER_DOWN_CONFIRM',
            '检测到本会话正常下电记录，32个电机的失能回执已核验；当前旧进程缺少反馈是下电后的遗留状态。确认后可重新初始化、归位和对齐', True)
    receipt = e.get('power_down_receipt') or {}
    if (receipt.get('schema_version') == 2 and receipt.get('phase') == 'drives_disabled'
            and known_power_down_eligible(e, allow_active_checkpoint=True)):
        return decision('STOP_INCOMPLETE',
            '32个电机失能回执已保存，但旧服务尚未退出；请再次点击“停止遥操并失能”完成退出，无需重复使能或归位')
    if stopped_watchdog_cleanup(e):
        return decision('DISABLED_STACK_CLEANUP',
            '已记录32个电机失能，但旧从臂控制器锁存心跳超时。请支撑四臂后点击“停止遥操并失能”，程序将重新核验电机并退出旧进程。')
    if clock_worker_failed(s):
        if clock_stop_identity(e):
            return decision('CLOCK_WORKER_STOP_REQUIRED',
                '旧接收线程已因校时退出，本次停止尚未完成。请支撑四臂，点击“停止遥操并失能…”，'
                '等待32个电机失能核验和旧进程退出后，再点击“开始主从遥操…”。')
        return decision('CLOCK_WORKER_UNVERIFIED',
            '旧接收线程已退出，独立看门狗或当前任务状态未通过核验。请查看停止详情并排查，不能直接重新归位。')
    if disabled_timeout_eligible(e):
        return decision('DISABLED_TIMEOUT_CONFIRM',
            '旧会话仅锁存动作超时；当前通信与CAN正常、32个电机均有新反馈且未使能、录制空闲。可确认后重新初始化，不需要断电', True)
    if health_latch_recovery_eligible(e):
        return decision('HEALTH_LATCH_CONFIRM',
            '当前32个电机使能、通信正常，但旧会话有历史健康锁定；不能直接复用。可确认后重新初始化、归位、对齐', True)
    if failed_start_cleanup_available(e):
        return {**decision('FAILED_START_POWER_OFF_REQUIRED',
            '启动失败后主臂控制已退出，从端仍有旧会话。请支撑四臂并关闭两端机械臂电机电源，'
            '再点击“断电后清理遥操故障…”；不需要重启电脑或退出其他程序'),
            'cleanup_available': True}
    if s.get('state') in ('FAULT','E_STOP') or s.get('fault_bits'):
        return decision('LATCHED_FAULT', '从端故障/急停已锁存；重连不解除故障，需排查后明确恢复')
    c=s.get('collection') or {}
    if (c.get('recording') is not None or c.get('left_mode')=='HOLD' or
        c.get('right_mode') in ('HOLD','RETURNING') or c.get('transitioning_arms') or
        c.get('return_phase','idle')!='idle'):
        return decision('ACTIVE_TASK', '存在录制、夹持保持或回位任务；禁止自动归位')
    if r.get('recorder_idle') is not True:
        return decision('RECORDER_NOT_IDLE', '录制器未确认空闲或仍在保存；禁止重启遥操')
    if r.get('can_ok') is not True:
        return decision('CAN_NOT_READY', '从端CAN缺失、BUS-OFF或参数不符；先检查连接，禁止恢复')
    if r.get('processes') != [] or r.get('runtime_socket_exists') is not False or r.get('status') is not None:
        return decision('EXISTING_REMOTE_STACK', '从端仍有控制栈或状态残留；不能按重启后的空栈处理')
    if peer_reboot_cleanup_available(e):
        return {**decision('PEER_REBOOT_POWER_OFF_REQUIRED',
            'Jetson已重启，笔记本仍运行旧会话，电机无反馈。请先支撑四臂并关闭两端电机电源，'
            '再点击“断电后清理遥操故障…”；清理后重新上电并单独开始遥操'),
            'cleanup_available': True}
    if e.get('host_motors')!='DISABLED':
        return decision('HOST_MOTORS_NOT_DISABLED', '主端电机并非全部确认失能；不能自动替换旧控制栈')
    try:
        boot=str(uuid.UUID(r['boot_id']))
        previous=str(uuid.UUID(e['previous_boot_id'])) if e.get('previous_boot_id') else None
        age=e.get('host_service_age_s'); uptime=r.get('uptime_s')
        age_proof=(isinstance(age,(int,float)) and isinstance(uptime,(int,float)) and
                   math.isfinite(age) and math.isfinite(uptime) and uptime>=0 and age>uptime+5)
        reboot_proven=(previous is not None and previous!=boot) or (previous is None and age_proof)
    except (ValueError, KeyError, TypeError):
        reboot_proven=False
    if not reboot_proven:
        return decision('UNEXPLAINED_STACK_LOSS', '未证实Jetson重启；可能是进程崩溃，不自动重启掩盖原因')
    return decision('PEER_REBOOT_CONFIRM',
        '已证实Jetson重启、从端控制栈不存在、主端全部失能且录制空闲；需确认无夹持物和归位路径安全', True)


def host_control_evidence(config):
    e = {}
    try:
        e['host_boot_id'] = Path('/proc/sys/kernel/random/boot_id').read_text().strip()
        output = command(['systemctl', '--user', 'show', config['service'],
                          '-p', 'MainPID', '-p', 'InvocationID', '-p', 'ActiveState', '-p', 'ControlGroup', '-p', 'LoadState'])
        e['host_unit'] = dict(line.split('=', 1) for line in output.splitlines() if '=' in line)
    except (OSError, subprocess.SubprocessError, ValueError):
        pass
    e['local_control_processes'] = []
    e['host_control_owners'] = {}
    for proc in Path('/proc').iterdir():
        if not proc.name.isdigit():
            continue
        try:
            names = {Path(a).name for a in proc.joinpath('cmdline').read_text().split('\0') if a}
        except (OSError, UnicodeError):
            continue
        pid = int(proc.name)
        if names & {'openarm_gravity_pd_node', 'remote-teleop-leader'}:
            e['local_control_processes'].append(pid)
        if names & {'openarm_gravity_pd_node', 'remote-teleop-leader', 'remote-teleop-follower',
                    'remote-teleop-follower-watchdog', 'bimanual_leader.launch.py',
                    'bimanual_follower.launch.py', 'left_only_leader.launch.py',
                    'left_only_follower.launch.py', 'run_bimanual_remote_feedback.sh'}:
            try:
                ticks = int(proc.joinpath('stat').read_text().rsplit(')', 1)[1].split()[19])
                cgroups = proc.joinpath('cgroup').read_text().splitlines()
            except (OSError, IndexError, ValueError):
                ticks, cgroups = None, []
            e['host_control_owners'][pid] = {'start_ticks': ticks, 'cgroups': cgroups}
    return e


def remote_evidence(jetson, config, *, owners_only):
    if not jetson or jetson.startswith('-'):
        raise ValueError('invalid SSH target')
    cmd = 'OPENARM_TELEOP_PROFILE=' + config['profile'] + ' /usr/bin/python3 - --remote'
    if owners_only:
        cmd += ' --owners-only'
    reply = json.loads(command(['ssh', '-o', 'BatchMode=yes', '-o', 'ConnectTimeout=3',
                                jetson, cmd], input=Path(__file__).read_text()))
    if not isinstance(reply, dict) or not reply.get('boot_id'):
        raise ValueError('从端启动身份缺失')
    return reply


def collect_evidence(jetson, *, motors, owners_only=False):
    """Always re-read owners. Passive CAN history is only used for START/recovery."""
    config = connection_config()
    e = dict(ssh_ok=False, profile=config['profile'], peer=jetson,
             power_down_receipt=read_power_down_receipt())
    e.update(host_control_evidence(config))
    if motors:
        try:
            probe = subprocess.run([sys.executable, str(Path(__file__).with_name('check_motor_enable.py')),
                '--jetson', jetson, '--follower-interfaces', *config['follower_interfaces']],
                text=True, capture_output=True, timeout=12, check=False)
            if probe.returncode in (0, 10, 11, 12):
                e['motor_report'] = json.loads(probe.stdout)
                e['host_motors'] = e['motor_report']['host']['result']
        except (OSError, ValueError, KeyError, TypeError, subprocess.SubprocessError):
            pass
    if not owners_only:
        try:
            _, e['host_can_ok'] = can_links(config['host_interfaces'])
        except (OSError, ValueError, KeyError, TypeError, IndexError, subprocess.SubprocessError):
            pass
    try:
        e['remote'] = remote_evidence(jetson, config, owners_only=owners_only)
        e['ssh_ok'] = True
    except (OSError, ValueError, subprocess.SubprocessError) as exc:
        e['error'] = str(exc)
    if owners_only:
        return e
    try:
        f=Path('/tmp/openarm-remote-teleop/peer-boot-id')
        e['previous_boot_id']=f.read_text().strip() if f.exists() else None
        pid=int(command(['systemctl','--user','show',config['service'],'-p','MainPID','--value']))
        e['host_service_pid']=pid
        import os
        stat=Path(f'/proc/{pid}/stat').read_text().rsplit(')',1)[1].split()
        e['host_service_age_s']=float(Path('/proc/uptime').read_text().split()[0])-int(stat[19])/os.sysconf('SC_CLK_TCK')
    except (OSError, ValueError, subprocess.SubprocessError):
        pass
    try:
        from teleop_readiness import read_report
        e['health_report'] = read_report()
        e['health_report_fresh'] = True
    except (OSError, ValueError, TypeError):
        e['health_report_fresh'] = False
    return e


def session_snapshot(jetson, *, owners_only=False):
    """A STOP identity check cannot be classified as permission to restart."""
    return collect_evidence(jetson, motors=False, owners_only=owners_only)


def inspect(jetson):
    e = collect_evidence(jetson, motors=True)
    return dict(classify(e), evidence=e)


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--remote',action='store_true');p.add_argument('--jetson',default='openarm-jetson')
    p.add_argument('--owners-only', action='store_true')
    p.add_argument('--output')
    args=p.parse_args()
    result=remote_probe(owners_only=args.owners_only) if args.remote else inspect(args.jetson)
    payload=json.dumps(result,ensure_ascii=False,indent=2)+'\n'
    if args.output: Path(args.output).write_text(payload)
    print(payload)


if __name__=='__main__': main()
