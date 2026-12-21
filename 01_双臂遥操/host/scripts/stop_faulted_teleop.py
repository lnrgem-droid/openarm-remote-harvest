"""Operator-confirmed stop for bimanual sessions with independent endpoint verification. START may finish an explicitly requested stop before re-homing."""
from concurrent.futures import ThreadPoolExecutor, as_completed
import json
from pathlib import Path
import subprocess
import time
import uuid

from inspect_teleop_recovery import atomic_receipt, host_control_evidence, inspect, session_snapshot, recorder_is_idle, verified_disable_reports, verified_endpoint
from power_down_arms import RecorderClient, hold_following, seal_recording, ssh_args, stop_service
from teleop_owners import known_owners, owner_roles
from stop_idle_drives import finish_drives
from stop_without_gateway import host_stopped, terminate_follower


def remote_drives(config, boot, *, disable_enabled=False, stale_runtime=False):
    # Send the laptop's code so the stop button works with older Jetson installs.
    code = ['import json, sys, types']
    for name in ('check_motor_enable', 'preflight_motor_feedback', 'stop_idle_drives'):
        source = Path(__file__).with_name(name + '.py').read_text()
        code.extend([f'm = types.ModuleType({name!r})', f'sys.modules[{name!r}] = m',
                     f'exec({source!r}, m.__dict__)'])
    if stale_runtime:
        code.append(f'm.remove_stale_runtime({boot!r})')
    code.append(f'print(json.dumps(m.finish_drives("follower", {config["follower_interfaces"]!r}, {boot!r}, disable_enabled={disable_enabled!r})))')
    result = subprocess.run(ssh_args(config['peer']) + ['/usr/bin/python3 -'], input='\n'.join(code),
                            capture_output=True, text=True, timeout=35)
    if result.returncode:
        raise RuntimeError(result.stderr.strip().splitlines()[-1] if result.stderr.strip() else '从端连接中断')
    return json.loads(result.stdout)


def host_identity(e):
    return (e.get('host_boot_id'), e.get('host_unit'), sorted(e.get('local_control_processes', [])),
            e.get('host_control_owners'))


def follower_identity(e):
    r = e.get('remote') or {}
    return r.get('boot_id'), r.get('process_identities'), (r.get('status') or {}).get('leader_session_id')


def stop_host(config, initial):
    now = host_control_evidence(config)
    if not initial.get('host_boot_id') or host_identity(now) != host_identity(initial):
        raise RuntimeError('笔记本控制会话发生变化，请重新点击停止')
    unit = now.get('host_unit') or {}
    if unit.get('LoadState') != 'loaded':
        raise RuntimeError('主端服务身份未确认')
    if not host_stopped(now):
        if not (unit.get('ActiveState') == 'active' and unit.get('InvocationID')
                and int(unit.get('MainPID') or 0) > 1 and unit.get('ControlGroup')):
            raise RuntimeError('主臂控制进程不属于已识别的遥操服务')
        # Normal service shutdown joins the control loops and requests torque off.
        stop_service(config['service'])
    after = host_control_evidence(config)
    if after.get('host_boot_id') != now['host_boot_id'] or not host_stopped(after):
        raise RuntimeError('主端服务退出尚未确认')
    return check_stopped_drives(finish_drives, 'host', config['host_interfaces'], now['host_boot_id'])


def check_stopped_drives(query, *args, **kwargs):
    try:
        return query(*args, disable_enabled=True, **kwargs)
    except (OSError, RuntimeError, ValueError, KeyError, subprocess.SubprocessError) as exc:
        return {'ok': False, 'verified': False, 'error': '控制已退出，电机反馈待核验。' + str(exc)}


def disable_follower_controller(config, remote):
    # The ROS handler joins both control threads, then attempts drive disable.
    # Its acknowledgement permits retiring the controller. CAN proof is separate.
    controller_pid, controller = next((pid, p) for pid, p in remote['process_identities'].items()
                                      if '__node:=follower_gravity_pd' in p['argv'])
    code = f"boot = {remote['boot_id']!r}\npid = {int(controller_pid)!r}\nticks = {controller['start_ticks']!r}\n"
    code += """from pathlib import Path
import rclpy
from std_srvs.srv import Trigger
rclpy.init()
node = rclpy.create_node('operator_stop_faulted_follower')
try:
    client = node.create_client(Trigger, '/follower/openarm_gravity_pd/disable')
    if not client.wait_for_service(timeout_sec=4.0):
        raise RuntimeError('从臂失能服务未响应')
    if (Path('/proc/sys/kernel/random/boot_id').read_text().strip() != boot
            or int(Path(f'/proc/{pid}/stat').read_text().rsplit(')', 1)[1].split()[19]) != ticks
            or '__node:=follower_gravity_pd' not in Path(f'/proc/{pid}/cmdline').read_bytes().decode().split(chr(0))):
        raise RuntimeError('从端控制器已替换，未发送失能')
    future = client.call_async(Trigger.Request())
    rclpy.spin_until_future_complete(node, future, timeout_sec=8.0)
    if not future.done() or future.result() is None or not future.result().success:
        raise RuntimeError('从臂控制线程退出未确认')
finally:
    node.destroy_node()
    rclpy.shutdown()
"""
    result = subprocess.run(ssh_args(config['peer']) + [
        "bash -c 'source /opt/ros/humble/setup.bash && export ROS_LOCALHOST_ONLY=1 && exec /usr/bin/python3 -'"],
        input=code, capture_output=True, text=True, timeout=18)
    if result.returncode:
        raise RuntimeError(result.stderr.strip().splitlines()[-1] if result.stderr.strip() else '从臂失能未确认')


def stop_follower(config, initial, snapshot):
    if not initial.get('ssh_ok'):
        raise RuntimeError('Jetson 未连接，从端停止待确认')
    def same_session():
        now = snapshot()
        if not now.get('ssh_ok') or follower_identity(now) != follower_identity(initial):
            raise RuntimeError('从端连接或控制会话发生变化，请重试停止')
        return now
    now = same_session()
    remote = now['remote']
    if not remote.get('boot_id'):
        raise RuntimeError('Jetson 启动身份未确认')
    if remote.get('processes') != []:
        try:
            roles = owner_roles(remote, config)
        except (KeyError, TypeError, ValueError, IndexError, AttributeError) as exc:
            raise RuntimeError('从端控制进程身份未确认，' + str(exc)[:130]) from None
        if 'controller' in roles:
            disable_follower_controller(config, remote)
        terminate_follower(config, same_session())
    after = snapshot()
    r = after.get('remote') or {}
    if (not after.get('ssh_ok') or r.get('boot_id') != remote['boot_id']
            or r.get('processes') != [] or r.get('process_identities') != {}
            or type(r.get('runtime_socket_exists')) is not bool or r.get('status') is not None):
        raise RuntimeError('从端控制进程或遥操接口退出尚未确认')
    report = check_stopped_drives(remote_drives, config, remote['boot_id'],
                                  stale_runtime=r['runtime_socket_exists'])
    if r['runtime_socket_exists']:
        final = snapshot().get('remote') or {}
        if (final.get('boot_id') != remote['boot_id'] or final.get('processes') != []
                or final.get('runtime_socket_exists') is not False or final.get('status') is not None):
            raise RuntimeError('从端遥操接口退出未确认')
    return report


def empty_session(e, config):
    remote = e.get('remote') or {}
    return (e.get('profile') == config['profile'] and e.get('peer') == config['peer']
            and e.get('ssh_ok') is True and e.get('host_unit', {}).get('LoadState') == 'loaded'
            and host_stopped(e) and remote.get('processes') == [] and remote.get('process_identities') == {}
            and remote.get('runtime_socket_exists') is False and remote.get('status') is None)


def confirmed_stopped(e, config):
    """Display-only evidence. This receipt grants no restart or motion permission."""
    from stop_without_gateway import refresh_disabled
    receipt = e.get('power_down_receipt') or {}
    if (receipt.get('schema_version') != 3 or receipt.get('phase') != 'complete'
            or receipt.get('profile') != config['profile'] or receipt.get('peer') != config['peer']
            or not empty_session(e, config) or not verified_disable_reports(receipt.get('devices'))
            or receipt.get('host_unit') != e['host_unit'] or receipt.get('host_boot_id') != e.get('host_boot_id')
            or receipt.get('remote_boot_id') != e['remote'].get('boot_id')):
        return False
    try:
        refresh_disabled(config)
        latest = session_snapshot(config['peer'], owners_only=True)
        return (empty_session(latest, config) and host_identity(latest) == host_identity(e)
                and follower_identity(latest) == follower_identity(e)
                and latest.get('power_down_receipt') == receipt)
    except (RuntimeError, OSError, subprocess.SubprocessError, ValueError):
        return False


def pending_stop_matches(e, config, receipt):
    """A reconnect may leave an empty endpoint or surviving original owners."""
    r = e.get('remote') or {}
    if (e.get('power_down_receipt') != receipt or receipt.get('phase') != 'verification_pending'
            or receipt.get('schema_version') != 3 or not receipt.get('shutdown_id')
            or e.get('profile') != receipt.get('profile') or e.get('peer') != receipt.get('peer')
            or config['profile'] != e.get('profile') or config['peer'] != e.get('peer')
            or not e.get('host_boot_id') or e.get('ssh_ok') is not True or not r.get('boot_id')
            or r.get('recorder_idle') is not True):
        return False
    if not host_stopped(e) and (not receipt.get('host_unit', {}).get('InvocationID')
            or e.get('host_boot_id') != receipt.get('host_boot_id')
            or e.get('host_unit') != receipt.get('host_unit')
            or e.get('local_control_processes') != receipt.get('host_control_processes')):
        return False
    if r.get('processes') == [] and r.get('process_identities') == {}:
        return r.get('status') is None
    status = r.get('status') or {}
    if (r['boot_id'] != receipt.get('remote_boot_id') or status.get('state') == 'E_STOP'
            or not known_owners(r, config, gateway=True, allow_subset=True)):
        return False
    original = receipt.get('remote_process_identities')
    if original is None:
        # SSH was down during STOP. Bind a surviving faulted controller to
        # the former Jetson boot and the fresh host-side session observation.
        session = receipt.get('leader_session_id')
        return (type(session) is int and session > 0 and status.get('state') == 'FAULT'
                and status.get('leader_session_id') == session)
    return (all(original.get(pid) == item for pid, item in r['process_identities'].items())
            and status.get('leader_session_id') in (None, receipt.get('leader_session_id')))


def operator_stop(config, progress, inspect_fn=inspect, *, resume=None, initial=None):
    import zmq
    def snapshot(*, with_recorder=False):
        # These reads never prove disable. Only fresh drive receipts can do that.
        if inspect_fn is inspect:
            return session_snapshot(config['peer'], owners_only=not with_recorder)
        return inspect_fn(config['peer'])['evidence']
    progress({'event': 'progress', 'message': '核对两端控制进程和录制状态…'})
    if initial is None:
        initial = snapshot(with_recorder=True)
    remote = initial.get('remote') or {}
    status = remote.get('status') or {}
    if resume is not None and not pending_stop_matches(initial, config, resume):
        raise RuntimeError('上次停止的控制进程身份、连接或录制状态已改变，请现场核实后点击停止')
    progress({'event': 'progress', 'message': '正在确认录制状态，随后分别停止主端和从端。'})
    recorder_error = None
    recorder = RecorderClient(f"tcp://{config['peer_ip']}:5557")
    try:
        if resume is None:
            seal_recording(recorder)
        elif not recorder_is_idle(recorder('status')):
            raise RuntimeError('录制器空闲状态未确认，未恢复启动')
    except zmq.Again:
        if resume is not None:
            raise RuntimeError('录制器未连接，未恢复启动')
        recorder_error = '录制服务连接超时，保存结果待核验'
    except Exception as exc:
        # A previous incomplete file must not keep supported arms energized.
        # An active recording or a changed session still requires operator attention.
        if resume is not None:
            raise
        previous = remote.get('recorder_status') or {}
        try:
            current = recorder('status')
        except zmq.Again:
            recorder_error = '录制服务连接中断，保存结果待核验'
        else:
            episode = (previous.get('active_episode') or {}).get('episode_root')
            if recorder_is_idle(previous) and recorder_is_idle(current):
                recorder_error = '录制器已空闲，上一次数据保存未确认完整'
            elif (episode and previous.get('phase') == 'awaiting_result' and isinstance(current, dict)
                    and current.get('ok') is True and current.get('phase') == 'awaiting_result'
                    and current.get('recording_active') is False
                    and (current.get('active_episode') or {}).get('episode_root') == episode):
                recorder_error = '本条采集已中断，原条目保留，请手动选择结果并保存'
            else:
                result = {'event': 'complete', 'ok': False, 'message': str(exc), 'devices': {}}
                progress(result)
                return result
    last_status = (initial.get('health_report') or {}).get('status') or {}
    leader_session = status.get('leader_session_id')
    if not initial.get('ssh_ok') and initial.get('health_report_fresh') is True:
        leader_session = last_status.get('leader_session_id')
    receipt = resume or dict(schema_version=3, phase='verification_pending', consumed=True,
        shutdown_id=uuid.uuid4().hex, profile=config['profile'], peer=config['peer'],
        host_boot_id=initial.get('host_boot_id'), host_unit=initial.get('host_unit') or {},
        host_control_processes=initial.get('local_control_processes'), remote_boot_id=remote.get('boot_id') or initial.get('previous_boot_id'),
        remote_process_identities=remote.get('process_identities'), leader_session_id=leader_session)
    persistence_error = None
    if resume is None:
        try:
            atomic_receipt(receipt)
        except OSError as exc:
            persistence_error = str(exc)
    if status.get('state') in ('ALIGNING', 'READY', 'RUNNING'):
        if follower_identity(snapshot()) == follower_identity(initial):
            try:
                hold_following(config['peer'])
            except (RuntimeError, OSError, subprocess.SubprocessError, ValueError):
                progress({'event': 'progress', 'message': '保持未获确认，继续分别停止已识别的控制端。'})
    reports = {}
    progress({'event': 'progress', 'message': '正在停止两端控制。控制退出后会自动启用已重新连接的 CAN 接口，再逐台核验失能。'})
    with ThreadPoolExecutor(max_workers=2) as pool:
        jobs = {pool.submit(stop_host, config, initial): 'host',
                pool.submit(stop_follower, config, initial, snapshot): 'follower'}
        for future in as_completed(jobs):
            side = jobs[future]
            try:
                report = future.result()
                if report.get('ok') and not verified_endpoint(report, config[side + '_interfaces']):
                    raise RuntimeError('电机失能回执不完整')
                report['control_stopped'] = True
            except Exception as exc:
                report = {'ok': False, 'verified': False, 'error': str(exc)}
            reports[side] = report
            label = '主端' if side == 'host' else '从端'
            progress({'event': 'progress', 'message': label + ('已退出，16/16 电机已失能'
                      if report.get('ok') else '：' + str(report.get('error')))})
    verified = all(r.get('verified') is True and r.get('ok') is True for r in reports.values())
    stopped = all(r.get('control_stopped') is True for r in reports.values())
    if verified:
        latest = snapshot(with_recorder=True)
        if (not empty_session(latest, config) or latest['host_boot_id'] != initial['host_boot_id']
                or latest['remote']['boot_id'] != initial['remote']['boot_id']):
            verified = stopped = False
            for report in reports.values():
                report.update(ok=False, verified=False, control_stopped=False, error='最终核验时会话变化，请重试')
        else:
            if latest['remote'].get('recorder_idle') is not True:
                recorder_error = recorder_error or '录制器空闲状态待核验'
            atomic_receipt(dict(schema_version=3, phase='complete', consumed=True, profile=config['profile'],
                peer=config['peer'], shutdown_id=receipt['shutdown_id'], completed_unix_s=time.time(),
                host_unit=latest['host_unit'], host_boot_id=latest['host_boot_id'],
                remote_boot_id=latest['remote']['boot_id'], leader_session_id=receipt['leader_session_id'],
                devices=reports))
    message = ('双端遥操已退出，32/32 电机已确认失能。' if verified else
               '双端遥操进程已退出，部分电机失能待核验。' if stopped else '部分停止结果待核验。')
    for side, label in (('host', '主端'), ('follower', '从端')):
        repaired = reports[side].get('repaired')
        if repaired:
            message += f'本次已重新启用{label} CAN 接口 {"、".join(repaired)}。'
    if recorder_error:
        message += recorder_error + '。'
    if not verified:
        try:
            atomic_receipt(dict(receipt, devices=reports, checked_unix_s=time.time()))
            persistence_error = None
        except OSError as exc:
            persistence_error = str(exc)
        if persistence_error:
            message += '停止进度写入失败，请在恢复连接后再点停止。' + persistence_error
        else:
            message += '请保持四臂支撑。恢复通信和供电后，可点停止复核，或在下次手动启动时完成核验。'
    result = {'event': 'complete', 'ok': verified, 'devices': reports, 'recording_warning': recorder_error,
              'message': message, 'independent_stop': True, 'verification_pending': not verified and persistence_error is None,
              'leader_session_id': receipt['leader_session_id']}
    progress(result)
    return result
