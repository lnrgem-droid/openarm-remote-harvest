import copy
from pathlib import Path
import struct
import sys
from unittest.mock import Mock

import pytest
import zmq

sys.path.insert(0, str(Path(__file__).parents[1] / 'scripts'))
import stop_faulted_teleop as stop
import stop_idle_drives as idle
import inspect_teleop_recovery as recovery
from test_power_cycle_start import lost_power


def report(buses):
    return {'ok': True, 'verified': True, 'acknowledged': True, 'motors': {
        f'{bus}/{i}': {'disabled': True, 'states': [0, 0, 0]} for bus in buses for i in range(1, 9)}}


@pytest.fixture
def rig(monkeypatch):
    monkeypatch.setattr(stop, 'atomic_receipt', Mock())
    cfg = recovery.connection_config()
    evidence = lost_power()['evidence']
    effects = []
    def inspect(_):
        return {'evidence': copy.deepcopy(evidence)}
    monkeypatch.setattr(stop, 'host_control_evidence', lambda cfg: copy.deepcopy(evidence))
    monkeypatch.setattr(stop, 'RecorderClient', Mock())
    monkeypatch.setattr(stop, 'seal_recording', lambda _: effects.append('save'))
    def stop_host(service):
        assert service == cfg['service']
        evidence['host_unit'].update(ActiveState='inactive', MainPID='0', ControlGroup='')
        evidence['local_control_processes'] = []
        effects.append('stop_host')
    def retire(_, snap):
        assert snap['remote']['process_identities'] == evidence['remote']['process_identities']
        evidence['remote'].update(status=None, process_identities={}, processes=[], runtime_socket_exists=False)
        effects.append('retire')
    monkeypatch.setattr(stop, 'stop_service', stop_host)
    monkeypatch.setattr(stop, 'disable_follower_controller', lambda *_: effects.append('disable_follower'))
    monkeypatch.setattr(stop, 'terminate_follower', retire)
    monkeypatch.setattr(stop, 'finish_drives', lambda side, buses, boot, **kw: report(buses))
    monkeypatch.setattr(stop, 'remote_drives', lambda cfg, boot, **kw: report(cfg['follower_interfaces']))
    return cfg, evidence, effects, inspect


def test_faulted_stop_retires_both_and_retry_does_not_start_or_retire_again(rig):
    cfg, e, effects, inspect = rig
    for _ in range(2):
        result = stop.operator_stop(cfg, lambda _: None, inspect)
        assert result['ok'], result
        assert all(x['control_stopped'] and x['verified'] for x in result['devices'].values())
    assert effects.count('retire') == effects.count('disable_follower') == effects.count('stop_host') == 1
    assert effects[0] == 'save'


@pytest.mark.parametrize('side', ['host', 'follower'])
def test_missing_feedback_rechecks_after_power_returns(rig, monkeypatch, side):
    cfg, _, effects, inspect = rig
    name = 'finish_drives' if side == 'host' else 'remote_drives'
    with monkeypatch.context() as patch:
        patch.setattr(stop, name, lambda *a, **kw: {'ok': False, 'verified': False, 'error': '电机无反馈'})
        partial = stop.operator_stop(cfg, lambda _: None, inspect)
    assert not partial['ok'] and partial['devices'][side]['control_stopped']
    other = 'host' if side == 'follower' else 'follower'
    assert partial['devices'][other]['verified']
    assert stop.operator_stop(cfg, lambda _: None, inspect)['ok']
    assert effects.count('stop_host') == effects.count('retire') == 1


def test_unreachable_jetson_does_not_block_local_stop(rig, monkeypatch):
    cfg, e, effects, inspect = rig
    e['ssh_ok'] = False
    e.pop('remote')
    monkeypatch.setattr(stop, 'seal_recording', Mock(side_effect=zmq.Again()))
    result = stop.operator_stop(cfg, lambda _: None, inspect)
    assert not result['ok'] and '保存结果待核验' in result['message']
    assert result['devices']['host']['verified'] and not result['devices']['follower']['ok']
    assert effects == ['stop_host']


def test_host_reboot_verifies_idle_host_and_stops_live_follower(rig):
    cfg, e, effects, inspect = rig
    e['host_unit'].update(ActiveState='inactive', MainPID='0', ControlGroup='', InvocationID='')
    e['local_control_processes'] = []
    assert stop.operator_stop(cfg, lambda _: None, inspect)['ok']
    assert effects == ['save', 'disable_follower', 'retire']


def test_jetson_reboot_stops_host_and_queries_empty_follower(rig):
    cfg, e, effects, inspect = rig
    e['remote'].update(status=None, processes=[], process_identities={}, runtime_socket_exists=False)
    assert stop.operator_stop(cfg, lambda _: None, inspect)['ok']
    assert effects == ['save', 'stop_host']


def test_replaced_follower_process_is_not_terminated(rig, monkeypatch):
    cfg, e, _, inspect = rig
    def replace(*_):
        next(iter(e['remote']['process_identities'].values()))['start_ticks'] += 1
    monkeypatch.setattr(stop, 'disable_follower_controller', replace)
    result = stop.operator_stop(cfg, lambda _: None, inspect)
    assert not result['ok'] and result['devices']['host']['verified']
    assert e['remote']['processes']


def test_failed_save_does_not_discard_episode(rig, monkeypatch):
    cfg, _, effects, inspect = rig
    monkeypatch.setattr(stop, 'seal_recording', Mock(side_effect=RuntimeError('保存失败')))
    result = stop.operator_stop(cfg, lambda _: None, inspect)
    assert not result['ok'] and '保存失败' in result['message'] and not effects


@pytest.mark.parametrize('initial,allow,expected_write', [(0, True, False), (1, True, True), (1, False, False)])
def test_ownerless_motor_only_sends_disable_to_confirmed_enabled_drive(monkeypatch, initial, allow, expected_write):
    sock, check = Mock(), Mock()
    feedback = [initial, 0, 0, 0] if expected_write else [initial]*3
    monkeypatch.setattr(idle, 'read_motor_feedback', Mock(side_effect=feedback))
    r = idle.stop_motor(sock, 'can1', 4, '左臂', check, disable_enabled=allow)
    assert r['disabled'] == (expected_write or initial == 0)
    if expected_write:
        check.assert_called_once()
        cid, size, flags, _, _, data = struct.unpack('=IBBBB64s', sock.send.call_args.args[0])
        assert (cid, size, flags, data[:8]) == (4, 8, 1, b'\xff'*7+b'\xfd')
    else:
        sock.send.assert_not_called()


def test_healthy_session_holds_after_save_and_before_stopping(rig, monkeypatch):
    cfg, e, effects, inspect = rig
    e['remote']['status'].update(state='RUNNING', fault_bits=0)
    monkeypatch.setattr(stop, 'hold_following', lambda _: effects.append('hold'))
    assert stop.operator_stop(cfg, lambda _: None, inspect)['ok']
    assert effects[:2] == ['save', 'hold']
    receipt = stop.atomic_receipt.call_args.args[0]
    assert receipt['schema_version'] == 3 and receipt['consumed']
    assert recovery.verified_disable_reports(receipt['devices'])
    assert not recovery.known_power_down_eligible(dict(e, power_down_receipt=receipt))


def test_no_ack_keeps_follower_owner_and_still_stops_laptop(rig, monkeypatch):
    cfg, _, effects, inspect = rig
    monkeypatch.setattr(stop, 'disable_follower_controller', Mock(side_effect=RuntimeError('服务超时')))
    result = stop.operator_stop(cfg, lambda _: None, inspect)
    assert result['devices']['host']['verified'] and not result['devices']['follower']['ok']
    assert 'retire' not in effects
    pending = stop.atomic_receipt.call_args.args[0]
    assert pending['phase'] == 'verification_pending' and not pending['devices']['follower']['ok']
    assert not recovery.known_power_down_eligible(dict(rig[1], power_down_receipt=pending))


def test_missing_bus_does_not_block_other_bus(monkeypatch):
    from contextlib import nullcontext
    monkeypatch.setattr(idle, 'check_idle', lambda boot: None)
    monkeypatch.setattr(idle, 'adapter', lambda bus: 'same adapter')
    def identity(bus):
        if bus == 'can0':
            raise RuntimeError('BUS-OFF')
        return bus
    monkeypatch.setattr(idle, 'bus_identity', identity)
    sock = Mock()
    monkeypatch.setattr(idle.socket, 'socket', lambda *_: nullcontext(sock))
    monkeypatch.setattr(idle, 'read_motor_feedback', lambda *_: 0)
    result = idle.finish_drives('host', ['can0', 'can1'], 'boot')
    assert not result['verified'] and '8/16' in result['error']
    assert all(result['motors'][f'can1/{i}']['disabled'] for i in range(1, 9))
    assert not any(result['motors'][f'can0/{i}']['disabled'] for i in range(1, 9))
    sock.send.assert_not_called()


def test_stop_restores_idle_follower_links_before_verifying_drives(monkeypatch):
    from contextlib import nullcontext
    buses = ['can1', 'can2']
    restored = []
    def restore(side, interfaces, *, repair):
        assert side == 'follower' and interfaces == buses and repair
        restored.extend(interfaces)
        return {'ok': True, 'repaired': list(interfaces)}
    def identity(bus):
        if bus not in restored:
            raise RuntimeError('CAN 通信不可用')
        return bus
    monkeypatch.setattr(idle, 'check_idle', lambda boot: None)
    monkeypatch.setattr(idle, 'adapter', lambda bus: 'same adapter')
    monkeypatch.setattr(idle, 'endpoint', restore)
    monkeypatch.setattr(idle, 'bus_identity', identity)
    monkeypatch.setattr(idle.socket, 'socket', lambda *_: nullcontext(Mock()))
    sample = Mock(return_value=0)
    monkeypatch.setattr(idle, 'read_motor_feedback', sample)
    assert not idle.finish_drives('follower', buses, 'boot')['ok']
    assert not restored
    result = idle.finish_drives('follower', buses, 'boot', disable_enabled=True)
    assert recovery.verified_endpoint(result, buses)
    assert result['repaired'] == buses
    assert sample.call_count == 48


def test_fault_or_missing_proof_does_not_issue_direct_disable(monkeypatch):
    sock = Mock()
    monkeypatch.setattr(idle, 'read_motor_feedback', Mock(side_effect=RuntimeError('驱动报警')))
    with pytest.raises(RuntimeError):
        idle.stop_motor(sock, 'can0', 1, '右臂', Mock(), disable_enabled=True)
    sock.send.assert_not_called()


def test_only_an_abandoned_owned_unix_socket_is_removed(tmp_path, monkeypatch):
    monkeypatch.setattr(idle, 'check_idle', Mock())
    path = tmp_path / 'runtime.sock'
    with idle.socket.socket(idle.socket.AF_UNIX, idle.socket.SOCK_DGRAM) as sock:
        sock.bind(str(path))
        with pytest.raises(RuntimeError):
            idle.remove_stale_runtime('boot', path)
        assert path.exists()
    idle.remove_stale_runtime('boot', path)
    assert not path.exists()
    path.write_text('other')
    with pytest.raises(RuntimeError):
        idle.remove_stale_runtime('boot', path)
    assert path.read_text() == 'other'


def test_previous_failed_file_does_not_hold_idle_robot(rig, monkeypatch):
    cfg, e, _, inspect = rig
    idle_reply = dict(ok=True, running=False, phase='error', active_episode=None)
    e['remote']['recorder_status'] = idle_reply
    monkeypatch.setattr(stop, 'seal_recording', Mock(side_effect=RuntimeError('上一条保存不完整')))
    stop.RecorderClient.return_value.return_value = idle_reply
    result = stop.operator_stop(cfg, lambda _: None, inspect)
    assert result['ok'] and '保存未确认完整' in result['message']

@pytest.mark.parametrize('fault', ['missing_can', 'jetson_off', 'controller_timeout'])
def test_one_stop_then_manual_start_finishes_original_stop(rig, monkeypatch, tmp_path, fault):
    import teleop_readiness
    import start_teleop_from_console as start
    from test_console_teleop_lifecycle import cold
    cfg, e, effects, inspect = rig
    monkeypatch.setattr(stop, 'atomic_receipt', lambda receipt: e.update(power_down_receipt=copy.deepcopy(receipt)))
    idle_reply = dict(ok=True, running=False, phase='idle', active_episode=None)
    stop.RecorderClient.return_value.return_value = idle_reply
    original = copy.deepcopy(e['remote'])
    with monkeypatch.context() as failed:
        if fault == 'jetson_off':
            del e['remote']
            e['ssh_ok'] = False
            failed.setattr(stop, 'seal_recording', Mock(side_effect=zmq.Again()))
        elif fault == 'controller_timeout':
            failed.setattr(stop, 'disable_follower_controller', Mock(side_effect=RuntimeError('超时')))
        else:
            failed.setattr(stop, 'finish_drives', Mock(side_effect=RuntimeError('CAN 无反馈')))
        partial = stop.operator_stop(cfg, lambda _: None, inspect)
        assert partial['verification_pending'] and not partial['ok']
        assert e['power_down_receipt']['phase'] == 'verification_pending'
        with pytest.raises(RuntimeError):
            start.prepare_start(cfg, inspect(''), inspect)
    if fault == 'jetson_off':
        e['ssh_ok'] = True
        e['remote'] = dict(original, boot_id='new', processes=[], process_identities={},
                           runtime_socket_exists=False, status=None)
    e['motor_report'] = cold()['evidence']['motor_report']
    prior = e['power_down_receipt']['shutdown_id']
    # Run the normal button entry point. The only systemctl call is a mock.
    monkeypatch.setattr(start, 'verify_motor_preflight', lambda config: effects.append('preflight'))
    monkeypatch.setattr(start, 'RecorderClient', lambda endpoint: lambda cmd: idle_reply)
    monkeypatch.setattr(start, 'startup_log_cursor', lambda *args: None)
    new_unit = dict(InvocationID='new-session', ActiveState='active')
    monkeypatch.setattr(start, 'unit_status', Mock(side_effect=[e['host_unit'], new_unit, new_unit]))
    monkeypatch.setattr(start, 'follower_status', lambda peer: dict(leader_session_id=124))
    monkeypatch.setattr(start, 'apply_current_report', lambda status: dict(teleop_ready=True))
    monkeypatch.setattr(teleop_readiness, 'read_report', lambda: dict(probe_started_monotonic_ns=start.time.monotonic_ns()))
    acceptance = tmp_path / 'alignment-following.json'
    acceptance.write_text('{"accepted":true,"leader_session_id":124}')
    monkeypatch.setattr(start, 'Path', lambda _: acceptance)
    def restart(argv, **kwargs):
        assert argv == ['systemctl', '--user', 'restart', cfg['service']]
        assert e['power_down_receipt']['phase'] == 'complete' and effects[-1] == 'preflight'
        effects.append('restart')
    monkeypatch.setattr(start.subprocess, 'run', restart)
    assert start.start(cfg, inspect_fn=inspect)['ok']
    assert effects.count('restart') == 1
    assert e['power_down_receipt']['phase'] == 'complete'
    assert e['power_down_receipt']['shutdown_id'] == prior
    assert recovery.verified_disable_reports(e['power_down_receipt']['devices'])
    assert effects.count('stop_host') == 1
    assert effects.count('save') <= 1


def test_pending_stop_will_not_retire_replacement_or_interrupt_recording(rig, monkeypatch):
    import start_teleop_from_console as start
    cfg, e, effects, inspect = rig
    monkeypatch.setattr(stop, 'atomic_receipt', lambda receipt: e.update(power_down_receipt=copy.deepcopy(receipt)))
    monkeypatch.setattr(stop, 'disable_follower_controller', Mock(side_effect=RuntimeError('超时')))
    assert stop.operator_stop(cfg, lambda _: None, inspect)['verification_pending']
    next(iter(e['remote']['process_identities'].values()))['start_ticks'] += 1
    with pytest.raises(RuntimeError, match='控制会话'):
        start.prepare_start(cfg, inspect(''), inspect)
    assert 'retire' not in effects
    e['remote'].update(processes=[], process_identities={}, status=None, recorder_idle=False)
    with pytest.raises(RuntimeError, match='录制状态'):
        start.prepare_start(cfg, inspect(''), inspect)
    assert e['power_down_receipt']['phase'] == 'verification_pending'

def test_stop_requested_after_preflight_prevents_service_start(monkeypatch):
    import start_teleop_from_console as start
    from test_console_teleop_lifecycle import cold
    cfg = recovery.connection_config()
    status = cold()
    state = dict(cancelled=False)
    monkeypatch.setattr(start, 'verify_motor_preflight', Mock())
    monkeypatch.setattr(start, 'RecorderClient', lambda _: lambda cmd: dict(ok=True, running=False, active_episode=None))
    monkeypatch.setattr(start, 'unit_status', lambda _: dict(InvocationID='original'))
    monkeypatch.setattr(start, 'startup_log_cursor', lambda *args: state.update(cancelled=True))
    forbidden = Mock(side_effect=AssertionError('cancelled start reached systemctl'))
    monkeypatch.setattr(start.subprocess, 'run', forbidden)
    def check_cancel():
        if state['cancelled']:
            raise RuntimeError('cancelled')
    with pytest.raises(RuntimeError, match='cancelled'):
        start.start(cfg, inspect_fn=lambda peer: status, check_cancel=check_cancel)
    start.verify_motor_preflight.assert_called_once_with(cfg)
    forbidden.assert_not_called()


def test_interrupted_capture_waits_for_manual_result_while_controls_stop(rig, monkeypatch):
    import power_down_arms
    cfg, e, _, inspect = rig
    reply = dict(ok=True, phase='awaiting_result', running=True, recording_active=False,
                 active_episode=dict(episode_root='original'))
    e['remote'].update(recorder_status=reply, recorder_idle=False)
    request = stop.RecorderClient.return_value
    request.return_value = reply
    monkeypatch.setattr(stop, 'seal_recording', power_down_arms.seal_recording)
    result = stop.operator_stop(cfg, lambda _: None, inspect)
    assert result['ok'] and '原条目保留' in result['recording_warning']
    assert all(call.args == ('status',) for call in request.call_args_list)
