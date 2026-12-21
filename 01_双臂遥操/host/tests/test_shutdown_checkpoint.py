"""Interrupt every post-disable boundary; preserve proof without relaxing start gates."""
import copy
import json
import subprocess
import sys
from pathlib import Path
from unittest.mock import Mock, patch

import pytest

sys.path.insert(0, str(Path(__file__).parents[1] / 'scripts'))
import inspect_teleop_recovery as recovery
import power_down_arms as stop
import start_teleop_from_console as start
from test_disconnect_recovery import normal_power_down


def initial():
    e = normal_power_down()
    e['host_unit'].update(ActiveState='active', MainPID='100', ControlGroup='/teleop')
    e['local_control_processes'] = [101, 102]
    return e


def with_checkpoint(tmp_path, monkeypatch):
    monkeypatch.setattr(recovery, 'POWER_DOWN_RECEIPT', tmp_path / 'receipt.json')
    before = initial()
    receipt = recovery.save_disable_checkpoint(before, before['power_down_receipt']['devices'])
    before['power_down_receipt'] = receipt
    after = copy.deepcopy(before)
    after['host_unit'].update(ActiveState='failed', MainPID='0', ControlGroup='')
    after['local_control_processes'] = []
    return before, after, receipt


def test_checkpoint_survives_process_exit_before_final_receipt(tmp_path, monkeypatch):
    before, after, receipt = with_checkpoint(tmp_path, monkeypatch)
    assert recovery.read_power_down_receipt() == receipt
    assert not recovery.known_power_down_eligible(before)
    assert recovery.known_power_down_eligible(before, allow_active_checkpoint=True)
    assert recovery.classify(before)['code'] == 'STOP_INCOMPLETE'
    assert recovery.classify(after)['code'] == 'OPERATOR_POWER_DOWN_CONFIRM'
    result = recovery.complete_disable_checkpoint(receipt['shutdown_id'], after)
    assert result['phase'] == 'complete'
    assert result['devices'] == receipt['devices']


@pytest.mark.parametrize('change', ['session', 'boot', 'process', 'invocation', 'enabled', 'estop', 'invalid_command', 'recorder', 'orphan_host'])
def test_checkpoint_never_admits_changed_or_faulted_evidence(tmp_path, monkeypatch, change):
    before, e, receipt = with_checkpoint(tmp_path, monkeypatch)
    if change == 'session': e['remote']['status']['leader_session_id'] += 1
    if change == 'boot': e['remote']['boot_id'] = 'new'
    if change == 'process': e['remote']['process_identities']['234']['start_ticks'] += 1
    if change == 'invocation': e['host_unit']['InvocationID'] = 'new'
    if change == 'enabled': e['motor_report']['host']['motors']['can0/1']['states'] = [1]
    if change == 'estop': e['remote']['status'].update(state='E_STOP', fault_bits=32)
    if change == 'invalid_command': e['remote']['status']['fault_bits'] = 10
    if change == 'recorder': e['remote']['recorder_idle'] = False
    if change == 'orphan_host': e['local_control_processes'] = [999]
    assert not recovery.known_power_down_eligible(e, allow_active_checkpoint=True)
    with pytest.raises(RuntimeError):
        recovery.complete_disable_checkpoint(receipt['shutdown_id'], e)
    assert recovery.read_power_down_receipt() == receipt


def test_retry_rechecks_identity_before_stopping_service(tmp_path, monkeypatch):
    before, after, receipt = with_checkpoint(tmp_path, monkeypatch)
    changed = copy.deepcopy(before)
    changed['remote']['process_identities']['234']['start_ticks'] += 1
    reads = iter([before, changed])
    with patch.object(stop, 'seal_recording'), patch.object(stop, 'RecorderClient'), \
            patch.object(stop, 'stop_service') as service:
        with pytest.raises(stop.ShutdownError):
            stop.resume_checkpoint(recovery.connection_config(), lambda _: {'evidence': next(reads)})
    service.assert_not_called()


def test_partial_motor_proof_is_never_checkpointed(tmp_path, monkeypatch):
    monkeypatch.setattr(recovery, 'POWER_DOWN_RECEIPT', tmp_path / 'receipt.json')
    e = initial(); reports = e['power_down_receipt']['devices']
    reports['host']['motors']['can0/1']['states'] = [0, 0]
    with pytest.raises(RuntimeError): recovery.save_disable_checkpoint(e, reports)
    assert not recovery.POWER_DOWN_RECEIPT.exists()


@pytest.mark.parametrize('already_stopped', [False, True])
def test_retry_finishes_from_checkpoint_without_motor_commands(tmp_path, monkeypatch, already_stopped):
    before, after, receipt = with_checkpoint(tmp_path, monkeypatch)
    current = after if already_stopped else before
    reads = iter([current, copy.deepcopy(current), after])
    with patch.object(stop, 'seal_recording'), patch.object(stop, 'RecorderClient'), \
            patch.object(stop, 'stop_service') as service, patch.object(stop, 'emit'), \
            patch.object(stop, 'DeviceProcess') as device, patch.object(stop, 'hold_following') as hold:
        result = stop.resume_checkpoint(recovery.connection_config(), lambda _: {'evidence': next(reads)})
    assert result['ok']
    assert service.call_count == (0 if already_stopped else 1)
    device.assert_not_called(); hold.assert_not_called()
    assert recovery.read_power_down_receipt()['phase'] == 'complete'


def test_repeated_completed_stop_is_idempotent(tmp_path, monkeypatch):
    before, after, receipt = with_checkpoint(tmp_path, monkeypatch)
    after['power_down_receipt'] = recovery.complete_disable_checkpoint(receipt['shutdown_id'], after)
    with patch.object(stop, 'seal_recording'), patch.object(stop, 'RecorderClient'), \
            patch.object(stop, 'stop_service') as service, patch.object(stop, 'emit'), \
            patch.object(stop, 'DeviceProcess') as device:
        result = stop.resume_checkpoint(recovery.connection_config(), lambda _: {'evidence': after})
    assert result['ok']
    service.assert_not_called(); device.assert_not_called()


def test_stop_failure_keeps_checkpoint_and_retry_is_available(tmp_path, monkeypatch):
    before, after, receipt = with_checkpoint(tmp_path, monkeypatch)
    with patch.object(stop, 'seal_recording'), patch.object(stop, 'RecorderClient'), \
            patch.object(stop, 'stop_service', side_effect=subprocess.TimeoutExpired('stop', 25)):
        with pytest.raises(subprocess.TimeoutExpired):
            stop.resume_checkpoint(recovery.connection_config(), lambda _: {'evidence': before})
    assert recovery.read_power_down_receipt() == receipt


@pytest.mark.parametrize('fail_at', ['stop', 'finish', 'checkpoint'])
def test_real_coordinator_checkpoints_before_service_exit(tmp_path, monkeypatch, fail_at):
    before = initial(); reports = before['power_down_receipt']['devices']; events = []
    monkeypatch.setattr(recovery, 'POWER_DOWN_RECEIPT', tmp_path / 'receipt.json')
    class Device:
        def __init__(self, side): self.side = side
        def arm(self): pass
        def go(self): pass
        def result(self): return reports[self.side]
        def close(self): pass
    def checkpoint(identity, proof):
        events.append('checkpoint')
        if fail_at == 'checkpoint': raise OSError('disk full')
        recovery.save_disable_checkpoint(identity, proof)
    def stop_service():
        events.append('stop')
        assert recovery.read_power_down_receipt()['phase'] == 'drives_disabled'
        if fail_at == 'stop': raise RuntimeError('interrupted stop')
    def finish(*_):
        events.append('finish'); raise RuntimeError('SSH unavailable after stop')
    with patch.object(stop, 'seal_recording'):
        result = stop.coordinate(None, lambda: None, Device, stop_service, lambda _: None,
            capture=lambda: before, checkpoint=checkpoint, finish=finish)
    assert not result['ok']
    if fail_at == 'checkpoint':
        assert events == ['checkpoint'] and not recovery.POWER_DOWN_RECEIPT.exists()
    else:
        assert events[:2] == ['checkpoint', 'stop']
        assert recovery.read_power_down_receipt()['devices'] == reports


@pytest.mark.parametrize('failure', ['systemctl', 'no_new_invocation'])
def test_failed_start_does_not_consume_valid_stop_receipt(tmp_path, monkeypatch, failure):
    _, after, receipt = with_checkpoint(tmp_path, monkeypatch)
    inspected = dict(recovery.classify(after), evidence=after)
    unit = dict(after['host_unit'], InvocationID='unit-instance', StandardOutput='journal')
    run = Mock(side_effect=RuntimeError('systemctl failed')) if failure == 'systemctl' else Mock()
    with patch.object(start, 'RecorderClient', return_value=lambda _: {'ok': True, 'running': False, 'active_episode': None}), \
            patch.object(start, 'unit_status', return_value=unit), patch.object(start, 'emit'), \
            patch.object(start, 'verify_motor_preflight'), \
            patch.object(start.subprocess, 'run', run), patch.object(start, 'consume_power_down_receipt') as consume:
        with pytest.raises(RuntimeError):
            start.start(recovery.connection_config(), inspect_fn=lambda _: inspected)
    consume.assert_not_called()
    assert recovery.read_power_down_receipt() == receipt


def stopped_watchdog(tmp_path, monkeypatch):
    from test_failed_start_cleanup import failed
    e = failed()['evidence']
    e['peer'] = recovery.connection_config()['peer']
    status = e['remote']['status']
    status.update(fault_bits=210, reason='controller reports CAN failure', first_fault={
        'fault_bits': 80, 'reason': 'controller process heartbeat timeout',
        'heartbeat': {'can_ok': True, 'estop_active': False, 'leader_session_id': status['leader_session_id']}})
    status['collection'].update(left_align_active=False, right_master_align_active=False, left_master_align_active=False)
    devices = normal_power_down()['power_down_receipt']['devices']
    devices['host']['verification_method'] = 'stopped_leader_refresh'
    monkeypatch.setattr(recovery, 'POWER_DOWN_RECEIPT', tmp_path / 'stop.json')
    e['power_down_receipt'] = recovery.save_disable_checkpoint(e, devices)
    return e


@pytest.mark.parametrize('change', ['estop', 'session', 'owner', 'enabled', 'align', 'missing_first_fault'])
def test_faulted_stop_cleanup_rejects_changed_evidence(tmp_path, monkeypatch, change):
    e = stopped_watchdog(tmp_path, monkeypatch)
    s = e['remote']['status']
    if change == 'estop': s['first_fault']['heartbeat']['estop_active'] = True
    if change == 'session': s['first_fault']['heartbeat']['leader_session_id'] += 1
    if change == 'owner': e['remote']['process_identities']['102']['start_ticks'] += 1
    if change == 'enabled': e['motor_report']['host']['motors']['can0/1']['states'] = [1]
    if change == 'align': s['collection']['right_master_align_active'] = True
    if change == 'missing_first_fault': s['first_fault'] = []
    assert not recovery.stopped_watchdog_cleanup(e)
    assert not recovery.known_power_down_eligible(e)


@pytest.mark.parametrize('failure', ['', 'motor', 'replaced', 'still_running'])
def test_faulted_stop_retry_only_retires_verified_session(tmp_path, monkeypatch, failure):
    from test_failed_start_cleanup import emptied
    import stop_without_gateway as gateway
    e = stopped_watchdog(tmp_path, monkeypatch)
    result = dict(recovery.classify(e), evidence=e)
    assert result['code'] == 'DISABLED_STACK_CLEANUP'
    with pytest.raises(RuntimeError, match='停止遥操并失能'):
        start.start_decision(result)
    second = copy.deepcopy(e)
    if failure == 'replaced':
        second['power_down_receipt']['shutdown_id'] = 'new'
    after = e if failure == 'still_running' else emptied(result)['evidence']
    reads = iter([e, second, after])
    inspect = lambda _: {'evidence': next(reads)}
    query = Mock(side_effect=RuntimeError('反馈缺失') if failure == 'motor' else None)
    terminate = Mock()
    monkeypatch.setattr(gateway, 'refresh_disabled', query)
    monkeypatch.setattr(gateway, 'terminate_follower', terminate)
    if failure:
        with pytest.raises(RuntimeError):
            stop.resume_checkpoint(recovery.connection_config(), inspect)
        assert terminate.call_count == (1 if failure == 'still_running' else 0)
        assert recovery.read_power_down_receipt() == e['power_down_receipt']
    else:
        assert stop.resume_checkpoint(recovery.connection_config(), inspect)['ok']
        terminate.assert_called_once_with(recovery.connection_config(), second)
        assert query.call_count == 2
        assert recovery.read_power_down_receipt()['consumed'] is True
        assert start.start_decision(dict(recovery.classify(after), evidence=after)) == 'cold'


@pytest.mark.parametrize('changed', [False, True])
def test_watchdog_during_confirmed_start_needs_matching_stop_record(tmp_path, monkeypatch, changed):
    from test_failed_start_cleanup import emptied
    from test_start_preflight_recovery import good_reports
    e = stopped_watchdog(tmp_path, monkeypatch)
    after = emptied({'evidence': e})
    after['evidence']['power_down_receipt'].update(phase='complete', consumed=True, stopped_fault_bits=210)
    if changed:
        after['evidence']['power_down_receipt']['service_invocation_id'] = 'other'
    del e['power_down_receipt']
    e['remote']['status'].update(state='ALIGNING', aligned=False, fault_bits=0,
        reason='explicit HOLD accepted; fresh RUN request required')
    before = dict(recovery.classify(e), evidence=e)
    reads = iter([before, before, after])
    monkeypatch.setattr(start, 'verify_motor_preflight', Mock(return_value=good_reports()))
    monkeypatch.setattr(stop, 'perform_stop', Mock(return_value={'ok': True}))
    if changed:
        with pytest.raises(RuntimeError, match='恢复凭据'):
            start.prepare_start(recovery.connection_config(), before, lambda _: next(reads))
    else:
        assert start.prepare_start(recovery.connection_config(), before, lambda _: next(reads)) == after


def clock_worker_fault(bits=80):
    from test_failed_start_cleanup import failed
    e = failed()['evidence']
    cfg = recovery.connection_config()
    e.update(peer=cfg['peer'], profile=cfg['profile'], local_control_processes=[11, 12])
    e['host_unit'].update(ActiveState='active', MainPID='10', ControlGroup='/teleop')
    s = e['remote']['status']
    s.pop('leader_session_id')
    s.update(fault_bits=16, reason='follower I/O worker stopped: ' + recovery.CLOCK_WORKER_ERROR,
             io_diagnostics=dict(worker_error=recovery.CLOCK_WORKER_ERROR, last_action_safe_rx_ns=1234))
    s['collection'].update(left_align_active=False, right_master_align_active=False, left_master_align_active=False)
    hb = dict(leader_session_id=45, controller_session_id=46, last_action_rx_ns=1234,
              can_ok=True, estop_active=False)
    timeout = 'controller process heartbeat timeout'
    e['remote']['clock_stop_watchdog'] = dict(state='FAULT', fault_bits=bits,
        reason=timeout if bits == 80 else 'local watchdog input rejected: unsupported local schema version',
        diagnostics={'heartbeat': dict(hb)}, leader_session_id=45, watchdog_session_id=47,
        reply_to=dict(type='command', command='status'),
        first_fault=dict(state='FAULT', fault_bits=80, reason=timeout, detected_monotonic_ns=7890,
                         heartbeat=hb, watchdog_session_id=47))
    return e


@pytest.mark.parametrize('bits', [80, 88])
def test_dead_receiver_stop_then_cold_start(tmp_path, monkeypatch, bits):
    import stop_without_gateway as gateway
    from test_failed_start_cleanup import emptied
    e = clock_worker_fault(bits)
    assert recovery.classify(e)['code'] == 'CLOCK_WORKER_STOP_REQUIRED'
    with pytest.raises(RuntimeError, match='停止遥操并失能'):
        start.start_decision(dict(recovery.classify(e), evidence=e))
    monkeypatch.setattr(recovery, 'POWER_DOWN_RECEIPT', tmp_path / 'stop.json')
    e['power_down_receipt'] = recovery.save_disable_checkpoint(e, normal_power_down()['power_down_receipt']['devices'])
    assert e['power_down_receipt']['leader_session_id'] == 45
    assert recovery.classify(e)['code'] == 'STOP_INCOMPLETE'
    stopped = copy.deepcopy(e)
    stopped['host_unit'].update(ActiveState='failed', MainPID='0', ControlGroup='')
    stopped['local_control_processes'] = []
    assert recovery.classify(stopped)['code'] == 'DISABLED_STACK_CLEANUP'
    assert not recovery.known_power_down_eligible(stopped)
    after = emptied({'evidence': stopped})['evidence']
    reads = iter([e, e, stopped, stopped, after])
    with patch.object(stop, 'seal_recording'), patch.object(stop, 'RecorderClient'), \
            patch.object(stop, 'stop_service') as host, patch.object(gateway, 'refresh_disabled') as query, \
            patch.object(gateway, 'terminate_follower') as terminate:
        assert stop.resume_checkpoint(recovery.connection_config(), lambda _: {'evidence': next(reads)})['ok']
    host.assert_called_once()
    terminate.assert_called_once()
    assert query.call_count == 2
    assert recovery.read_power_down_receipt()['consumed'] is True
    assert start.start_decision(dict(recovery.classify(after), evidence=after)) == 'cold'


@pytest.mark.parametrize('change', ['estop', 'other_rejection', 'worker_replaced', 'session', 'task',
                                    'missing_watchdog', 'unknown_owner', 'uncorrelated', 'different_heartbeat'])
def test_dead_receiver_stop_rejects_uncorroborated_session(tmp_path, monkeypatch, change):
    monkeypatch.setattr(recovery, 'POWER_DOWN_RECEIPT', tmp_path / 'stop.json')
    e = clock_worker_fault()
    w = e['remote']['clock_stop_watchdog']
    if change == 'estop': w['first_fault']['heartbeat']['estop_active'] = True
    if change == 'other_rejection': w.update(fault_bits=88, reason='local watchdog input rejected: invalid transition')
    if change == 'worker_replaced': w['first_fault']['watchdog_session_id'] += 1
    if change == 'session': w['leader_session_id'] += 1
    if change == 'task': e['remote']['status']['collection']['right_mode'] = 'RETURNING'
    if change == 'missing_watchdog': e['remote'].pop('clock_stop_watchdog')
    if change == 'unknown_owner': e['remote']['process_identities']['102']['argv'] = ['/unknown']
    if change == 'uncorrelated': w['reply_to'] = None
    if change == 'different_heartbeat': w['diagnostics']['heartbeat']['controller_session_id'] += 1
    assert recovery.clock_stop_identity(e) is None
    with pytest.raises(RuntimeError, match='会话身份不完整'):
        recovery.save_disable_checkpoint(e, normal_power_down()['power_down_receipt']['devices'])
    assert not recovery.POWER_DOWN_RECEIPT.exists()


@pytest.mark.parametrize('bits,interrupted', [(80, False), (88, False), (80, True), (88, True)])
def test_clock_stop_and_start_buttons_use_verified_receipt(tmp_path, monkeypatch, bits, interrupted):
    import stop_without_gateway as gateway
    from test_start_preflight_recovery import good_reports
    e = clock_worker_fault(bits)
    cfg = recovery.connection_config()
    devices = normal_power_down()['power_down_receipt']['devices']
    monkeypatch.setattr(recovery, 'POWER_DOWN_RECEIPT', tmp_path / 'stop.json')

    def inspect(_):
        current = copy.deepcopy(e)
        current['power_down_receipt'] = recovery.read_power_down_receipt()
        return dict(recovery.classify(current), evidence=current)

    def stop_host(_):
        e['host_unit'].update(ActiveState='failed', MainPID='0', ControlGroup='')
        e['local_control_processes'] = []

    def retire(_, before):
        assert recovery.stopped_watchdog_cleanup(before)
        e['remote'].update(processes=[], process_identities={}, status=None, runtime_socket_exists=False)
        e['remote'].pop('clock_stop_watchdog')

    monkeypatch.setattr(stop, 'hold_following', Mock())
    monkeypatch.setattr(stop, 'DeviceProcess', lambda side, *args: Mock(result=Mock(return_value=devices[side])))
    monkeypatch.setattr(stop, 'RecorderClient', lambda *_: lambda _: {
        'ok': True, 'phase': 'idle', 'running': False, 'active_episode': None})
    monkeypatch.setattr(stop, 'stop_service', stop_host)
    monkeypatch.setattr(gateway, 'refresh_disabled', Mock(return_value=good_reports()))
    monkeypatch.setattr(gateway, 'terminate_follower', retire)
    if interrupted:
        recovery.save_disable_checkpoint(e, devices)
        if bits == 88:
            with pytest.raises(RuntimeError, match='无效命令'):
                start.prepare_start(cfg, inspect(None), inspect)
            assert e['host_unit']['ActiveState'] == 'active'
        else:
            assert start.start_decision(start.prepare_start(cfg, inspect(None), inspect)) == 'cold'
            return
    assert stop.perform_stop(cfg, inspect_fn=inspect)['ok']
    assert start.start_decision(start.prepare_start(cfg, inspect(None), inspect)) == 'cold'
    assert recovery.read_power_down_receipt()['clock_stop_watchdog']['first_fault']['fault_bits'] == 80
