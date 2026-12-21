"""No hardware. Exercise one-click recovery after a disconnected leader USB box."""
import copy
from pathlib import Path
import sys
from types import SimpleNamespace
from unittest.mock import Mock, call

import pytest

sys.path.insert(0, str(Path(__file__).parents[1] / 'scripts'))
import recover_idle_host_can as repair
import start_teleop_from_console as start
import inspect_teleop_recovery as recovery
import stop_faulted_teleop as stop
from test_console_teleop_lifecycle import cold
from test_faulted_operator_stop import report, rig


def silent(bus='can0'):
    r = report(repair.BUSES)
    r.update(ok=False, verified=False, acknowledged=False, error='timeout')
    for j in range(1, 9):
        r['motors'][f'{bus}/{j}'] = dict(disabled=False, missing_feedback=True, error='timeout')
    return r


@pytest.fixture
def offline(tmp_path, monkeypatch):
    monkeypatch.setenv('OPENARM_TELEOP_PROFILE', 'jetson')
    cfg = recovery.connection_config()
    e = cold()['evidence']
    e.update(profile='jetson', peer=cfg['peer'], host_boot_id='host')
    e['remote'].update(boot_id='peer', process_identities={})
    root = tmp_path / 'box'
    for i, bus in enumerate(repair.BUSES):
        d = root / bus
        d.mkdir(parents=True)
        (d / 'ifindex').write_text(str(i+7))
        (d / 'device').symlink_to(root / 'interface')
    monkeypatch.setattr(repair, 'Path', lambda p: root if str(p) == '/sys/class/net' else Path(p))
    monkeypatch.setattr(repair, 'box_identity', lambda: ((root, 7), (root, 8)))
    monkeypatch.setattr(repair, 'idle_link', lambda bus: True)
    monkeypatch.setattr(repair, 'check_idle', Mock())
    monkeypatch.setattr(repair, 'authorize_host_can', Mock())
    monkeypatch.setattr(repair.time, 'sleep', Mock())
    monkeypatch.setattr(repair, 'finish_drives', Mock(return_value=report(repair.BUSES)))
    monkeypatch.setattr(repair, 'change_link', Mock(return_value=SimpleNamespace(returncode=0)))
    return cfg, e, lambda _: {'evidence': copy.deepcopy(e)}, Mock(), Mock()


@pytest.mark.parametrize('bus', repair.BUSES)
def test_only_failed_channel_reopened_then_read_only_validation(offline, bus):
    assert repair.retry_silent_host(*offline, report=silent(bus))
    assert repair.change_link.call_args_list == [call(bus, 'down'), call(bus, 'up')]
    repair.finish_drives.assert_called_once_with('host', list(repair.BUSES), 'host', disable_enabled=False)


@pytest.mark.parametrize('fault', ['fault_code', 'partial', 'enabled', 'recording', 'controller',
                                  'wrong_box', 'cancel', 'busy', 'active_peer', 'unknown'])
def test_no_mutation_without_isolated_timeout_and_idle_session(offline, monkeypatch, fault):
    cfg, e, inspect, progress, cancel = offline
    r = silent()
    if fault == 'fault_code': r['motors']['can0/4'] = dict(disabled=False, error='0x4')
    if fault == 'partial': r['motors']['can0/4'] = dict(disabled=True, states=[0]*3)
    if fault == 'enabled': r['motors']['can1/1'] = dict(disabled=False, states=[1]*3)
    if fault == 'recording': e['remote']['recorder_idle'] = False
    if fault == 'controller': e['local_control_processes'] = [990]
    if fault == 'active_peer': e['remote']['processes'] = [800]
    if fault == 'unknown': del r['motors']['can1/2']
    if fault == 'busy': monkeypatch.setattr(repair, 'idle_link', lambda bus: False)
    if fault == 'wrong_box': monkeypatch.setattr(repair, 'box_identity', Mock(side_effect=[('a',), ('b',)]))
    if fault == 'cancel': cancel.side_effect = RuntimeError('stop')
    if fault in ('cancel', 'wrong_box', 'busy'):
        with pytest.raises(RuntimeError):
            repair.retry_silent_host(*offline, report=r)
    else:
        assert not repair.retry_silent_host(*offline, report=r)
    repair.change_link.assert_not_called()


def test_no_second_retry_if_timeout_persists(offline):
    repair.finish_drives.return_value = silent()
    with pytest.raises(RuntimeError, match='已重连一次'):
        repair.retry_silent_host(*offline, report=silent())
    assert repair.change_link.call_count == 2


def test_session_change_during_auth_stops_retry(offline):
    cfg, e, inspect, progress, cancel = offline
    after = copy.deepcopy(e)
    after['remote']['recorder_idle'] = False
    repair.change_link.return_value = SimpleNamespace(returncode=1, stderr='a password is required')
    with pytest.raises(RuntimeError, match='已取消重连'):
        repair.retry_silent_host(cfg, e, Mock(side_effect=[inspect(''), {'evidence': after}]),
                                 progress, cancel, report=silent())
    repair.authorize_host_can.assert_called_once()
    repair.change_link.assert_called_once_with('can0', 'down')


def test_pending_start_requires_second_full_stop_receipt(rig, monkeypatch):
    cfg, e, effects, inspect = rig
    monkeypatch.setattr(stop, 'atomic_receipt', lambda r: e.update(power_down_receipt=copy.deepcopy(r)))
    monkeypatch.setattr(stop, 'finish_drives', Mock(side_effect=[silent(), silent(), report(repair.BUSES)]))
    stop.RecorderClient.return_value.return_value = dict(ok=True, running=False, phase='idle', active_episode=None)
    assert stop.operator_stop(cfg, lambda _: None, inspect)['verification_pending']
    e['motor_report'] = cold()['evidence']['motor_report']
    saved = e['power_down_receipt']['shutdown_id']
    monkeypatch.setattr(repair, 'retry_silent_host', Mock(return_value=True))
    monkeypatch.setattr(start, 'emit', Mock())
    result = start.prepare_start(cfg, inspect(''), inspect)
    repair.retry_silent_host.assert_called_once()
    receipt = result['evidence']['power_down_receipt']
    assert receipt['shutdown_id'] == saved and receipt['phase'] == 'complete'
    assert recovery.verified_disable_reports(receipt['devices'])
    assert stop.finish_drives.call_count == 3


@pytest.mark.parametrize('rx, tx, errors, listeners, allowed', [
    (0, 24, 128, 0, True), (1, 24, 128, 0, False), (0, 23, 128, 0, False),
    (0, 24, 0, 0, False), (0, 24, 128, 1, False)])
def test_idle_link_requires_no_receive_or_listeners(monkeypatch, tmp_path, rx, tx, errors, listeners, allowed):
    import json
    data = {'stats64': {'rx': {'packets': rx}, 'tx': {'packets': tx}},
            'linkinfo': {'info_data': {'berr_counter': {'rx': 0, 'tx': errors}}}}
    stats = tmp_path / 'stats'
    stats.write_text(f'    {listeners} current receive list entries (CRCV)\n')
    monkeypatch.setattr(repair, 'Path', lambda _: stats)
    monkeypatch.setattr(repair.subprocess, 'run', Mock(return_value=SimpleNamespace(stdout=json.dumps([data]))))
    assert repair.idle_link('can0') is allowed


def test_successful_authorization_then_one_cycle(offline):
    ok = SimpleNamespace(returncode=0)
    repair.change_link.side_effect = [SimpleNamespace(returncode=1, stderr='a password is required'), ok, ok]
    assert repair.retry_silent_host(*offline, report=silent())
    repair.authorize_host_can.assert_called_once()
    assert repair.change_link.call_args_list == [call('can0', 'down'), call('can0', 'down'), call('can0', 'up')]


def test_cold_timeout_requires_fresh_preflight_after_recovery(offline, monkeypatch):
    from preflight_motor_feedback import MissingFeedback
    cfg, e, inspect, progress, cancel = offline
    probe = Mock(side_effect=[MissingFeedback('timeout'), RuntimeError('still missing')])
    monkeypatch.setattr(start, 'verify_motor_preflight', probe)
    monkeypatch.setattr(start, 'emit', Mock())
    monkeypatch.setattr(start.subprocess, 'run', Mock(side_effect=AssertionError('unexpected restart')))
    repair.finish_drives.side_effect = [silent(), report(repair.BUSES)]
    with pytest.raises(RuntimeError, match='still missing'):
        start.start(cfg, inspect_fn=inspect)
    assert probe.call_count == 2
    assert repair.change_link.call_args_list == [call('can0', 'down'), call('can0', 'up')]
