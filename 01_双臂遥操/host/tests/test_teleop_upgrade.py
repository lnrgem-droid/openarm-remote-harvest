"""Lifecycle regressions with fake controllers, never the live CAN interfaces."""
import copy
import json
from pathlib import Path
import subprocess
import sys
import threading
from unittest.mock import Mock

import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'scripts'))
import inspect_teleop_recovery as recovery
import retire_startup_stack as retire
import start_teleop_from_console as start
import stop_faulted_teleop as stop
import stop_without_gateway as gateway
import teleop_lifecycle as lifecycle
import teleop_owners as owners
import teleop_recorder as recorder
import terminate_isolated_follower as exact
from test_failed_start_cleanup import failed
from test_faulted_operator_stop import rig


def add_payload(r):
    r['processes'].append(105)
    r['process_identities']['105'] = dict(start_ticks=103, parent_pid=101,
        argv=['/usr/bin/python3', exact.PAYLOAD, '--ros-args', '-r', '__node:=right_payload_comp', ''])


def test_last_stop_with_unlisted_child_requires_new_stop_then_verifies_all(rig, monkeypatch):
    cfg, e, effects, inspect = rig
    monkeypatch.setattr(stop, 'atomic_receipt', lambda receipt: e.update(power_down_receipt=copy.deepcopy(receipt)))
    with monkeypatch.context() as patch:
        patch.setattr(stop, 'terminate_follower', Mock(side_effect=RuntimeError('未核验的子进程')))
        assert stop.operator_stop(cfg, lambda _: None, inspect)['verification_pending']
    add_payload(e['remote'])
    assert not stop.pending_stop_matches(e, cfg, e['power_down_receipt'])
    with pytest.raises(RuntimeError, match='控制会话'):
        start.prepare_start(cfg, inspect(''), inspect)
    assert 'retire' not in effects
    assert stop.operator_stop(cfg, lambda _: None, inspect)['ok']
    assert effects.count('retire') == 1
    assert recovery.verified_disable_reports(e['power_down_receipt']['devices'])
    assert e['power_down_receipt']['phase'] == 'complete'


@pytest.mark.parametrize('bad', ['parent', 'node', 'path', 'duplicate', 'unrelated', 'ticks', 'profile'])
def test_payload_must_be_the_deployed_child(bad):
    cfg = recovery.connection_config()
    r = failed()['evidence']['remote']
    add_payload(r)
    assert owners.known_owners(r, cfg, gateway=True)
    assert recovery.failed_start_cleanup_available(dict(failed()['evidence'], remote=r))
    child = r['process_identities']['105']
    if bad == 'parent':
        child['parent_pid'] = 102
    if bad == 'node':
        child['argv'][-2] += '2'
    if bad == 'path':
        child['argv'][1] = '/tmp/right-payload-comp'
    if bad == 'ticks':
        child['start_ticks'] = 99
    if bad == 'profile':
        cfg['profile'] = 'host-test'
    if bad in ('duplicate', 'unrelated'):
        r['processes'].append(106)
        r['process_identities']['106'] = copy.deepcopy(child)
        if bad == 'unrelated':
            r['process_identities']['106']['argv'] = ['/usr/bin/other']
    assert not owners.known_owners(r, cfg, gateway=True, allow_subset=True)


def test_payload_replaced_after_disable_ack_is_not_retired(rig, monkeypatch):
    cfg, e, effects, inspect = rig
    add_payload(e['remote'])
    def replace(*_):
        e['remote']['process_identities']['105']['start_ticks'] += 1
    monkeypatch.setattr(stop, 'disable_follower_controller', replace)
    result = stop.operator_stop(cfg, lambda _: None, inspect)
    assert result['verification_pending'] and 'retire' not in effects


def test_real_child_audit_never_signals(monkeypatch):
    import os
    pid = str(os.getpid())
    ids = {pid: exact.process_identity(pid)}
    evidence = dict(boot_id=Path('/proc/sys/kernel/random/boot_id').read_text().strip(),
                    process_identities=ids)
    send = Mock(side_effect=AssertionError('unexpected signal'))
    monkeypatch.setattr(exact.signal, 'pidfd_send_signal', send)
    assert exact.terminate_exact(evidence, audit_only=True) == {'checked_pids': [pid]}
    send.assert_not_called()


def test_ssh_failure_exposes_only_the_actual_error(monkeypatch):
    def fail(cmd, **kwargs):
        assert cmd[-1].endswith(' --retire')
        return subprocess.CompletedProcess(cmd, 1, '', 'traceback\nRuntimeError: 未核验的子进程 PID 105\n')
    monkeypatch.setattr(gateway.subprocess, 'run', fail)
    with pytest.raises(RuntimeError, match='PID 105') as exc:
        gateway.terminate_follower(recovery.connection_config(), failed()['evidence'])
    assert 'python3 -c' not in str(exc.value)


@pytest.mark.parametrize('cause', ['empty', 'known', 'replaced', 'recording', 'old_boot', 'foreign', 'enabled', 'estop'])
def test_start_retires_only_verified_disabled_processes(monkeypatch, cause):
    cfg = recovery.connection_config()
    original = failed()['evidence']['remote']
    add_payload(original)
    after = copy.deepcopy(original)
    after.update(status=None, runtime_socket_exists=False, processes=[], process_identities={})
    current = copy.deepcopy(original)
    if cause == 'replaced':
        current['process_identities']['105']['start_ticks'] += 1
    if cause == 'recording':
        original['recorder_idle'] = False
    if cause == 'old_boot':
        original['boot_id'] = 'different'
    if cause == 'foreign':
        original['process_identities']['105']['parent_pid'] = 102
    if cause == 'estop':
        original['status'].update(state='E_STOP', fault_bits=32)
    snapshots = [after] if cause == 'empty' else [original, current, after]
    monkeypatch.setattr(retire, 'remote_evidence', Mock(side_effect=snapshots))
    monkeypatch.setattr(retire, 'host_control_evidence', lambda _: {'local_control_processes': []})
    monkeypatch.setattr(retire, 'terminate_follower', Mock())
    monkeypatch.setattr(retire, 'refresh_disabled', Mock(side_effect=RuntimeError('带电') if cause == 'enabled' else None))
    if cause in ('known', 'empty'):
        retire.prepare(cfg, 'peer-boot')
    else:
        with pytest.raises(RuntimeError):
            retire.prepare(cfg, 'peer-boot')
    assert retire.terminate_follower.call_count == int(cause == 'known')
    if cause == 'empty':
        retire.refresh_disabled.assert_not_called()


def test_cross_window_stop_preempts_start_and_clears_on_exit(tmp_path, monkeypatch):
    monkeypatch.setattr(lifecycle, 'LIFECYCLE', tmp_path/'both.lock')
    monkeypatch.setattr(lifecycle, 'DAILY', tmp_path/'daily.lock')
    waiting = threading.Event()
    acquired = threading.Event()
    def other_window():
        with lifecycle.operator_action('stop', 'jetson', lambda _: waiting.set()):
            acquired.set()
    with lifecycle.operator_action('start', 'jetson', print) as check:
        with pytest.raises(RuntimeError):
            with lifecycle.operator_action('start', 'jetson', print):
                pytest.fail('two starts')
        thread = threading.Thread(target=other_window)
        thread.start()
        assert waiting.wait(2)
        with pytest.raises(RuntimeError, match='停止'):
            check()
        assert not acquired.is_set()
    thread.join(2)
    assert acquired.is_set()
    with lifecycle.operator_action('start', 'jetson', print) as check:
        check()


def test_current_log_only_and_diagnostic_timing(tmp_path, monkeypatch):
    logfile = tmp_path/'teleop.log'
    logfile.write_text('[5/6] earlier\n')
    cursor = start.startup_log_cursor({'StandardOutput': 'append:' + str(logfile)})
    assert lifecycle.startup_stage(cursor) is None
    with logfile.open('a') as out:
        out.write('[2/6] 从臂归位\n')
    assert lifecycle.startup_stage(cursor) == '[2/6] 从臂归位'
    monkeypatch.setattr(lifecycle, 'STATE', tmp_path)
    monkeypatch.setattr(lifecycle, '_OPERATION', None)
    lifecycle.begin('start', 'jetson')
    event = lifecycle.timed_event(dict(event='progress', message='检查'))
    assert event['elapsed_s'] >= 0
    assert json.loads((tmp_path/'teleop-lifecycle.jsonl').read_text())['operation'] == 'start'


def test_stop_reads_fresh_owners_but_no_passive_motor_scans(monkeypatch, rig):
    config, e, effects, inspect = rig
    calls = []
    def fresh(peer, *, owners_only=False):
        calls.append(owners_only)
        return inspect(peer)['evidence']
    monkeypatch.setattr(stop, 'session_snapshot', fresh)
    assert stop.operator_stop(config, lambda _: None)['ok']
    assert calls[0] is False and calls[-1] is False and all(calls[1:-1])
    assert len(calls) >= 5


def test_pending_status_no_hardware_or_service_calls(monkeypatch, capsys):
    receipt = dict(schema_version=3, phase='verification_pending', profile='jetson',
                   peer='openarm-jetson', devices={'host': {'verified': True}})
    monkeypatch.setattr(sys, 'argv', ['start', '--status', '--jetson', 'openarm-jetson',
                                      '--recorder', 'tcp://192.0.2.2:5557'])
    monkeypatch.setattr(recovery, 'read_power_down_receipt', lambda: receipt)
    monkeypatch.setattr(subprocess, 'run', Mock(side_effect=AssertionError('unexpected I/O')))
    assert start.main() == 0
    result = json.loads(capsys.readouterr().out)
    assert result['verification_pending'] and not result['stopped'] and '从端' in result['message']


def test_missing_recorder_only_recovers_once_and_never_uses_changed_session(monkeypatch):
    initial = failed()
    initial['evidence']['remote']['recorder_idle'] = False
    second = copy.deepcopy(initial)
    second['evidence']['remote'].update(recorder_idle=True, boot_id='different')
    monkeypatch.setattr(recorder, 'ensure_recorder', Mock())
    monkeypatch.setattr(start, 'emit', Mock())
    monkeypatch.setattr(start, 'prepare_start', Mock(side_effect=AssertionError('unexpected start')))
    with pytest.raises(RuntimeError, match='控制会话改变'):
        start.start(recovery.connection_config(), inspect_fn=Mock(side_effect=[initial, second]))
    recorder.ensure_recorder.assert_called_once()


def test_stop_result_missing_one_endpoint_never_passes():
    assert not lifecycle.stop_verified({'ok': True, 'devices': {'host': {'verified': True, 'ok': True}}})
    assert not lifecycle.stop_verified({'ok': True, 'verification_pending': True,
        'devices': {s: {'verified': True, 'ok': True} for s in ('host','follower')}})


@pytest.mark.parametrize('buses,accepted', [('can1 can2', True), ('can1 can1', False),
                                           ('can2 can2', False), ('can1 can0', False)])
def test_two_distinct_follower_homing_receipts(buses, accepted):
    source = (ROOT/'scripts/run_bimanual_remote_feedback.sh').read_text()
    fn = source[source.index('both_homed() {'):source.index('show_stage() {')]
    log = '\n'.join(f'[follower_gravity_pd.{bus}]: Startup homing reached upstream initial pose within 0.070 rad.'
                    for bus in buses.split())
    result = subprocess.run(['bash','-c',fn + 'both_homed follower can1 can2 "$1"', 'test', log])
    assert (result.returncode == 0) is accepted


@pytest.mark.parametrize('state,expected', [('RUNNING', 'hold'), ('FAULT', ''), ('E_STOP','')])
def test_service_term_does_not_repeat_hold_or_continue(state, expected):
    source = (ROOT/'scripts/run_bimanual_remote_feedback.sh').read_text()
    cleanup = source[source.index('cleanup() {'):source.index('# Also guard terminal')]
    traps = source[source.index('trap cleanup EXIT'):source.index('# Always replace')]
    commands = """
set -eu
SESSION_OWNED=true
exec 3>&2
remote_control() {
    if [[ $1 == status ]]; then printf '{"state": "%s"}' "$STATE"; else echo "$1" >&3; fi
}
""" + cleanup + traps + 'kill -TERM "$$"\necho unexpected\n'
    result = subprocess.run(['bash', '-c', commands], capture_output=True, text=True, env={'STATE':state})
    assert result.returncode == 0 and result.stdout == ''
    assert result.stderr.strip() == expected


def test_unavailable_monitor_cannot_reuse_last_green_sample(monkeypatch):
    import teleop_clients as clients
    monitor = clients.ReadOnlyMonitor('unused')
    monitor.sample = (1., {'connected':True, 'teleop_ready':True})
    monkeypatch.setattr(clients.time, 'monotonic', lambda: 3.)
    assert monitor.snapshot() == {'connected':False, 'teleop_ready':False}
