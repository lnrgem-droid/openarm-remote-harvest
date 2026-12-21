"""Offline replay of the managed 300 ms watchdog trip. No hardware I/O."""
import subprocess
import sys
from pathlib import Path
from unittest.mock import Mock

import pytest

sys.path.insert(0, str(Path(__file__).parents[1] / 'scripts'))
import jetson_start_link as link
import start_teleop_from_console as start
from test_power_cycle_start import rig  # Fake drives, recorder, service and stop receipt.


def timeout(rig):
    cfg, e, query, effects, events, inspect = rig
    s = e['remote']['status']
    hb = dict(can_ok=True, estop_active=False, leader_session_id=123, controller_session_id=99,
              last_action_rx_ns=100, last_control_cycle_ns=101)
    why = 'leader action receive timeout'
    s.update(state='FAULT', reason=why, fault_bits=1, watchdog_session_id=44,
             reaction='position_hold', reaction_verified=True, action_age_ms=2.4,
             feedback_age_ms=1.9, safety_reply_age_ms=3., feedback_fresh_for_control=True,
             first_fault=dict(state='FAULT', reason=why, fault_bits=1, action_age_ms=308.14,
                              detected_monotonic_ns=50, watchdog_session_id=44, heartbeat=hb.copy()),
             diagnostics=dict(heartbeat=hb, heartbeat_age_ms=.5, action_age_ms=3.1))
    s['collection'].update(standard_home=dict(phase='idle', busy=False),
                           calibration_return=dict(phase='idle'))
    for endpoint in query.values():
        for axis in endpoint['motors']:
            endpoint['motors'][axis] = [1, 1, 1]
    def observed(peer):
        hb['last_action_rx_ns'] += 10
        hb['last_control_cycle_ns'] += 10
        return inspect(peer)
    return s, observed


def test_reconnected_watchdog_trip_uses_verified_stop_once(rig):
    cfg, e, query, effects, events, _ = rig
    s, read = timeout(rig)
    before = read('')
    assert before['code'] == 'LATCHED_FAULT'
    after = start.prepare_start(cfg, before, read)
    assert start.start_decision(after) == 'restart'
    for step in ['disable:host','disable:follower','stop_service']:
        assert effects.count(step) == 1
    assert all(i['event']=='progress' and '关闭机械臂电源' not in i['message'] for i in events)
    assert '指令接收超时' in events[0]['message']
    assert all(v == [0,0,0] for a in query.values() for v in a['motors'].values())


@pytest.mark.parametrize('change', ['age','frozen','estop','can','changed','record','home',
                                    'fault','replay','unknown','changed_worker','cancel'])
def test_bad_sample_must_not_stop_or_restart(rig, change):
    cfg, e, query, effects, events, inspect = rig
    s, read = timeout(rig)
    first = read('')
    hb = s['diagnostics']['heartbeat']
    if change == 'age': s['action_age_ms'] = 100.
    if change == 'estop': hb['estop_active'] = True
    if change == 'can': hb['can_ok'] = False
    if change == 'changed': e['host_unit']['InvocationID'] = 'new'
    if change == 'record': e['remote']['recorder_idle'] = False
    if change == 'home': s['collection']['standard_home']['busy'] = True
    if change == 'fault': s['fault_bits'] = 3
    if change == 'replay': hb['last_action_rx_ns'] = 30
    if change == 'unknown': s.pop('first_fault')
    if change == 'changed_worker': hb['controller_session_id'] = 98
    if change == 'frozen': read = inspect
    def cancel():
        if change == 'cancel': raise RuntimeError('取消')
    with pytest.raises(RuntimeError):
        start.prepare_start(cfg, first, read, check_cancel=cancel)
    assert not effects


@pytest.fixture
def wired(monkeypatch):
    monkeypatch.setenv('OPENARM_TELEOP_PROFILE','jetson')
    monkeypatch.setattr(link, 'local_link', lambda: '7')
    monkeypatch.setattr(link, 'host_idle', lambda _: True)
    monkeypatch.setattr(link.time,'sleep',lambda _:None)
    clock = iter(range(100))
    monkeypatch.setattr(link.time,'monotonic',lambda:next(clock))
    ssh = Mock()
    monkeypatch.setattr(link.subprocess,'run',ssh)
    return ssh


def test_panel_tries_saved_profile_only_once_and_rechecks(wired, monkeypatch):
    probe = Mock(side_effect=[False, False, True, True])
    monkeypatch.setattr(link, 'probe', probe)
    link.ensure_link(link.connection_config(),lambda _:None,lambda:None)
    assert probe.call_count == 4 and wired.call_count == 1
    command = wired.call_args.args[0]
    assert 'StrictHostKeyChecking=yes' in command and 'ControlPath=none' in command
    assert 'HostKeyAlias=192.0.2.2' in command
    assert wired.call_args.kwargs['input'] == link.RESTORE


@pytest.mark.parametrize('cause',['test-profile','unplugged','active','success','cancelled'])
def test_no_network_mutation(wired,monkeypatch,cause):
    config = link.connection_config()
    if cause == 'test-profile': config['profile']='host-test'
    if cause == 'unplugged': monkeypatch.setattr(link,'local_link',lambda:None)
    if cause == 'active': monkeypatch.setattr(link,'host_idle',lambda _:False)
    monkeypatch.setattr(link,'probe',lambda:cause=='success')
    def check():
        if cause=='cancelled': raise RuntimeError('cancel')
    if cause in ('test-profile','success'):
        link.ensure_link(config,lambda _:None,check)
    else:
        with pytest.raises(RuntimeError):
            link.ensure_link(config,lambda _:None,check)
    wired.assert_not_called()


def test_flap_resets_both_samples(wired,monkeypatch):
    generations = iter(['7', '8', '8', '8'])
    monkeypatch.setattr(link,'local_link',lambda:next(generations))
    probe = Mock(return_value=True)
    monkeypatch.setattr(link,'probe',probe)
    link.ensure_link(link.connection_config(), lambda _:None,lambda:None)
    assert probe.call_count==3
    wired.assert_not_called()


def test_bad_reverse_route_never_triggers_profile_change(wired):
    wired.return_value.returncode = 0
    wired.return_value.stdout = '192.0.2.1 23456 192.0.2.2 22\n[{"dev":"wlP1p1s0","prefsrc":"192.0.2.2"}]\neno1'
    with pytest.raises(RuntimeError, match='回程'):
        link.ensure_link(link.connection_config(), lambda _:None,lambda:None)
    assert wired.call_count == 1 and 'input' not in wired.call_args.kwargs


@pytest.mark.parametrize('case', ['exact','wrong_mac','unplugged','wrong_profile','other_ip',
                                'duplicate_ip','wrong_target','owner','unknown_owner','recording','socket'])
def test_jetson_switch_only_for_idle_known_profile(tmp_path,case):
    """Execute actual remote guard in a fake network with no system tools in PATH."""
    for tool in ('cat','awk'):
        (tmp_path/tool).symlink_to('/usr/bin/'+tool)
    (tmp_path/'address').write_text('00:00:00:00:00:00' if case=='wrong_mac' else '02:00:00:00:00:04')
    (tmp_path/'carrier').write_text('0' if case=='unplugged' else '1')
    if case=='socket':
        (tmp_path/'openarm_remote_runtime.sock').touch()
    helpers = r"""
nmcli() {
  if [[ $2 == GENERAL.CON-UUID ]]; then
    if [[ $case == wrong_profile ]]; then echo unknown; else echo 10000000-0000-4000-8000-000000000001; fi
  elif [[ $case == wrong_target ]]; then echo wrong
  else printf 'eno1\nmanual\n192.0.2.2/24\nyes\n192.0.2.1/32\nlink-local\n'; fi
}
ip() {
  if [[ $case == other_ip ]]; then echo '1: eno1 inet 203.0.113.8/24'
  elif [[ $case == duplicate_ip && $# == 4 ]]; then echo '2: enxUSB inet 192.0.2.2/24'
  else echo '1: eno1 inet 198.51.100.102/24'; fi
}
pgrep() {
  if [[ $case == owner ]]; then return 0; fi
  if [[ $case == unknown_owner ]]; then return 2; fi
  return 1
}
ss() { if [[ $case == recording ]]; then echo LISTEN; fi; }
fake_recorder() { return 4; }
sudo() { echo "$*" >> requests; }
"""
    code = link.RESTORE.replace('/sys/class/net/eno1/', './').replace('/tmp/openarm_', './openarm_')
    code = code.replace('/home/nvidia/miniconda3/envs/lerobot/bin/python','fake_recorder')
    result = subprocess.run(['/bin/bash','-s'],input=helpers+code,cwd=tmp_path,
                            env={'PATH':str(tmp_path),'case':case},text=True,capture_output=True,timeout=3)
    if case == 'exact':
        assert result.returncode == 0, result.stderr
        assert (tmp_path/'requests').read_text().splitlines() == [
            '-n nmcli --wait 0 connection up uuid 10000000-0000-4000-8000-000000000002 ifname eno1']
    else:
        assert result.returncode != 0
        assert not (tmp_path/'requests').exists()
