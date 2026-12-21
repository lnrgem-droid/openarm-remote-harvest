"""Recovery on an explicit START click after a link or drive interruption.

Admission is not proof of a physical power cycle. It recognizes only known,
idle control owners. Fresh drive queries and a verified stop remain mandatory.
The caller holds both lifecycle locks and obtained support/re-home confirmation.
"""


from teleop_owners import known_owners


def eligible(result, config, *, unmanaged_timeout=False):
    """Do not reset E-stop, motor faults, active collection or unknown owners."""
    try:
        e = result['evidence']; r = e['remote']; unit = e['host_unit']
        if (e.get('profile') != config['profile'] or e.get('peer') != config['peer']
                or e.get('ssh_ok') is not True or e.get('host_can_ok') is not True
                or r.get('can_ok') is not True or r.get('recorder_idle') is not True
                or not e.get('host_boot_id') or not r.get('boot_id')
                or unit.get('LoadState') != 'loaded'
                or not isinstance(e.get('local_control_processes'), list)):
            return False
        active = (unit.get('ActiveState') == 'active' and int(unit['MainPID']) > 1
                  and bool(unit.get('ControlGroup')) and bool(e['local_control_processes']))
        stopped = (unit.get('ActiveState') in ('inactive', 'failed') and unit.get('MainPID') == '0'
                   and unit.get('ControlGroup') == '' and e['local_control_processes'] == [])
        if unmanaged_timeout:
            if not (stopped and unit.get('InvocationID') == '' and result.get('code') == 'LATCHED_FAULT'
                    and orphaned_leader_timeout(r.get('status') or {})):
                return False
        elif not unit.get('InvocationID'):
            return False
        if not (active or stopped):
            return False
        status = r.get('status')
        if status is None:
            # The dedicated stop path independently proves gateway absence again.
            return r.get('runtime_socket_exists') is False and known_owners(r, config, gateway=False)
        if r.get('runtime_socket_exists') is not True or not known_owners(r, config, gateway=True):
            return False
        if type(status.get('leader_session_id')) is not int or status['leader_session_id'] <= 0:
            return False
        bits = status.get('fault_bits')
        if type(bits) is not int:
            return False
        if status.get('state') == 'FAULT':
            if (bits not in (1, 2, 3) or status.get('reason') not in
                    ('leader action receive timeout', 'controller reports CAN failure')):
                return False
        elif status.get('state') not in ('RUNNING', 'READY') or bits != 0:
            return False
        c = status['collection']
        return (c.get('recording', 'unknown') is None and c.get('transitioning_arms') == []
                and c.get('return_phase') in ('idle', 'hold')
                and c.get('left_static_hold_phase') == 'idle'
                and c.get('left_mode') in ('FOLLOW', 'HOLD') and c.get('right_mode') in ('FOLLOW', 'HOLD')
                and all(c.get(key) is False for key in
                    ('left_align_active', 'right_master_align_active', 'left_master_align_active')))
    except (KeyError, ValueError, TypeError, AttributeError):
        return False


def orphaned_leader_timeout(status):
    timeout = 'leader action receive timeout'
    first = status.get('first_fault') or {}
    heartbeat = status.get('diagnostics', {}).get('heartbeat') or {}
    collection = status.get('collection') or {}
    return (status.get('state') == 'FAULT'
            and (status.get('fault_bits'), status.get('reason')) in
                ((1, timeout), (3, 'controller reports CAN failure'))
            and first.get('state') == 'FAULT' and first.get('fault_bits') == 1
            and first.get('reason') == timeout
            and first.get('heartbeat', {}).get('leader_session_id') == status.get('leader_session_id')
            and first.get('heartbeat', {}).get('estop_active') is False
            and heartbeat.get('estop_active') is False
            and collection.get('return_phase') == 'idle'
            and collection.get('left_mode') == collection.get('right_mode') == 'FOLLOW')


def retire_disabled_follower(config, result, inspect_fn, *, progress=None):
    """Finish a terminal-launched session after its leader has exited."""
    from start_teleop_from_console import emit, identity, start_decision
    from stop_without_gateway import refresh_disabled, terminate_follower
    progress = progress or emit
    progress({'event': 'progress', 'message': '正在逐台核验 32 个电机的失能反馈，再退出旧从端会话…'})
    refresh_disabled(config)
    again = inspect_fn(config['peer'])
    if identity(result) != identity(again) or not eligible(again, config, unmanaged_timeout=True):
        raise RuntimeError('核验期间旧会话或任务状态已改变，清理已停止')
    terminate_follower(config, again['evidence'])
    refresh_disabled(config)
    after = inspect_fn(config['peer'])
    old, new = again['evidence'], after['evidence']
    if (new.get('host_unit') != old['host_unit'] or new.get('host_boot_id') != old['host_boot_id']
            or new['remote'].get('boot_id') != old['remote']['boot_id'] or start_decision(after) != 'cold'):
        raise RuntimeError('清理后未确认两端可正常冷启动，请检查控制状态')
    progress({'event': 'progress', 'message': '旧从端会话已退出，32 个电机已复核失能。'})
    return after


def managed_timeout(result):
    e = result['evidence']
    status = e['remote'].get('status') or {}
    return (e['host_unit'].get('ActiveState') == 'active'
            and status.get('state') == 'FAULT'
            and (status.get('fault_bits') == 1 or status.get('reason') == 'leader action receive timeout'))


def timeout_sample(result, config, previous=None):
    """Qualify live traffic in the latched session. Never issue RESET or RUN."""
    from teleop_readiness import number
    if not managed_timeout(result) or not eligible(result, config):
        raise RuntimeError('超时会话、控制进程或任务状态已改变，未继续恢复')
    s = result['evidence']['remote']['status']
    first = s.get('first_fault') or {}
    diag = s.get('diagnostics') or {}
    hb = diag.get('heartbeat') or {}
    original = first.get('heartbeat') or {}
    c = s['collection']
    if not (s['fault_bits'] == 1 and orphaned_leader_timeout(s)
            and s.get('reaction') == 'position_hold' and s.get('reaction_verified') is True
            and hb.get('can_ok') is True and original.get('can_ok') is True
            and hb.get('leader_session_id') == s['leader_session_id']
            and hb.get('controller_session_id') == original.get('controller_session_id')
            and first.get('watchdog_session_id') == s.get('watchdog_session_id')
            and (c.get('standard_home') or {}).get('phase') == 'idle'
            and (c.get('standard_home') or {}).get('busy') is False
            and (c.get('calibration_return') or {}).get('phase') == 'idle'):
        raise RuntimeError('未确认单一动作接收超时、位置保持或空闲状态，请先核查故障')
    ages = [s.get('action_age_ms'), s.get('feedback_age_ms'), diag.get('action_age_ms'),
            diag.get('heartbeat_age_ms'), s.get('safety_reply_age_ms')]
    # Use the normal 100 ms freshness gate, not the much longer trip threshold.
    if (s.get('feedback_fresh_for_control') is not True
            or not all(number(age) and 0 <= age < 100 for age in ages)):
        raise RuntimeError('主从通信或反馈仍不稳定，请检查直连网线后再启动')
    sample = (s.get('watchdog_session_id'), hb.get('controller_session_id'),
              first.get('detected_monotonic_ns'), hb.get('last_action_rx_ns'),
              hb.get('last_control_cycle_ns'))
    if not all(type(n) is int and n > 0 for n in sample) or min(sample[3:]) <= sample[2]:
        raise RuntimeError('未收到故障后的新动作和控制反馈，不恢复旧会话')
    if previous is not None and (sample[:3] != previous[:3] or sample[3] <= previous[3]
                                 or sample[4] <= previous[4]):
        raise RuntimeError('通信未连续更新或故障已变化，未执行失能或启动')
    return sample


def recover(config, result, inspect_fn, *, check_cancel=lambda: None):
    from start_teleop_from_console import identity, start_decision, verify_motor_preflight, emit
    from power_down_arms import perform_stop
    from stop_without_gateway import refresh_disabled
    if not eligible(result, config):
        raise RuntimeError('旧会话不符合供电恢复条件，未执行失能或启动')
    link_fault = managed_timeout(result)
    previous = None
    if link_fault:
        emit({'event': 'progress', 'message':
              '主臂指令接收超时，正在连续核验 3 次通信、位置保持和任务状态。请保持四臂支撑。'})
        previous = timeout_sample(result, config)
        check_cancel()
        current = inspect_fn(config['peer'])
        if identity(current) != identity(result):
            raise RuntimeError('检查期间超时会话已改变，未执行失能或启动')
        previous = timeout_sample(current, config, previous)
    emit({'event': 'progress', 'message': '检查旧会话的两端供电和 32 个电机反馈…'})
    # Healthy 0/1 feedback is required from EVERY drive. A missing supply, motor
    # alarm, stale response or BUS-OFF cannot be repaired by restarting owners.
    check_cancel()
    verify_motor_preflight(config, require_disabled=False)
    again = inspect_fn(config['peer'])
    if (identity(again) != identity(result) or not eligible(again, config)
            or link_fault != managed_timeout(again)):
        raise RuntimeError('电机查询期间会话或任务状态改变，未执行失能或启动')
    if link_fault:
        timeout_sample(again, config, previous)
    emit({'event': 'progress', 'message':
          '预检通过，正在停止旧会话并核验全部失能。请保持供电和四臂支撑。'})
    def progress(event):
        # STOP's final power-off instructions do not apply to an internal restart.
        if event.get('event') == 'progress' and event.get('message'):
            emit({'event': 'progress', 'message': '启动前恢复 · ' + event['message']})
    check_cancel()
    stopped = perform_stop(config, inspect_fn=inspect_fn, progress=progress)
    if stopped.get('ok') is not True:
        raise RuntimeError('旧会话失能未完成：' + str(stopped.get('message', '未知错误')))
    check_cancel()
    after = inspect_fn(config['peer'])
    old, new = result['evidence'], after['evidence']
    if (new.get('host_boot_id') != old['host_boot_id']
            or new['remote'].get('boot_id') != old['remote']['boot_id']
            or new['host_unit'].get('InvocationID') != old['host_unit']['InvocationID']
            or start_decision(after) not in ('restart', 'cold')):
        raise RuntimeError('失能后旧会话退出未核验，未重新使能')
    refresh_disabled(config)
    latest = inspect_fn(config['peer'])
    if identity(latest) != identity(after) or start_decision(latest) != start_decision(after):
        raise RuntimeError('恢复结束前状态改变，未重新使能')
    emit({'event': 'progress', 'message': '32/32 电机已确认失能。请保持供电，等待新会话归位和对齐。'})
    return latest
