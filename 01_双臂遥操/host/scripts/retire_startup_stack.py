"""Before homing, release only an identified, already disabled old follower."""
import os
import sys

from inspect_teleop_recovery import connection_config, remote_evidence, host_control_evidence
from stop_without_gateway import refresh_disabled, terminate_follower
from teleop_owners import known_owners


def prepare(config, boot):
    def read():
        remote = remote_evidence(config['peer'], config, owners_only=False)
        if (remote['boot_id'] != boot or remote.get('can_ok') is not True
                or remote.get('recorder_idle') is not True):
            raise RuntimeError('Jetson 身份、CAN 或录制空闲状态未确认')
        if host_control_evidence(config).get('local_control_processes') != []:
            raise RuntimeError('主机还有其他机械臂控制进程，请先核实并停止')
        return remote

    def empty(remote):
        return (remote.get('processes') == [] and remote.get('process_identities') == {}
                and remote.get('runtime_socket_exists') is False and remote.get('status') is None)

    def retired_identity(remote):
        status = remote.get('status') or {}
        task = status.get('collection') or {}
        bits = status.get('fault_bits')
        held = status.get('state') in ('ALIGNING', 'READY') and bits == 0
        fault = (status.get('state') == 'FAULT' and bits in (1, 2, 3)
                 and status.get('reason') in ('controller reports CAN failure', 'leader action receive timeout'))
        if (not known_owners(remote, config, gateway=True) or type(bits) is not int or not (held or fault)
                or task.get('recording', 'unknown') is not None
                or task.get('transitioning_arms') != [] or task.get('return_phase') not in ('idle', 'hold')
                or any(task.get(side + '_mode') not in ('FOLLOW', 'HOLD') for side in ('left', 'right'))):
            raise RuntimeError('从端仍有任务、未知进程或其他故障，请先使用“停止遥操并失能”')
        return remote['process_identities'], status.get('leader_session_id')

    before = read()
    if empty(before):
        return
    identity = retired_identity(before)
    # A disabled old session can remain after a verified recovery stop. A
    # process name or a historic receipt alone cannot authorize retirement.
    refresh_disabled(config)
    now = read()
    if retired_identity(now) != identity:
        raise RuntimeError('核验失能期间从端会话变化，未退出新进程')
    terminate_follower(config, {'remote': now})
    after = read()
    if not empty(after):
        raise RuntimeError('旧控制进程或接口未退出，请使用“停止遥操并失能”复核')


if __name__ == '__main__':
    peer, boot = sys.argv[1:]
    os.environ['OPENARM_TELEOP_PROFILE'] = 'host-test' if peer == 'openarm-follower-test' else 'jetson'
    cfg = connection_config()
    try:
        if peer != cfg['peer']:
            raise RuntimeError('遥操目标与接线配置不符')
        prepare(cfg, boot)
    except Exception as exc:
        sys.exit('ERROR: 启动前会话核验失败，' + str(exc)[:240])
