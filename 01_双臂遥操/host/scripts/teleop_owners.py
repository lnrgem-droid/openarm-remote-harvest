"""One allowlist for the bimanual follower, including optional payload control."""
from terminate_isolated_follower import payload_pid


def owner_roles(remote, config):
    """Return {role: PID}. Incomplete or ambiguous evidence is never trusted."""
    ids = remote.get('process_identities')
    if not isinstance(ids, dict) or not ids:
        raise ValueError('缺少从端进程身份')
    if sorted(map(int, ids)) != sorted(remote['processes']):
        raise ValueError('从端进程清单不完整')
    root = {'jetson': '/home/nvidia', 'host-test': '/home/openarm'}[config['profile']]
    root += '/dev/openarm-remote-harvest/ros2_robot/'
    payload = payload_pid(ids)
    roles = {}
    for pid, item in ids.items():
        if (str(int(pid)) != str(pid) or int(pid) <= 1
                or type(item['start_ticks']) is not int or item['start_ticks'] <= 0):
            raise ValueError('从端进程标识无效')
        argv = item['argv']
        if not isinstance(argv, list) or not argv or not all(isinstance(a, str) for a in argv):
            raise ValueError('从端进程参数无效')
        if pid == payload and config['profile'] == 'jetson':
            role = 'payload'
        elif argv[:5] == ['/usr/bin/python3', '/opt/ros/humble/bin/ros2', 'launch',
                          'remote_teleop_runtime', 'bimanual_follower.launch.py']:
            role = 'launch'
        elif (argv[0].startswith(root)
              and argv[0].endswith('/openarm_gravity_pd_control/openarm_gravity_pd_node')
              and '__node:=follower_gravity_pd' in argv):
            role = 'controller'
        elif len(argv) >= 2 and argv[0] == '/usr/bin/python3' and argv[1].startswith(root):
            if argv[1].endswith('/remote_teleop_runtime/remote-teleop-follower'):
                role = 'gateway'
            elif argv[1].endswith('/remote_teleop_follower_safety/remote-teleop-follower-watchdog'):
                role = 'watchdog'
            else:
                raise ValueError('未知从端程序')
        else:
            raise ValueError('未知从端进程')
        if role in roles:
            raise ValueError('从端发现重复控制进程 ' + role)
        roles[role] = pid
    return roles


def known_owners(remote, config, *, gateway, allow_subset=False):
    try:
        roles = set(owner_roles(remote, config))
    except (KeyError, TypeError, ValueError, AttributeError, IndexError):
        return False
    expected = {'controller', 'launch', 'watchdog'}
    if gateway:
        expected.add('gateway')
    roles.discard('payload')  # Valid only as the checked launcher's direct child.
    return bool(roles) and (roles <= expected if allow_subset else roles == expected)
