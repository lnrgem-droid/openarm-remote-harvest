"""Wired preflight for an operator-confirmed START. Never manage a running link.

Only this installation's known idle eno1 + E1R mismatch can change profiles.
No interface reset, IP edits, changes to SSH trust, or motor commands.
"""
import json
from pathlib import Path
import subprocess
import time

from inspect_teleop_recovery import connection_config, host_control_evidence

HOST = '192.0.2.1'
PEER = '192.0.2.2'
NIC = 'enp59s0'
LINK = Path('/sys/class/net') / NIC
# Stable IPv6 address of the E1R profile on this Jetson, scoped to the cable.
E1R_V6 = '2001:db8::42'
SSH = ['ssh', '-T', '-o', 'BatchMode=yes', '-o', 'StrictHostKeyChecking=yes',
       '-o', 'HostKeyAlias=' + PEER, '-o', 'ControlPath=none', '-o', 'ConnectTimeout=3']
PROBE = """echo "$SSH_CONNECTION"
ip -j -4 route get 192.0.2.1
ip -o -4 addr show to 192.0.2.2/32 | awk '{print $2}'"""

# Streamed on stdin, not installed as a remote service. Abort before any write
# unless this exact address conflict is proven and no controller is present.
RESTORE = r"""
set -euo pipefail
export LC_ALL=C
test "$(cat /sys/class/net/eno1/address)" = 02:00:00:00:00:04
test "$(cat /sys/class/net/eno1/carrier)" = 1
test "$(nmcli -g GENERAL.CON-UUID dev show eno1)" = 10000000-0000-4000-8000-000000000001
test "$(ip -o -4 addr show dev eno1 | awk '{print $4}')" = 198.51.100.102/24
addresses=$(ip -o -4 addr show)
if [[ "$addresses" == *" inet 192.0.2."* ]]; then exit 2; fi
profile=10000000-0000-4000-8000-000000000002
test "$(nmcli -g connection.interface-name,ipv4.method,ipv4.addresses,ipv4.never-default,ipv4.routes,ipv6.method con show uuid "$profile")" = 'eno1
manual
192.0.2.2/24
yes
192.0.2.1/32
link-local'
test ! -e /tmp/openarm_remote_runtime.sock
test ! -e /tmp/openarm_follower_watchdog.sock
require_absent() {
  if pgrep -f "$1" >/dev/null; then exit 3; else test "$?" -eq 1; fi
}
controllers='(^|[ /])(openarm_gravity_pd_node|right-payload-comp|remote-teleop-follower(-watchdog)?|bimanual_follower.launch.py|left_only_follower.launch.py)( |$)'
require_absent "$controllers"
listeners=$(ss -H -ltn 'sport = :5557')
if [ -n "$listeners" ]; then
  /home/nvidia/miniconda3/envs/lerobot/bin/python - <<'PY_IDLE'
import zmq
s=zmq.Context.instance().socket(zmq.REQ)
s.linger=0
s.rcvtimeo=s.sndtimeo=1500
s.connect('tcp://127.0.0.1:5557')
s.send_json({'command':'status'})
r=s.recv_json()
if not (r.get('ok') is True and r.get('running') is False and r.get('phase') in ('idle','error')
        and r.get('active_episode','unknown') is None):
    raise SystemExit(4)
PY_IDLE
else
  require_absent '(^|[ /])jetson_record_manager[.]py( |$)'
fi
require_absent "$controllers"
test "$(nmcli -g GENERAL.CON-UUID dev show eno1)" = 10000000-0000-4000-8000-000000000001
sudo -n nmcli --wait 0 connection up uuid "$profile" ifname eno1
"""


def local_link():
    try:
        carrier = (LINK / 'carrier').read_text().strip()
    except OSError:
        return None
    if carrier != '1':
        return None
    p = subprocess.run(['ip', '-j', '-4', 'route', 'get', PEER], capture_output=True,
                       timeout=2, text=True, check=True)
    route, = json.loads(p.stdout)
    if route.get('dev') != NIC or route.get('prefsrc') != HOST or route.get('gateway'):
        return None
    return (LINK / 'carrier_changes').read_text().strip()


def probe():
    p = subprocess.run(SSH + ['-4', '-o', 'HostName=' + PEER, 'openarm-jetson', PROBE],
                       timeout=6, text=True, capture_output=True)
    if p.returncode:
        return False
    lines = p.stdout.strip().splitlines()
    if len(lines) != 3:
        raise RuntimeError('Jetson 直连地址缺失或在多个网口上重复，未启动')
    connection, raw_route, assigned = lines
    route, = json.loads(raw_route)
    # The source and return path must match even when a different USB adapter
    # is already configured. Only the saved eno1 profile may be auto-selected.
    if (connection.split()[::2] != [HOST, PEER] or route.get('prefsrc') != PEER
            or not assigned.startswith(('en', 'eth')) or route.get('dev') != assigned or route.get('gateway')):
        raise RuntimeError('Jetson 回程路由与直连网口不符，请检查网口，未启动')
    return True


def host_idle(config):
    e = host_control_evidence(config)
    unit = e.get('host_unit') or {}
    return (unit.get('LoadState') == 'loaded' and unit.get('ActiveState') in ('inactive', 'failed')
            and unit.get('MainPID') == '0' and unit.get('ControlGroup') == ''
            and e.get('local_control_processes') == [] and e.get('host_control_owners') == {})


def ensure_link(config, progress, check_cancel):
    """Under both START locks. Retry reads only. No background reconnection."""
    if config['profile'] != 'jetson':
        return
    if config['peer'] != 'openarm-jetson' or config['peer_ip'] != PEER:
        raise RuntimeError('Jetson 目标不匹配')
    progress('正在核对笔记本和 Jetson 的直连网口及回程路由…')
    attempted = False
    consecutive = 0
    last = None
    deadline = time.monotonic() + 15
    while time.monotonic() < deadline:
        check_cancel()
        generation = local_link()
        if generation is not None and probe():
            consecutive = consecutive + 1 if generation == last else 1
            if consecutive >= 2 and generation == local_link():
                progress('已通过双向直连检查，继续核验控制会话。')
                return
        else:
            consecutive = 0
            if generation is not None and not attempted and host_idle(config):
                check_cancel()
                attempted = True
                progress('未连通遥操地址，检查板载网口是否误用了 E1R 配置…')
                # A profile switch can end IPv6 SSH. Only a fresh verified
                # IPv4 round trip can count as success, never the SSH exit code.
                try:
                    subprocess.run(SSH + ['-6', '-o', 'HostName=' + E1R_V6 + '%%' + NIC,
                                          'openarm-jetson', 'bash -s'],
                                   input=RESTORE, timeout=8, text=True, capture_output=True)
                except subprocess.TimeoutExpired:
                    pass
        last = generation
        time.sleep(.5)
    raise RuntimeError('直连未恢复，请检查网线、Jetson 电源和 192.0.2.2。未执行失能或归位')
