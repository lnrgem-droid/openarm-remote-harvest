"""A lost route drops just that control sample, including during a fault hold."""
import errno
from unittest.mock import Mock

import pytest

from remote_teleop_protocol import decode_message
from remote_teleop_runtime.common import send_latest_datagram
from test_follower_hold_continuity import gateway as follower_gateway
from test_leader_collection_routing import gateway


def test_failed_action_is_never_counted_or_replayed(gateway):
    gateway.sock.sendto = Mock(side_effect=[OSError(errno.ENETUNREACH, 'no route'), None])
    gateway.tick()
    assert gateway.sent == 0 and not gateway.action_history
    gateway.axes[0] = .25
    gateway.tick()
    action = decode_message(gateway.sock.sendto.call_args.args[0])
    assert action.sequence == 2 and action.axes[0] == .25
    assert gateway.sent == 1 and list(gateway.action_history) == [2]


def test_follower_can_report_latched_fault_after_link_returns(tmp_path):
    node = follower_gateway(tmp_path)
    node.publish_target(node.last_feedback_ns)
    node.sequence, node.peer_ip = 0, '192.0.2.1'
    node.velocities = node.efforts = (0.,) * 16
    node.udp = Mock()
    node.udp.sendto.side_effect = [OSError(errno.ENETUNREACH, 'no route'), None]
    node.send_state(node.last_feedback_ns)
    node.safety = {'state': 'FAULT', 'fault_bits': 1}
    node.send_state(node.last_feedback_ns + 400_000_000)
    state = decode_message(node.udp.sendto.call_args.args[0])
    assert state.sequence == 2 and state.control_state.name == 'FAULT' and state.fault_bits == 1


def test_unexpected_socket_failure_remains_visible():
    sock = Mock()
    sock.sendto.side_effect = OSError(errno.EBADF, 'closed socket')
    with pytest.raises(OSError) as exc:
        send_latest_datagram(sock, b'state', ('192.0.2.1', 50011))
    assert exc.value.errno == errno.EBADF
