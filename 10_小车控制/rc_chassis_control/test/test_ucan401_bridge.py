import struct
import time
import unittest
from types import SimpleNamespace

try:
    from rc_chassis_control.lift_driver.ros_ucan401 import RosCanBus
except ModuleNotFoundError as exc:
    if exc.name in ('std_msgs', 'std_msgs.msg'):
        raise unittest.SkipTest('ROS std_msgs required for bridge tests')
    raise

from rc_chassis_control.lift_driver.canopen_node7 import Node, SdoError


class Publisher:
    def __init__(self):
        self.messages = []

    def publish(self, message):
        self.messages.append(bytes(message.data))

    def get_subscription_count(self):
        return 1


class BridgeTests(unittest.TestCase):
    def setUp(self):
        self.publisher = Publisher()
        node = SimpleNamespace(create_publisher=lambda *a: self.publisher,
                               create_subscription=lambda *a: None)
        self.bus = RosCanBus(node, 7)
        self.heartbeat()

    def receive(self, packet, age=0):
        stamp = time.monotonic_ns()-round(age*1e9)
        self.bus.receive(SimpleNamespace(data=stamp.to_bytes(8, 'little')+packet))

    def heartbeat(self, flags=0x30):
        packet = bytearray(32)
        packet[:2] = b'\x5a\xfe'
        packet[18], packet[-1] = flags, 0xA5
        self.receive(bytes(packet))

    def packet(self, channel=1, flags=0, identifier=0x587, payload=bytes(8)):
        return bytes((0x5A, (channel % 2)*128+len(payload), flags+(channel//2)*8))+identifier.to_bytes(4,'big')+payload+b'\xa5'

    def test_tx_carries_target_and_original_timestamp(self):
        self.bus.send(0x607, bytes.fromhex('2b4060005f000000'))
        stamp, identifier, size, payload = struct.unpack('<QIB8s', self.publisher.messages[-1])
        self.assertLessEqual(stamp, time.monotonic_ns())
        self.assertEqual((identifier, size, payload), (0x607, 8, bytes.fromhex('2b4060005f000000')))

    def test_mixed_channels_remote_extended_and_fd_ignored(self):
        for packet in (self.packet(channel=0), self.packet(channel=2), self.packet(flags=4),
                       self.packet(flags=2), self.packet(identifier=0x80000587),
                       self.packet(identifier=0x588)):
            self.receive(packet)
        self.assertEqual(self.bus.poll(), [])
        self.receive(self.packet(payload=b'12345678'))
        self.assertEqual(self.bus.poll(), [(0x587,b'12345678')])

    def test_delayed_response_does_not_become_fresh(self):
        self.receive(self.packet(), age=1.)
        self.assertEqual(self.bus.poll(), [])

    def test_emergency_blocks_motion_but_allows_disable(self):
        self.receive(self.packet(identifier=0x87, payload=bytes.fromhex('1020000000000000')))
        with self.assertRaisesRegex(RuntimeError, 'EMCY'):
            self.bus.send(0x607, bytes.fromhex('2b4060005f000000'))
        self.bus.send(0x607, bytes.fromhex('2b40600006000000'))
        self.assertEqual(len(self.publisher.messages), 1)

    def test_heartbeat_loss_and_bus_off_detected(self):
        self.bus.heartbeat_at = 0
        self.assertIn('heartbeat', self.bus.emergency)
        self.heartbeat(0x33)
        self.assertIn('Bus-off', self.bus.emergency)

    def test_queue_overflow_faults_instead_of_replaying_unbounded(self):
        for _ in range(129):
            self.receive(self.packet())
        self.assertIn('overflow', self.bus.emergency)

    def test_sdo_matches_node_index_and_decodes_signed_upload(self):
        bus = SimpleNamespace(poll=None, send=None)
        pending = []
        sent = []
        def send(identifier, data):
            sent.append((identifier,data))
            pending.extend([(0x588, bytes(8)), (0x587, bytes(8)),
                            (0x587, bytes.fromhex('43636000ffffffff'))])
        def poll():
            result = pending[:]
            pending.clear()
            return result
        bus.send, bus.poll = send, poll
        self.assertEqual(Node(bus).read(0x6063, signed=True), -1)
        self.assertEqual(sent, [(0x607,bytes.fromhex('4063600000000000'))])

    def test_sdo_abort_does_not_retry(self):
        bus = SimpleNamespace(poll=None, send=None)
        pending, sent = [], []
        def send(identifier,data):
            sent.append(data)
            pending.append((0x587, bytes.fromhex('8040600000000206')))
        def poll():
            result = pending[:]
            pending.clear()
            return result
        bus.send, bus.poll = send, poll
        with self.assertRaisesRegex(SdoError, '0x06020000'):
            Node(bus).write(0x6040,0x5F,2)
        self.assertEqual(len(sent),1)
