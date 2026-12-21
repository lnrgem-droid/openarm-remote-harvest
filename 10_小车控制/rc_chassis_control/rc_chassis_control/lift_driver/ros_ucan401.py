"""CAN1 transport through the chassis driver's exclusive UCAN401 serial owner."""
import queue
import struct
import threading
import time

from std_msgs.msg import UInt8MultiArray


class RosCanBus:
    def __init__(self, ros_node, node):
        self.node = node
        self.messages = queue.Queue(maxsize=128)
        self.heartbeat_at = 0.
        self.failure = None
        self.tx_requests = 0
        self.rx_sdo_frames = 0
        self.last_sdo_at = None
        self.heartbeat = threading.Event()
        self.publisher = ros_node.create_publisher(UInt8MultiArray, '/ucan401/can1_tx', 1)
        self.subscription = ros_node.create_subscription(
            UInt8MultiArray, '/ucan401/can1_rx', self.receive, 32)

    def receive(self, message):
        data = bytes(message.data)
        if len(data) < 10:
            return
        stamp = int.from_bytes(data[:8], 'little') / 1e9
        now = time.monotonic()
        if not 0 <= now-stamp <= .3:
            return
        packet = data[8:]
        if len(packet) == 32 and packet[:2] == b'\x5a\xfe' and packet[-1] == 0xA5:
            self.heartbeat_at = stamp
            if not packet[18] & 0x10:
                self.failure = 'UCAN401 CAN1 disabled'
            elif packet[18] & 3 == 3:
                self.failure = 'UCAN401 CAN1 Bus-off'
            self.heartbeat.set()
            return
        if (len(packet) < 8 or packet[0] != 0x5A or packet[1] & 0x80 == 0
                or packet[2] & 0x1E or packet[3] & 0x80 or packet[-1] != 0xA5
                or packet[1] & 0x7F > 8 or len(packet) != 8+(packet[1] & 0x7F)):
            return
        identifier = int.from_bytes(packet[3:7], 'big')
        payload = packet[7:-1]
        if identifier == 0x80+self.node and len(payload) >= 2:
            code = int.from_bytes(payload[:2], 'little')
            if code:
                self.failure = f'EMCY 0x{code:04X}'
        if identifier == 0x580+self.node and len(payload) == 8:
            self.rx_sdo_frames += 1
            self.last_sdo_at = stamp
            try:
                self.messages.put_nowait((identifier, payload))
            except queue.Full:
                self.failure = 'CAN1 response queue overflow'

    @property
    def emergency(self):
        if self.failure:
            return self.failure
        if time.monotonic()-self.heartbeat_at > 4:
            return 'UCAN401 bridge heartbeat lost'
        return None

    def __enter__(self):
        if not self.heartbeat.wait(5) or not self.publisher.get_subscription_count():
            raise RuntimeError('CAN1 bridge unavailable; enable can1_bridge_enabled in yhs_can_control')
        if self.emergency:
            raise RuntimeError(self.emergency)
        return self

    def __exit__(self, *args):
        pass

    def send(self, identifier, data):
        if not 0 <= identifier <= 0x7FF or len(data) > 8:
            raise ValueError('Expected standard classic CAN frame')
        disable = (identifier == 0x600+self.node and len(data) == 8
                   and data[:4] == b'\x2b\x40\x60\x00' and data[4:] == b'\x06\x00\x00\x00')
        if self.emergency and not disable:
            raise RuntimeError(self.emergency)
        packet = struct.pack('<QIB8s', time.monotonic_ns(), identifier, len(data), data)
        self.publisher.publish(UInt8MultiArray(data=list(packet)))
        self.tx_requests += 1

    def stats(self):
        return dict(tx_requests=self.tx_requests, rx_sdo_frames=self.rx_sdo_frames,
                    last_sdo_age_s=None if self.last_sdo_at is None else round(time.monotonic()-self.last_sdo_at, 3))

    def poll(self):
        result = []
        try:
            result.append(self.messages.get(timeout=.01))
        except queue.Empty:
            return result
        for _ in range(63):
            try:
                result.append(self.messages.get_nowait())
            except queue.Empty:
                break
        return result
