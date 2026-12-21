"""Linux classic SocketCAN transport. Interface bitrate is configured by Linux."""
import logging
import socket
import struct

LOG = logging.getLogger('kinco.position')
FRAME = struct.Struct('=IB3x8s')


class SocketCanBus:
    def __init__(self, interface, node):
        self.interface, self.node = interface, node
        self.emergency = None
        self.socket = None

    def __enter__(self):
        self.socket = socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
        try:
            # Only standard data SDO responses and EMCY for this node.
            filters = b''.join(struct.pack('=II', identifier, 0xE00007FF)
                               for identifier in (0x580+self.node, 0x80+self.node))
            self.socket.setsockopt(socket.SOL_CAN_RAW, socket.CAN_RAW_FILTER, filters)
            self.socket.settimeout(.01)
            self.socket.bind((self.interface,))
        except BaseException:
            self.socket.close()
            raise
        return self

    def __exit__(self, *args):
        self.socket.close()

    def send(self, identifier, data):
        if not 0 <= identifier <= 0x7FF or len(data) > 8:
            raise ValueError('Expected classic CAN standard data frame')
        frame = FRAME.pack(identifier, len(data), data.ljust(8, b'\0'))
        LOG.debug('TX %03X %s', identifier, data.hex(' '))
        if self.socket.send(frame) != FRAME.size:
            raise OSError('Incomplete CAN send; no retry')

    def poll(self):
        packets = []
        # Bounded drain prevents a busy bus from starving cancellation checks.
        for _ in range(64):
            try:
                raw = self.socket.recv(FRAME.size)
            except socket.timeout:
                break
            if len(raw) != FRAME.size:
                continue
            identifier, size, data = FRAME.unpack(raw)
            if identifier & 0xE0000000 or size > 8:
                continue
            data = data[:size]
            LOG.debug('RX %03X %s', identifier, data.hex(' '))
            if identifier == 0x80+self.node and len(data) >= 2:
                code = int.from_bytes(data[:2], 'little')
                if code:
                    self.emergency = f'EMCY 0x{code:04X}'
            packets.append((identifier, data))
        return packets
