"""Expedited CANopen SDO client over SocketCAN CAN1."""
import time
import logging

LOG = logging.getLogger('kinco.position')




class SdoError(RuntimeError):
    pass


class Node:
    def __init__(self, bus, node=7):
        if not 1 <= node <= 127:
            raise ValueError('Invalid node ID')
        self.bus, self.node = bus, node

    def transmit(self, data):
        self.bus.send(0x600 + self.node, data)

    def exchange(self, data, timeout=2):
        self.bus.poll()
        # Recheck CH7 cancellation after draining, on every upload attempt.
        read_guard = getattr(self, 'read_guard', None)
        if data[0] == 0x40 and read_guard:
            read_guard()
        self.transmit(data)
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            for identifier, reply in self.bus.poll():
                if identifier != 0x580 + self.node or len(reply) != 8:
                    continue
                if reply[1:4] != data[1:4]:
                    continue
                if reply[0] == 0x80:
                    raise SdoError(f'{data[2]:02X}{data[1]:02X}:{data[3]:02X} abort 0x{int.from_bytes(reply[4:], "little"):08X}')
                return reply
        raise TimeoutError(f'SDO {data[2]:02X}{data[1]:02X}:{data[3]:02X} timeout; no retry')

    def read(self, index, sub=0, signed=False):
        request = b'\x40' + index.to_bytes(2, 'little') + bytes((sub,)) + bytes(4)
        for attempt in range(3):
            try:
                reply = self.exchange(request, timeout=.15)
                break
            except TimeoutError as exc:
                if attempt == 2:
                    raise TimeoutError(f'SDO {index:04X}:{sub:02X} read timeout after 3 attempts') from exc
                LOG.warning('SDO %04X:%02X read timeout (%d/3); retrying upload only',
                            index, sub, attempt+1)
                time.sleep(.01)
        if reply[0] not in (0x4F, 0x4B, 0x47, 0x43):
            raise SdoError(f'Unexpected upload command 0x{reply[0]:02X}')
        size = 4 - ((reply[0] >> 2) & 3)
        return int.from_bytes(reply[4:4+size], 'little', signed=signed)

    def write(self, index, value, size, sub=0, signed=False):
        if size not in (1, 2, 4):
            raise ValueError('Unsupported SDO size')
        data = bytes(({1: 0x2F, 2: 0x2B, 4: 0x23}[size],)) + index.to_bytes(2, 'little') + bytes((sub,)) + value.to_bytes(size, 'little', signed=signed).ljust(4, b'\0')
        reply = self.exchange(data)
        if reply[0] != 0x60:
            raise SdoError(f'Unexpected download command 0x{reply[0]:02X}')

    def checked_write(self, index, value, size, sub=0, signed=False):
        self.write(index, value, size, sub, signed)
        actual = self.read(index, sub, signed)
        if actual != value:
            raise SdoError(f'{index:04X}:{sub:02X} readback {actual} != {value}')
