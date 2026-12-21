"""Linux receive timestamps with a conservative monotonic conversion per clock epoch.

The kernel timestamps arrival, not when Python eventually drains the socket.
CLOCK_REALTIME is not monotonic: a fixed offset with a 1ms lower-bound guard
is checked on every packet. After a clock step the worker discards the old
queue before installing another mapping; it never reinterprets that queue.
See https://docs.kernel.org/networking/timestamping.html (SO_TIMESTAMPNS_NEW).
"""
import socket
import struct
import time

SO_TIMESTAMPNS_NEW = 64  # Linux UAPI: __kernel_timespec, two signed 64-bit fields.
CLOCK_GUARD_NS = 1_000_000


class ReceiveClockChanged(RuntimeError):
    """The current packet and queue are no longer in a trusted clock epoch."""


class KernelReceiveClock:
    def __init__(self, sock, *, monotonic=time.monotonic_ns, realtime=time.time_ns):
        self.monotonic, self.realtime = monotonic, realtime
        self.low, self.high, _ = self._best_sample()
        if self.high-self.low > CLOCK_GUARD_NS:
            raise RuntimeError('cannot establish bounded kernel receive clock')
        sock.setsockopt(socket.SOL_SOCKET, SO_TIMESTAMPNS_NEW, 1)

    def _sample(self):
        before = self.monotonic()
        wall = self.realtime()
        after = self.monotonic()
        return before-wall, after-wall, wall

    def _best_sample(self):
        return min((self._sample() for _ in range(3)), key=lambda sample: sample[1]-sample[0])

    def recalibrate_if_empty(self, queue_empty):
        low, high, _ = self._best_sample()
        # Sample BEFORE proving the UDP queue empty. A later race can only
        # lose a packet at the new monotonic cutoff, never admit the old queue.
        if high-low > CLOCK_GUARD_NS or not queue_empty():
            return False
        self.low, self.high = low, high
        return True

    def timestamp(self, ancillary, flags):
        low, high, wall = self._sample()
        if high-low > CLOCK_GUARD_NS:
            return None  # Scheduling uncertainty: never pretend the packet is new.
        if low < self.low-CLOCK_GUARD_NS or high > self.high+CLOCK_GUARD_NS:
            raise ReceiveClockChanged('kernel receive clock changed')
        if flags & (socket.MSG_TRUNC | socket.MSG_CTRUNC):
            return None
        stamps = [data for level, kind, data in ancillary
                  if level == socket.SOL_SOCKET and kind == SO_TIMESTAMPNS_NEW]
        if len(stamps) != 1 or len(stamps[0]) != 16:
            return None
        sec, ns = struct.unpack('=qq', stamps[0])
        if sec <= 0 or not 0 <= ns < 1_000_000_000:
            return None
        realtime_ns = sec*1_000_000_000+ns
        if realtime_ns > wall:
            return None
        return realtime_ns+self.low-CLOCK_GUARD_NS
