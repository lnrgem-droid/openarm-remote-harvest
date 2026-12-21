"""Small loopback-only diagnostic messages. No state, action or image payloads."""
import itertools
import json
import os
import socket
import time

PORT = 39571
_sock = None
_serial = {}
_pid = os.getpid()


def emit(stage, *fields, at=None):
    global _sock
    try:
        if _sock is None:
            _sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            _sock.setblocking(False)
        if stage not in _serial:
            _serial[stage] = itertools.count(1)
        packet = (stage, time.monotonic_ns() if at is None else at,
                  _pid, next(_serial[stage]), *fields)
        _sock.sendto(json.dumps(packet, separators=(",", ":")).encode(), ("127.0.0.1", PORT))
    except OSError:
        pass
