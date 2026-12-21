"""On-demand, local read-only access to snapshots from the existing SDK owner."""
import json
import logging
from pathlib import Path
import socket
import threading
import time

SOCKET = Path.home() / "openarm-rgbd-runtime" / "maturity-frames.sock"


def serve_snapshots(cameras):
    def serve():
        with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as listener:
            SOCKET.parent.mkdir(exist_ok=True)
            SOCKET.unlink(missing_ok=True)  # caller holds the camera service lock
            listener.bind(str(SOCKET))
            SOCKET.chmod(0o600)
            listener.listen(4)
            while True:
                client, _ = listener.accept()
                with client:
                    client.settimeout(2)
                    try:
                        items = [(cam.spec, cam.get()) for cam in cameras]
                        now = time.monotonic_ns()
                        frames = [(spec, frame) for spec, frame in items if frame is not None
                                  and 0 <= now - frame[0]["host_monotonic_ns"] <= 200_000_000]
                        headers = [dict(frame[0], serial=spec.serial) for spec, frame in frames]
                        client.sendall(json.dumps(headers).encode() + b"\n")
                        for _, (_, rgb, depth) in frames:
                            client.sendall(memoryview(rgb).cast("B"))
                            client.sendall(memoryview(depth).cast("B"))
                    except OSError:
                        continue

    def run():
        try:
            serve()
        except Exception:
            logging.exception("Maturity snapshot socket stopped")

    threading.Thread(target=run, name="maturity-snapshots", daemon=True).start()
