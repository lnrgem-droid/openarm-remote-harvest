"""Keep the SDK's blocking calls out of the recorder's Python interpreter."""
from contextlib import ExitStack
import json
from pathlib import Path
import socket
import subprocess
import sys
import time

import numpy as np

from rgbd_inputs import RGBD, SIZE


def serve(peer, capture_dir, serials):
    sys.path.insert(0, capture_dir)
    from camera import Camera, open_devices

    context, devices = open_devices(serials, allow_missing=True)
    with ExitStack() as stack:
        cameras = {}
        for role, device in devices.items():
            camera = Camera(device, serials[role])
            camera.start()
            stack.callback(camera.close)
            cameras[role] = camera

        # Read through the SDK history in order, even if several frames arrived
        # during one scheduling pause. Missing cameras must not stall preview.
        sent = {}
        heartbeat = 0
        while True:
            batch = {}
            for role, camera in cameras.items():
                if camera.error is not None:
                    continue
                history = camera.history()
                if not history:
                    continue
                if role not in sent:
                    frame = history[-1]
                else:
                    frame = next((f for f in history if f.header["sequence"] > sent[role]), None)
                if frame is not None:
                    batch[role] = frame
                    sent[role] = frame.header["sequence"]
            if not batch and time.monotonic() < heartbeat:
                time.sleep(.003)
                continue
            headers = [dict(f.header, role=r, serial=serials[r], width=SIZE[0], height=SIZE[1],
                            rgb_format="rgb8", depth_unit="mm", aligned_depth_to_rgb=True)
                       for r, f in batch.items()]
            peer.sendall(json.dumps(headers).encode() + b"\n")
            for f in batch.values():
                peer.sendall(f.rgb)
                peer.sendall(f.depth)
            heartbeat = time.monotonic() + .08


def start_feed(stack, capture_dir, serials):
    parent, child = socket.socketpair()
    with child:
        try:
            proc = subprocess.Popen([sys.executable, "-B", str(Path(__file__).resolve()), str(child.fileno()),
                                     str(capture_dir), json.dumps(serials)], pass_fds=(child.fileno(),))
        except BaseException:
            parent.close()
            raise

    def close():
        parent.close()
        try:
            proc.wait(timeout=4)
        except subprocess.TimeoutExpired:
            proc.terminate()
            proc.wait(timeout=4)

    stack.callback(close)
    parent.settimeout(20)  # USB initialization
    stream = stack.enter_context(parent.makefile("rb"))
    current = {}

    def read_batch():
        line = stream.readline(32768)
        parent.settimeout(1.0)  # The child sends heartbeats even with no valid images.
        if not line:
            raise EOFError("相机直连进程已退出，请检查 USB 和相机启动信息")
        for header in json.loads(line):
            rgb = np.empty((SIZE[1], SIZE[0], 3), np.uint8)
            depth = np.empty((SIZE[1], SIZE[0]), "<u2")
            if stream.readinto(rgb) != rgb.nbytes or stream.readinto(depth) != depth.nbytes:
                raise EOFError("相机直连帧不完整")
            current[header["role"]] = RGBD(header, rgb, depth)
        return current.copy()

    def latest():
        try:
            return read_batch()
        except OSError as exc:
            # A partial message cannot be retried without losing framing.
            raise EOFError(f"相机直连传输中断 · {exc}") from exc

    return latest


if __name__ == "__main__":
    with socket.socket(fileno=int(sys.argv[1])) as peer:
        try:
            serve(peer, sys.argv[2], json.loads(sys.argv[3]))
        except (BrokenPipeError, ConnectionResetError):
            pass
