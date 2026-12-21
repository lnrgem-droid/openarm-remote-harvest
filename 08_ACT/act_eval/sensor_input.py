"""Direct, read-only input for timing diagnostics. Uses the same source times as Live."""
from contextlib import ExitStack
import os
from pathlib import Path
import socket
import struct
import subprocess

from observations import Live
from registry import ROLES


JOINT_PACKET = struct.Struct("=q16d")


class DirectSensors(Live):
    def __init__(self, reader_binary, *, with_actions=False):
        super().__init__()
        self.reader_binary = reader_binary
        self.with_actions = with_actions

    def __enter__(self):
        import zmq

        with ExitStack() as setup:
            ctx = zmq.Context()
            setup.callback(ctx.term)
            self.sub = ctx.socket(zmq.SUB)
            setup.callback(self.sub.close, 0)
            self.sub.setsockopt(zmq.RCVHWM, 6)
            self.sub.setsockopt(zmq.SUBSCRIBE, b"rgb/")
            if self.with_actions:
                self.sub.connect("ipc:///tmp/openarm_rgbd_raw.ipc")
                self._connect_states()
                setup.callback(self._close_states)
            else:
                for role in ROLES:
                    ipc = Path.home() / "openarm-rgbd-runtime" / f"rgb-{role}.ipc"
                    if not ipc.is_socket():
                        raise ValueError(f"缺少 {role} 相机直读接口 {ipc}")
                    self.sub.connect("ipc://" + str(ipc))
            self.joints, sender = socket.socketpair(socket.AF_UNIX, socket.SOCK_DGRAM)
            setup.callback(self.joints.close)
            with sender:
                self.joints.setblocking(False)
                self.reader = subprocess.Popen(
                    ["bash", "-c", 'source /opt/ros/humble/setup.bash && exec "$1" "$2"',
                     "joint-reader", str(self.reader_binary), str(sender.fileno())],
                    pass_fds=(sender.fileno(),), env={**os.environ, "ROS_LOCALHOST_ONLY": "1"})
            setup.callback(self._stop_reader)
            self.poller = zmq.Poller()
            self.poller.register(self.sub, zmq.POLLIN)
            self.poller.register(self.joints.fileno(), zmq.POLLIN)
            self.latest = {}
            self.direct_state = None
            self.resources = setup.pop_all()
        return self

    def _stop_reader(self):
        if self.reader.poll() is None:
            self.reader.terminate()
        try:
            self.reader.wait(timeout=2)
        except subprocess.TimeoutExpired:
            self.reader.kill()
            self.reader.wait()

    def _snapshot(self):
        if self.reader.poll() is not None:
            raise RuntimeError("只读 ROS 关节订阅已退出")
        self.poller.poll(5)
        self._drain_rgb()
        packet = None
        for _ in range(128):
            try:
                packet = self.joints.recv(JOINT_PACKET.size + 1)
            except BlockingIOError:
                break
        if packet is not None:
            stamp, *position = JOINT_PACKET.unpack(packet)
            self.direct_state = {"data": {
                side + "_arm": {"position": position[i:i+8], "joint_stamp_ns": [stamp]*8}
                for side, i in (("left", 0), ("right", 8))}}
        state = self.direct_state
        if self.with_actions and state is not None:
            with self.state_lock:
                if self.reader_error is not None:
                    raise ValueError("遥操指令桥读取中断") from self.reader_error
                bridge = self.latest_state
            if bridge is not None:
                state = {"data": {**state["data"],
                                  "teleop_action": bridge["data"].get("teleop_action", {})}}
        return state, self.latest

    def __exit__(self, *exc):
        self.resources.close()
        del self.sub
