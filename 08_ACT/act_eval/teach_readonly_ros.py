"""Jetson-side feedback reader for the teaching recorder."""
import json
import math
import os
from pathlib import Path
import select
import socket
import sys
import time
import uuid

TOPIC = "/follower/joint_states"
NAMES = tuple(
    f"openarm_{side}_{name}"
    for side in ("left", "right")
    for name in [*(f"joint{i}" for i in range(1, 8)), "finger_joint1"]
)
SAMPLE_PERIOD_NS = 20_000_000
MAX_FEEDBACK_AGE_NS = 100_000_000
WATCHDOG_SOCKET = "/tmp/openarm_follower_watchdog.sock"
# This request only reads the watchdog snapshot. The recorder never sends HOLD.
WATCHDOG_STATUS = b'{"schema_version":1,"type":"command","command":"status"}'


def sample(msg, now):
    """Normalize channel order and require fresh feedback from both ACT drives."""
    fields = msg.header.frame_id.split("/")
    v6 = len(fields)==9 and fields[0]=="act-v6"
    if not v6 and (len(fields) != 7 or fields[0] != "act-v2"):
        return None
    try:
        left, right, left_mode, right_mode, left_epoch, right_epoch = map(int, fields[1:7])
    except ValueError:
        return None
    if (left_mode, right_mode) != (0, 0) or min(left, right, left_epoch, right_epoch) <= 0:
        return None
    if min(now - left, now - right) < 0 or max(now - left, now - right) > MAX_FEEDBACK_AGE_NS:
        return None
    index = {name: i for i, name in enumerate(msg.name)}
    if len(index) != len(msg.name) or set(NAMES).difference(index):
        return None
    order = [index[name] for name in NAMES]
    out = {}
    for field in ("position", "velocity", "effort"):
        values = getattr(msg, field)
        if len(values) != len(msg.name):
            return None
        vector = [values[i] for i in order]
        if not all(map(math.isfinite, vector)):
            return None
        out[field] = vector
    stamp = msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec
    if stamp <= 0:
        return None
    return dict(type="sample", drive_frame=msg.header.frame_id, ros_stamp_ns=stamp, received_monotonic_ns=now,
                drive_sample_ns=[left, right], drive_epoch=[left_epoch, right_epoch], **out)


def emit(event):
    print(json.dumps(event, ensure_ascii=False, allow_nan=False), flush=True)


def stop_transition(previous, current):
    if previous is None or previous["session"] != current["session"]:
        return None
    if previous["state"] != "RUNNING" or current["state"] not in ("READY", "FAULT", "E_STOP"):
        return None
    lo, hi = previous["stamp"], current["stamp"]
    if not 0 < hi - lo <= MAX_FEEDBACK_AGE_NS:
        return None
    return dict(type="stop_signal", source="watchdog_status", before_ns=lo, after_ns=hi,
                state=current["state"], reason=current["reason"])


class WatchdogObserver:
    def __init__(self):
        self.sock = socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM)
        self.sock.bind("\0act-teach-" + uuid.uuid4().hex)
        self.sock.setblocking(False)
        self.last_request = 0
        self.previous = None

    def poll(self, now):
        try:
            reply = json.loads(self.sock.recv(8192))
            received = time.monotonic_ns()
            stamp = reply["snapshot_monotonic_ns"]
            session = reply["watchdog_session_id"]
            if (reply.get("reply_to") == {"type": "command", "command": "status"}
                    and type(stamp) is int and type(session) is int
                    and 0 <= received - stamp <= MAX_FEEDBACK_AGE_NS
                    and (self.previous is None or stamp > self.previous["stamp"])):
                current = dict(stamp=stamp, session=session, state=reply["state"],
                               reason=str(reply.get("reason", "")))
                event = stop_transition(self.previous, current)
                if event is not None:
                    emit(event)
                self.previous = current
        except (OSError, ValueError, KeyError, TypeError):
            pass
        if now - self.last_request >= SAMPLE_PERIOD_NS:
            self.last_request = now
            try:
                self.sock.sendto(WATCHDOG_STATUS, WATCHDOG_SOCKET)
            except OSError:
                pass


def main():
    import rclpy
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from sensor_msgs.msg import JointState

    rclpy.init(args=[])
    node = rclpy.create_node("act_teach_observer_" + uuid.uuid4().hex[:8],
                            enable_rosout=False, start_parameter_services=False,
                            allow_undeclared_parameters=False)
    last_received = last_output = time.monotonic_ns()
    source_stamp = None
    epoch = None

    def receive(msg):
        nonlocal last_received, last_output, source_stamp, epoch
        now = time.monotonic_ns()
        if now - last_output < SAMPLE_PERIOD_NS:
            return
        row = sample(msg, now)
        if row is None:
            return
        if epoch is not None and row["drive_epoch"] != epoch:
            raise ValueError("从臂驱动在记录中重启，本次保留为中断记录。")
        stamps = row["drive_sample_ns"]
        if source_stamp is not None and any(a <= b for a, b in zip(stamps, source_stamp)):
            return
        source_stamp = stamps
        epoch = row["drive_epoch"]
        last_received = last_output = now
        emit(row)

    subscription = node.create_subscription(JointState, TOPIC, receive,
                                            QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
    watchdog = WatchdogObserver()
    deadline = time.monotonic() + 90
    try:
        emit(dict(type="connected", topic=TOPIC, names=NAMES, boot_id=Path(
            "/proc/sys/kernel/random/boot_id").read_text().strip()))
        while rclpy.ok() and time.monotonic() < deadline:
            if select.select([sys.stdin], [], [], 0)[0]:
                command = sys.stdin.readline()
                if command == "mark\n":
                    now = time.monotonic_ns()
                    emit(dict(type="stop_signal", source="manual_marker", before_ns=now, after_ns=now,
                              state="MARKER", reason="笔记本标记到达 Jetson"))
                elif not command or command == "finish\n":
                    emit(dict(type="end", reason="已结束记录"))
                    return
            rclpy.spin_once(node, timeout_sec=.01)
            watchdog.poll(time.monotonic_ns())
            if time.monotonic_ns() - last_received > 8_000_000_000:
                raise ValueError("8 秒内未收到双臂的有效反馈。请核对原遥操和从臂状态。")
        emit(dict(type="end", reason="达到 90 秒记录上限"))
    except BrokenPipeError:
        os._exit(0)
    except Exception as exc:
        emit(dict(type="error", reason=str(exc)))
    finally:
        watchdog.sock.close()
        node.destroy_subscription(subscription)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
