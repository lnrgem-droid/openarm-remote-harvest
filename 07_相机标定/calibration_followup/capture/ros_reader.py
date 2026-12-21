"""Read both arms locally with ROS 2 Humble's system Python."""
import json
import math
import sys
import time
import uuid
from pathlib import Path

NAMES = {
    side: [f"openarm_{side}_joint{i}" for i in range(1, 8)]
    + [f"openarm_{side}_finger_joint1"]
    for side in ("left", "right")
}


def emit(row):
    print(json.dumps(row, allow_nan=False), flush=True)


def timing(msg):
    return {
        "host_monotonic_ns": time.monotonic_ns(),
        "host_realtime_ns": time.time_ns(),
        "ros_stamp_ns": msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec,
        "frame_id": msg.header.frame_id,
    }


def feedback(msg, stamp, previous):
    index = {name: i for i, name in enumerate(msg.name)}
    if len(index) != len(msg.name) or len(msg.position) != len(index):
        return
    drive = None
    if stamp["frame_id"].startswith("act-v2/"):
        try:
            drive = [int(field) for field in stamp["frame_id"].split("/")[1:]]
        except ValueError:
            return
        if len(drive) != 6:
            return

    for offset, (side, names) in enumerate(NAMES.items()):
        if not all(name in index for name in names):
            continue
        order = [index[name] for name in names]
        pos = [msg.position[i] for i in order]
        if not all(map(math.isfinite, pos)):
            continue
        row = dict(stamp, type="feedback", side=side, position=pos)
        for field in ("velocity", "effort"):
            values = getattr(msg, field)
            vector = [values[i] for i in order] if len(values) == len(index) else []
            row[field] = vector if vector and all(map(math.isfinite, vector)) else None
        if drive is not None:
            sample, mode, epoch = drive[offset::2]
            age = stamp["host_monotonic_ns"] - sample
            if sample <= 0 or epoch <= 0 or not 0 <= age <= 100_000_000:
                continue
            row.update(drive_sample_ns=sample, drive_mode=mode, drive_epoch=epoch)
            source = (epoch, sample)
        else:
            source = (None, stamp["ros_stamp_ns"])
        old = previous.get(side)
        if source[1] and old and old[0] == source[0] and source[1] <= old[1]:
            continue
        previous[side] = source
        yield row


def main():
    import rclpy
    from rclpy.executors import ExternalShutdownException
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from sensor_msgs.msg import JointState

    topics = json.loads(Path(sys.argv[1]).read_text())["ros"]
    rclpy.init(args=[])
    node = rclpy.create_node(
        "openarm_calib_reader_" + uuid.uuid4().hex[:8],
        enable_rosout=False,
        start_parameter_services=False,
    )
    qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
    previous = {}

    def receive(msg):
        for row in feedback(msg, timing(msg), previous):
            emit(row)

    def receive_command(msg, side):
        stamp = timing(msg)
        if msg.position and all(map(math.isfinite, msg.position)):
            emit(dict(stamp, type="command", side=side,
                      names=list(msg.name), position=list(msg.position)))

    try:
        node.create_subscription(JointState, topics["feedback"], receive, qos)
        node.create_subscription(JointState, topics["left_command"],
                                 lambda msg: receive_command(msg, "left"), qos)
        node.create_subscription(JointState, topics["right_command"],
                                 lambda msg: receive_command(msg, "right"), qos)
        rclpy.spin(node)
    except ExternalShutdownException:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
