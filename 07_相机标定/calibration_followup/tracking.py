"""Task 3/4 target capture and annotated rosbag recording. ROS input only."""
import argparse
from contextlib import contextmanager
from datetime import datetime, timezone
import fcntl
import json
import math
from pathlib import Path
import signal
import subprocess
import sys
import threading
import time
from uuid import uuid4

from capture.ros_reader import NAMES, feedback, timing
from capture.ui_io import WEB, ask, notify

ROOT = Path(__file__).resolve().parent
TARGETS_FILE = "task3_targets.json"
STALE_NS = 100_000_000
HOLD_SECONDS = 3
GROUPS = ["采摘区（检查位或预抓取位）"] * 5 + ["向前伸"] * 3 + ["收回"] * 2
POSES = [
    (prefix + f"{index:02d}", side, group)
    for side, prefix in (("left", "L"), ("right", "R"))
    for index, group in enumerate(GROUPS, 1)
]


@contextmanager
def session_lock(session):
    session.mkdir(parents=True, exist_ok=True)
    with (session / ".tracking.lock").open("a", encoding="utf-8") as handle:
        try:
            fcntl.flock(handle, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError as exc:
            raise RuntimeError("该会话已有一个跟踪试验正在运行") from exc
        yield


def write_json(path, data):
    temporary = path.with_suffix(".tmp")
    temporary.write_text(
        json.dumps(data, indent=2, ensure_ascii=False, allow_nan=False) + "\n", encoding="utf-8"
    )
    temporary.replace(path)


@contextmanager
def subscribe_feedback(topic):
    import rclpy
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from sensor_msgs.msg import JointState

    latest, previous = {}, {}
    lock = threading.Lock()

    def receive(message):
        rows = list(feedback(message, timing(message), previous))
        with lock:
            latest.update((row["side"], row) for row in rows)

    def snapshot(side):
        with lock:
            row = latest.get(side)
        if row and 0 <= time.monotonic_ns() - row["host_monotonic_ns"] <= STALE_NS:
            return row
        return None

    rclpy.init(args=[])
    node = rclpy.create_node("calib_followup_tracking_" + uuid4().hex[:8],
                            enable_rosout=False, start_parameter_services=False)
    qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
    node.create_subscription(JointState, topic, receive, qos)
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    worker = threading.Thread(target=executor.spin, daemon=True)
    worker.start()
    try:
        yield snapshot, node.count_publishers
    finally:
        executor.shutdown()
        worker.join()
        node.destroy_node()
        rclpy.try_shutdown()


def wait_live(snapshot):
    deadline = time.monotonic() + 8
    while time.monotonic() < deadline:
        unavailable = [side for side in NAMES if snapshot(side) is None]
        if not unavailable:
            return
        time.sleep(0.1)
    raise RuntimeError("没有收到这些手臂的新鲜反馈 " + "、".join(unavailable))


def read_targets(path):
    if not path.exists():
        return {}
    payload = json.loads(path.read_text(encoding="utf-8"))
    expected = {label: side for label, side, _ in POSES}
    if payload["joint_names"] != NAMES:
        raise ValueError("目标列表的关节顺序与本程序不一致")
    for label, target in payload["targets"].items():
        positions = target["arm_position_rad"]
        if (target["side"] != expected.get(label) or len(positions) != 7
                or not all(map(math.isfinite, positions))):
            raise ValueError(f"{label} 目标配置无效")
    return payload["targets"]


def teach_targets(path, snapshot):
    targets = read_targets(path)
    if len(targets) == len(POSES):
        print(f"两臂的 20 个目标已齐全 {path}")
        return
    for label, side, group in POSES:
        if label in targets:
            continue
        while True:
            command = ask(f"{label}  {group}。用现有遥操摆好并停稳，回车保存目标，q 退出。",
                          "save_target", label=label, side=side, group=group)
            if command.strip().lower() == "q":
                return
            if command.strip():
                continue
            row = snapshot(side)
            if row is None:
                print("没有新鲜的实测反馈，请核对从臂状态后重试")
                continue
            targets[label] = {
                "side": side, "group": group, "arm_position_rad": row["position"][:7],
                "gripper_position_m": row["position"][7], "saved_feedback": row,
            }
            write_json(path, {"schema_version": 1, "joint_names": NAMES, "targets": targets})
            print(f"已保存 {label}  " + format_angle(row["position"][:7]))
            notify("saved", label=label, group="task3_targets")
            break


def format_angle(positions):
    return " / ".join(f"{math.degrees(angle):.2f}°" for angle in positions)


def event(file, label, direction, kind, **details):
    row = {
        "target_id": label, "approach": direction, "event": kind,
        "host_realtime_ns": time.time_ns(), "host_monotonic_ns": time.monotonic_ns(),
        **details,
    }
    file.write(json.dumps(row, ensure_ascii=False, allow_nan=False) + "\n")
    file.flush()


def run_trials(events, selected, snapshot, bag):
    for label, target in selected.items():
        side = target["side"]
        print(f"\n{label}  {side}  目标角 J1–J7  {format_angle(target['arm_position_rad'])}")
        for direction, operation in (("minus", "目标 − 3°"), ("plus", "目标 + 3°")):
            if bag.poll() is not None:
                raise RuntimeError("rosbag 记录进程提前退出，请查看 rosbag.log")
            angles = [round(math.degrees(value), 2) for value in target["arm_position_rad"]]
            note = ask(f"准备从「{operation}」接近目标。回车标记开始，可填限位例外备注，q 退出，s 跳过。",
                       "approach", label=label, direction=direction, angles=angles)
            if note.strip().lower() == "q":
                return
            if note.strip().lower() == "s":
                why = ask("写下跳过理由，再回车。", "skip_reason", label=label, direction=direction)
                event(events, label, direction, "skipped", note=why)
                continue
            event(events, label, direction, "approach_start", note=note)
            step = ask("用现场 jog 到偏置位，再缓慢回到目标。目标指令已下达后回车，q 中止。",
                       "hold", label=label, direction=direction, angles=angles)
            if step.strip().lower() == "q":
                event(events, label, direction, "aborted")
                return
            event(events, label, direction, "hold_start", note=step)
            print(f"保持目标 {HOLD_SECONDS} 秒……", flush=True)
            notify("countdown", seconds=HOLD_SECONDS)
            time.sleep(HOLD_SECONDS)
            if bag.poll() is not None:
                raise RuntimeError("rosbag 记录进程提前退出，请查看 rosbag.log")
            row = snapshot(side)
            if row is None:
                event(events, label, direction, "hold_failed", reason="stale_feedback")
                raise RuntimeError(f"{label} 保持结束时实测反馈已丢失")
            event(events, label, direction, "hold_end", final_feedback=row)
            print("已记录这一方向。")
            notify("saved", label=label, group="task3_trial")


def close_rosbag(process):
    if process.poll() is None:
        process.send_signal(signal.SIGINT)
    try:
        return process.wait(timeout=15)
    except subprocess.TimeoutExpired:
        process.terminate()
    try:
        return process.wait(timeout=5)
    except subprocess.TimeoutExpired:
        process.kill()
        return process.wait()


def topic_counts(metadata, yaml_module):
    if not metadata.is_file():
        return {}
    document = yaml_module.safe_load(metadata.read_text(encoding="utf-8"))
    bag = document["rosbag2_bagfile_information"]
    return {entry["topic_metadata"]["name"]: entry["message_count"]
            for entry in bag["topics_with_message_count"]}


def save_tracking(session, phase, load, selected, topics, snapshot, interface_note):
    import yaml

    root = session / f"task3_{phase}"
    folder = root / (datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%SZ") + "_" + uuid4().hex[:6])
    folder.mkdir(parents=True)
    print(f"本次记录在 {folder}")
    write_json(folder / "targets.json", {"joint_names": NAMES, "targets": selected})
    write_json(folder / "run.json", {
        "phase": phase, "load": load, "topics": topics, "hold_seconds": HOLD_SECONDS,
        "operator_interface": interface_note,
    })
    interruption = None
    with (folder / "rosbag.log").open("w", encoding="utf-8") as log, \
            (folder / "events.jsonl").open("w", encoding="utf-8") as events:
        process = subprocess.Popen(
            ["ros2", "bag", "record", "-o", str(folder / "bag"), *topics.values()],
            stdin=subprocess.DEVNULL, stdout=log, stderr=subprocess.STDOUT,
            start_new_session=True,
        )
        try:
            time.sleep(1)
            if process.poll() is not None:
                raise RuntimeError("rosbag 启动失败，请查看 rosbag.log")
            run_trials(events, selected, snapshot, process)
        except (KeyboardInterrupt, EOFError, RuntimeError, OSError) as exc:
            interruption = exc
        finally:
            status = close_rosbag(process)
    markers = [json.loads(line)["event"] for line in
               (folder / "events.jsonl").read_text(encoding="utf-8").splitlines()]
    completed, skipped = markers.count("hold_end"), markers.count("skipped")
    counts = topic_counts(folder / "bag" / "metadata.yaml", yaml)
    observed_sides = {target["side"] for target in selected.values()}
    required = [topics["feedback"]] + [topics[side + "_command"] for side in observed_sides]
    missing = [name for name in required if counts.get(name, 0) <= 0]
    write_json(folder / "summary.json", {
        "completed_trials": completed, "skipped_trials": skipped,
        "expected_trials": 2 * len(selected), "rosbag_exit_code": status,
        "bag_message_counts": counts, "missing_required_topics": missing,
        "interruption": None if interruption is None else type(interruption).__name__,
        "complete": completed == 2 * len(selected) and not missing and status == 0 and interruption is None,
    })
    if interruption is not None:
        raise interruption
    if missing:
        raise RuntimeError("bag 缺少以下话题的数据 " + "、".join(missing) + f"。输出在 {folder}")
    if status != 0:
        raise RuntimeError(f"rosbag 退出码为 {status}，请核对 {folder / 'rosbag.log'}")
    print(f"已记录 {completed} 次，跳过 {skipped} 次，计划 {2 * len(selected)} 次。")


def main():
    parser = argparse.ArgumentParser(description="OpenArm 从臂静态跟踪试验记录（ROS 只读）")
    parser.add_argument("mode", choices=("check", "targets", "before", "after"))
    parser.add_argument("--session", type=Path, help="calib_02 的输出路径")
    parser.add_argument("--config", type=Path, default=ROOT / "capture" / "config.json")
    parser.add_argument("--load", choices=("empty", "mushroom"), default="empty")
    parser.add_argument("--target", nargs="+", choices=[label for label, _, _ in POSES],
                        help="选做的子集，例如仅重采几组或夹菌棒时选三组右臂")
    args = parser.parse_args()
    if args.mode != "check" and (args.session is None or not (sys.stdin.isatty() or WEB)):
        parser.error("需要 --session 和交互终端，SSH 请用 ssh -t")
    topics = json.loads(args.config.read_text(encoding="utf-8"))["ros"]
    with subscribe_feedback(topics["feedback"]) as (snapshot, publishers):
        wait_live(snapshot)
        for topic in topics.values():
            print(f"{topic}  发布者数 {publishers(topic)}")
        if args.mode == "check":
            print("双臂实测反馈就绪。固定目标 jog 需要现场单独确认。")
            return
        with session_lock(args.session):
            path = args.session / TARGETS_FILE
            if args.mode == "targets":
                teach_targets(path, snapshot)
                return
            targets = read_targets(path)
            chosen = set(args.target or [label for label, _, _ in POSES])
            missing = sorted(chosen.difference(targets))
            if missing:
                raise RuntimeError("请先保存目标姿态 " + "、".join(missing))
            selected = {label: targets[label] for label, _, _ in POSES if label in chosen}
            interface = ask("填写本次使用的固定目标控制入口或版本。回车开始录包，q 退出。",
                            "interface").strip()
            if interface.lower() == "q":
                return
            save_tracking(args.session, args.mode, args.load, selected, topics, snapshot, interface)


if __name__ == "__main__":
    try:
        main()
    except (KeyboardInterrupt, EOFError):
        sys.exit(130)
    except (OSError, RuntimeError, ValueError, KeyError, ImportError) as exc:
        sys.exit(f"标定补测记录失败：{exc}")
