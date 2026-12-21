#!/usr/bin/env python3
"""Lightweight 30 Hz OpenArm state/action staging recorder.

RGB-D bytes are written by the independent camera owner after the recording
manager publishes its active marker.  This process only subscribes to the
read-only follower bridge and records the exact vectors required by the
offline OpenArmDataset converter.  It deliberately avoids importing Torch or
LeRobot, which took 10-12 seconds on Jetson for every episode.
"""
from __future__ import annotations

import argparse
import json
import math
import os
import re
import select
import signal
import termios
import time
import tty
from pathlib import Path

import pyarrow as pa
import pyarrow.parquet as pq
from websockets.frames import Frame, Opcode
from websockets.sync.client import ClientConnection, connect
from episode_sync import publish
from trace_event import emit


GRIPPER_OPEN_M = 0.044
stop_requested = False


def request_stop(*_args: object) -> None:
    global stop_requested
    stop_requested = True


def normalized_state(data: dict) -> list[float]:
    left = list(data["left_arm"]["position"][:8])
    right = list(data["right_arm"]["position"][:8])
    if len(left) != 8 or len(right) != 8:
        raise ValueError("follower state must contain left[8] + right[8]")
    left[7] = max(0.0, min(1.0, float(left[7]) / GRIPPER_OPEN_M))
    right[7] = max(0.0, min(1.0, float(right[7]) / GRIPPER_OPEN_M))
    return [float(v) for v in (*left, *right)]


def applied_action(data: dict) -> list[float]:
    action = data.get("teleop_action", {})
    if action.get("valid") is not True:
        raise ValueError("teleoperation action is not valid")
    left, right = list(action.get("left", [])), list(action.get("right", []))
    if len(left) != 8 or len(right) != 8:
        raise ValueError("action must contain left[8] + right[8]")
    return [float(v) for v in (*left, *right)]


def checked_state(data):
    if not all(math.isfinite(float(value)) for side in ("left_arm", "right_arm")
               for value in data[side]["position"][:8]):
        raise ValueError("state contains non-finite values")
    return normalized_state(data)


def fresh(values, opened_ns, wall):
    return all(opened_ns <= t <= wall and wall-t <= 250_000_000 for t in values)


def validated_sample(data: dict):
    state, action = checked_state(data), applied_action(data)
    if not all(map(math.isfinite, action)):
        raise ValueError("action contains non-finite values")
    received = float(data.get("teleop_action", {}).get("recv_time", 0))
    if not 0 <= time.time() - received <= .25:
        raise ValueError("applied action is stale")
    return state, action


class TracedConnection(ClientConnection):
    """Timestamp the bridge's complete message in the WebSocket reader thread."""
    def process_event(self, event):
        if isinstance(event, Frame):
            if event.opcode == Opcode.TEXT:
                # The bridge serializes the envelope before data. Inspect only the prefix.
                header = bytes(event.data[:256]).split(b'"data"', 1)[0]
                number = re.search(rb'"seq"\s*:\s*(\d+)', header)
                self._incoming_seq = (int(number.group(1)) if number and
                                      re.search(rb'"type"\s*:\s*"state"', header) else None)
            if event.fin and event.opcode in (Opcode.TEXT, Opcode.CONT):
                seq = getattr(self, "_incoming_seq", None)
                if seq is not None:
                    emit("received", seq, self.socket.getsockname()[1])
                self._incoming_seq = None
        super().process_event(event)


def advance_deadline(scheduled, actual, period):
    missed = max(0, math.floor((actual - scheduled) / period))
    return scheduled + (missed + 1) * period, missed


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--root", type=Path, required=True)
    parser.add_argument("--task", required=True)
    parser.add_argument("--ws-url", default="ws://127.0.0.1:9000")
    parser.add_argument("--fps", type=float, default=30.0)
    args = parser.parse_args()
    if not math.isfinite(args.fps) or args.fps <= 0:
        raise SystemExit("fps must be positive and finite")
    if args.root.exists():
        raise SystemExit(f"refusing to overwrite existing root: {args.root}")

    signal.signal(signal.SIGINT, request_stop)
    signal.signal(signal.SIGTERM, request_stop)
    # The manager sends a single `q` byte through a PTY. Canonical terminal
    # mode buffers it until Enter, which would force the 12 s shutdown
    # watchdog to intervene. Match LeRobot's keyboard listener and consume
    # control characters immediately.
    if os.isatty(0):
        tty.setcbreak(0, termios.TCSANOW)
    period = 1.0 / args.fps
    rows: list[dict] = []
    started_unix_ns: int | None = None
    invalid_intervals = []
    invalid = None

    failure = None
    try:
        opened_ns = time.time_ns()
        args.root.mkdir(parents=True, exist_ok=False)
        (args.root / "data" / "chunk-000").mkdir(parents=True)
        (args.root / "meta").mkdir()
        next_sample = time.monotonic()
        next_progress = 0
        preparing = True
        side = 0 if args.task.startswith("LEFT_") else 1
        previous = 0
        with connect(args.ws_url, open_timeout=5, close_timeout=2, user_agent_header="OpenArm-Staging-Recorder", create_connection=TracedConnection) as ws:
            port = ws.socket.getsockname()[1]
            while not stop_requested:
                if select.select([0], [], [], 0)[0] and b"q" in os.read(0, 64).lower():
                    break
                try:
                    raw = ws.recv(timeout=.05)
                    received_mono = time.monotonic_ns()
                    message = json.loads(raw)
                except TimeoutError:
                    continue
                if message.get("type") != "state":
                    continue
                data = message["data"]
                now = time.monotonic()
                wall = time.time_ns()
                seq = message.get("seq", -1)
                emit("consumed", seq, port, at=received_mono)
                arms = [data[k] for k in ("left_arm", "right_arm")]
                stamps = [arm.get("joint_stamp_ns", []) for arm in arms]
                action_info = data.get("teleop_action", {})
                received = [round(action_info.get("side_recv_time", {}).get(s, 0)*1e9)
                            for s in ("left", "right")]
                action_stamps = [action_info.get("side_stamp_ns", {}).get(s, 0)
                                 for s in ("left", "right")]
                state_ok = all(len(v) == 8 and fresh(v, opened_ns, wall) for v in stamps)
                action_ok = fresh(received, opened_ns, wall) and fresh(action_stamps, opened_ns, wall)
                try:
                    state = checked_state(data)
                except (KeyError, TypeError, ValueError):
                    state_ok = False
                try:
                    action = applied_action(data)
                    action_ok = action_ok and all(map(math.isfinite, action))
                except (KeyError, TypeError, ValueError):
                    action_ok = False
                reasons = []
                if not state_ok:
                    reasons.append("关节状态无效或过期")
                if not action_ok:
                    reasons.append("遥操指令无效或过期")
                if rows and reasons:
                    if invalid is None:
                        invalid = {"start_ns": wall, "end_ns": wall, "messages": 0, "reasons": []}
                        invalid_intervals.append(invalid)
                    invalid["end_ns"] = wall
                    invalid["messages"] += 1
                    invalid["reasons"] = sorted(set(invalid["reasons"] + reasons))
                else:
                    invalid = None
                if preparing and now >= next_progress:
                    preparing = not (args.root / "capture-ready.json").exists()
                    publish(args.root / "joint-progress.json",
                            {"关节状态": min(map(min, stamps)) if state_ok else 0,
                             "遥操指令": min(received) if action_ok else 0})
                    next_progress = now + .08
                if not (state_ok and action_ok):
                    emit("reject", seq, int(state_ok), int(action_ok))
                    continue
                stamp = max(stamps[side])
                if now < next_sample or stamp <= previous:
                    emit("skip", seq, round(next_sample*1e9), int(now < next_sample), int(stamp <= previous))
                    continue
                if started_unix_ns is None:
                    started_unix_ns = stamp
                index = len(rows)
                rows.append({"timestamp": (stamp-started_unix_ns)/1e9, "joint_unix_ns": stamp,
                             "joint_stamp_ns": stamps[0]+stamps[1], "action_stamp_ns": action_stamps,
                             "action_recv_ns": received, "observation.state": state, "action": action,
                             "episode_index": 0, "frame_index": index, "index": index, "task_index": 0})
                following, missed = advance_deadline(next_sample, now, period)
                emit("sample", seq, index, stamp, round(next_sample*1e9),
                     missed, port, *action_stamps, *received,
                     at=round(now*1e9))
                previous = stamp
                next_sample = following

    except Exception as exc:
        failure = f"{type(exc).__name__}: {exc}"
        print(f"Recording stopped: {failure}", flush=True)
    if not rows:
        return 2
    vector = pa.list_(pa.float32(), 16)
    table = pa.Table.from_arrays(
        [
            pa.array([r["timestamp"] for r in rows], type=pa.float64()),
            pa.array([r["observation.state"] for r in rows], type=vector),
            pa.array([r["action"] for r in rows], type=vector),
            pa.array([r["episode_index"] for r in rows], type=pa.int64()),
            pa.array([r["frame_index"] for r in rows], type=pa.int64()),
            pa.array([r["index"] for r in rows], type=pa.int64()),
            pa.array([r["task_index"] for r in rows], type=pa.int64()),
        ],
        names=["timestamp", "observation.state", "action", "episode_index", "frame_index", "index", "task_index"],
    )
    for name, dtype in (("joint_unix_ns", pa.int64()), ("joint_stamp_ns", pa.list_(pa.int64(), 16)),
                        ("action_stamp_ns", pa.list_(pa.int64(), 2)), ("action_recv_ns", pa.list_(pa.int64(), 2))):
        table = table.append_column(name, pa.array([r[name] for r in rows], type=dtype))
    pq.write_table(table, args.root / "data" / "chunk-000" / "file-000.parquet", compression="zstd")
    info = {
        "format": "openarm_rgbd_staging_v1",
        "fps": args.fps,
        "pairing_version": 1,
        "joint_time_side": ("left", "right")[side],
        "task": args.task,
        "total_frames": len(rows),
        "recording_error": failure,
        "invalid_intervals": invalid_intervals,
        "started_unix_ns": started_unix_ns,
        "duration_s": float(rows[-1]["timestamp"]),
        "vector_order": "left_joint1..7,left_gripper,right_joint1..7,right_gripper",
        "conversion": "convert_recording_to_openarm_dataset.py then official openarm-dataset-convert",
    }
    (args.root / "meta" / "info.json").write_text(json.dumps(info, ensure_ascii=False, indent=2) + "\n")
    print(json.dumps(info, ensure_ascii=False), flush=True)
    return 3 if failure else 0


if __name__ == "__main__":
    raise SystemExit(main())
