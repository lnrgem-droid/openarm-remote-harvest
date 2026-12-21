#!/usr/bin/env python3
"""Convert one Jetson RGB-D recording into the official OpenArmDataset v0.4.

The source recording is intentionally left untouched.  The official OpenArm
format stores RGB camera frames as timestamped JPEG files; its current schema
does not define a depth-camera feature.  Depth therefore remains lossless in
the source recording and is referenced by ``depth_sidecar_manifest.json``.

Run the official second step after this conversion:

  openarm-dataset-validate <openarm_dataset_dir>
  openarm-dataset-convert <openarm_dataset_dir> <lerobot_v3_dir> \
    --format lerobot_v3.0 --fps 30 --state qpos
"""
from __future__ import annotations

import argparse
import json
import tempfile
import warnings
from bisect import bisect_left
from pathlib import Path

import cv2
import numpy as np
import pandas as pd
import pyarrow.parquet as pq
import yaml
from episode_sync import PAIR_FILE, ROLES as SYNC_ROLES, analyze, load_indexes, read


ROLES = ("left_wrist", "right_wrist", "chest")
CAMERA_NAMES = {"left_wrist": "wrist_left", "right_wrist": "wrist_right", "chest": "chest"}
JOINTS = [f"joint{i}" for i in range(1, 8)] + ["gripper"]


def recording_time_origin(source: Path, camera_times: dict[str, list[int]]) -> tuple[int, str]:
    """Use the clock anchor that belongs to the recorded robot timestamps."""
    info_path = source / "meta" / "info.json"
    info = json.loads(info_path.read_text(encoding="utf-8")) if info_path.exists() else {}
    if "started_unix_ns" in info:
        origin = info["started_unix_ns"]
        if type(origin) is not int or origin <= 0:
            raise ValueError("meta/info.json started_unix_ns must be a positive integer")
        return origin, "meta/info.json:started_unix_ns"
    if info.get("format") == "openarm_rgbd_staging_v1":
        raise ValueError("staging recording is missing meta/info.json started_unix_ns")
    # Older LeRobot recordings have no absolute robot clock anchor. Keep the
    # historical approximation explicit; never silently replace a broken anchor.
    warnings.warn("Legacy recording has no robot time origin; using first camera "
                  "timestamp as an approximation.", RuntimeWarning, stacklevel=2)
    return min(values[0] for values in camera_times.values()), "first_aligned_camera_host_realtime_ns"


def read_camera_index(source: Path, role: str) -> list[dict]:
    entries: list[dict] = []
    with (source / "depth_raw" / f"{role}.jsonl").open(encoding="utf-8") as stream:
        for line in stream:
            item = json.loads(line)
            if item.get("role") != role or not item.get("aligned_depth_to_rgb"):
                continue
            entries.append(item)
    if not entries:
        raise ValueError(f"{role}: no aligned RGB-D frames in sidecar")
    return entries


def nearest(entries: list[dict], timestamps_ns: list[int], target_ns: int) -> dict:
    index = bisect_left(timestamps_ns, target_ns)
    candidates = entries[max(0, index - 1): index + 1]
    return min(candidates, key=lambda item: abs(int(item["host_realtime_ns"]) - target_ns))


def read_rgb(source: Path, role: str, item: dict) -> np.ndarray:
    height, width = int(item["height"]), int(item["width"])
    offset, nbytes = int(item["rgb_offset_bytes"]), int(item["rgb_nbytes"])
    with (source / "rgb_raw" / f"{role}.rgb24").open("rb") as stream:
        stream.seek(offset)
        raw = stream.read(nbytes)
    expected = height * width * 3
    if len(raw) != expected:
        raise ValueError(f"{role}: RGB frame has {len(raw)} bytes, expected {expected}")
    return np.frombuffer(raw, dtype=np.uint8).reshape(height, width, 3)


def recording_camera_roles(source: Path, *, left_only: bool = False) -> tuple[str, ...]:
    config = source / "capture-config.json"
    if config.exists():
        roles = json.loads(config.read_text(encoding="utf-8"))["camera_roles"]
        if (not isinstance(roles, list) or not roles or any(not isinstance(r, str) for r in roles)
                or len(set(roles)) != len(roles) or not set(roles).issubset(ROLES)):
            raise ValueError("invalid recording camera_roles")
        return tuple(roles)
    # Legacy recordings retain their original required camera contract.
    return ("left_wrist", "chest") if left_only else ROLES


def metadata(task: str, camera_fps: float, success: bool, *, camera_roles: tuple[str, ...] = ROLES) -> dict:
    return {
        "version": "0.4.0",
        "operator": "openarm remote teleoperation",
        "operation_type": "teleop",
        "location": "Jetson follower workstation",
        "tasks": [{"prompt": task, "description": "Bimanual mushroom-harvesting teleoperation."}],
        "episodes": [{"id": "0", "task_index": 0, "success": success}],
        "equipment": {
            "id": "OpenArmRemoteHarvest",
            "version": "1.0",
            "embodiments": {"arms": {"id": "OpenArm", "version": "2.0"}},
            "perceptions": {"cameras": {name: {} for name in (CAMERA_NAMES[role] for role in camera_roles)}},
        },
        "frequencies": {
            "obs": {"arms": {"right": 30.0, "left": 30.0}},
            "action": {"arms": {"right": 30.0, "left": 30.0}},
            "cameras": {name: camera_fps for name in (CAMERA_NAMES[role] for role in camera_roles)},
        },
    }


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source", type=Path, help="one /home/nvidia/datasets/openarm_rgbd_* directory")
    parser.add_argument("output", type=Path, help="new empty OpenArmDataset v0.4 directory")
    parser.add_argument("--task", default=None)
    parser.add_argument("--success", action="store_true", help="mark this episode successful (default: false)")
    parser.add_argument("--max-camera-skew-ms", type=float, default=100.0,
                        help="reject a robot/RGB nearest-frame match beyond this limit")
    parser.add_argument("--camera-time-offset-ms", type=float, default=0.0,
                        help="manual correction if visual validation finds a constant RGB/robot offset")
    parser.add_argument("--with-depth", action="store_true",
                        help="export the paired lossless uint16 millimeter images in aligned_depth/")
    args = parser.parse_args()

    source, output = args.source.resolve(), args.output.resolve()
    roles = recording_camera_roles(source)
    if not (source / "data" / "chunk-000" / "file-000.parquet").is_file():
        raise SystemExit(f"not a supported Jetson recording: {source}")
    if output.exists():
        raise SystemExit(f"refusing to overwrite existing output: {output}")

    table = pq.read_table(source / "data" / "chunk-000" / "file-000.parquet")
    rows = table.select(["timestamp", "observation.state", "action"]).to_pylist()
    if not rows:
        raise SystemExit("recording has no robot rows")
    for row in rows:
        if len(row["observation.state"]) != 16 or len(row["action"]) != 16:
            raise SystemExit("expected 16-D left[8] + right[8] state/action vectors")

    info_file = source / "meta/info.json"
    info = read(info_file) if info_file.exists() else {}
    synced = info.get("format") == "openarm_rgbd_staging_v1" and set(roles) == set(SYNC_ROLES)
    args.task = args.task or info.get("task") or "bimanual mushroom harvesting teleoperation"
    if info.get("pairing_version") and not synced:
        raise SystemExit("本条缺少三路 RGB-D 采集配置")
    if synced:
        if args.camera_time_offset_ms != 0 or args.max_camera_skew_ms != 100:
            raise SystemExit("三路采集使用原始时间戳及固定 100 ms 配对结果")
        if (source / PAIR_FILE).exists():
            plan = read(source / PAIR_FILE)
            receipt = read(source / "rgbd-complete.json")
            if receipt.get("complete") is not True:
                raise SystemExit("RGB-D 写入未正常完成")
            indexes = load_indexes(source, roles, receipt)
        elif info.get("pairing_version"):
            raise SystemExit("本条尚无封口后的帧配对结果")
        else:
            plan, indexes = analyze(source, roles)
        quality = plan["quality"]
        if not quality["usable"]:
            raise SystemExit(quality["message"])
        pairs = plan["rows"]
        raw_ids = [p["raw_row"] for p in pairs]
        if raw_ids != list(range(quality["trim_head"], len(rows)-quality["trim_tail"])):
            raise ValueError("配对表的原始关节行范围不符")
        rows = [rows[i] for i in raw_ids]
        target_ns = [p["joint_unix_ns"] for p in pairs]
        origin_ns = info["started_unix_ns"]
        origin_source = "joint_unix_ns" if "joint_unix_ns" in table.column_names else "meta/info.json:started_unix_ns"
        expected = (table["joint_unix_ns"].to_pylist() if "joint_unix_ns" in table.column_names else
                    [origin_ns + round(t*1e9) for t in table["timestamp"].to_pylist()])
        if target_ns != [expected[i] for i in raw_ids]:
            raise ValueError("配对表与关节时间不符")
        selected = {r: [indexes[r][p["camera_index"][r]] for p in pairs] for r in roles}
        for role, entries in selected.items():
            if any(e["host_realtime_ns"] != row["camera_unix_ns"][role]
                   or e["frame_sequence"] != row["camera_sequence"][role] for e,row in zip(entries,pairs)):
                raise ValueError(f"{role} 索引与封口时的帧序号或时间戳不符")
        episode_file = source.parent / "episode.json"
        if episode_file.exists():
            saved_episode = read(episode_file)
            args.success = args.success or saved_episode.get("result") == "success"
        skew = {r: [abs(e["host_realtime_ns"]-t) for e,t in zip(entries, target_ns)]
                for r,entries in selected.items()}
        failures = {r: sum(v > 100_000_000 for v in values) for r,values in skew.items()}
        if any(failures.values()):
            raise ValueError("配对表与相机时间不符")
    else:
        if args.with_depth:
            raise SystemExit("--with-depth requires a three-camera staging recording")
        indexes = {role: read_camera_index(source, role) for role in roles}
        times = {role: [int(item["host_realtime_ns"]) for item in indexes[role]] for role in roles}
        origin_ns, origin_source = recording_time_origin(source, times)
        offset_ns = int(args.camera_time_offset_ms * 1_000_000)

        target_ns = [origin_ns + int(float(row["timestamp"]) * 1_000_000_000) + offset_ns for row in rows]
        selected: dict[str, list[dict]] = {role: [nearest(indexes[role], times[role], t) for t in target_ns] for role in roles}
        max_skew_ns = int(args.max_camera_skew_ms * 1_000_000)
        skew = {role: [abs(int(frame["host_realtime_ns"]) - target) for frame, target in zip(selected[role], target_ns)] for role in roles}
        failures = {role: sum(value > max_skew_ns for value in values) for role, values in skew.items()}
        if any(failures.values()):
            raise SystemExit(f"camera matching exceeds {args.max_camera_skew_ms} ms: {failures}")

    # Publish only after both modalities and metadata have been written.
    destination = output
    destination.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(prefix=".openarm-export-", dir=destination.parent) as temporary:
        output = Path(temporary) / "dataset"
        episode = output / "episodes" / "0"
        camera_dirs = {role: episode / "cameras" / CAMERA_NAMES[role] for role in roles}
        for path in [episode / "obs" / "arms" / "right", episode / "obs" / "arms" / "left",
                     episode / "action" / "arms" / "right", episode / "action" / "arms" / "left",
                     *camera_dirs.values()]:
            path.mkdir(parents=True, exist_ok=False)

        timestamps = pd.to_datetime(np.asarray(target_ns, dtype=np.int64), unit="ns")
        for kind, vector_key in (("obs", "observation.state"), ("action", "action")):
            vector = np.asarray([row[vector_key] for row in rows], dtype=np.float32)
            # The OpenArmBridge feature insertion order is LEFT_JOINTS followed by
            # RIGHT_JOINTS.  The official dataset stores each side in a named
            # directory, so split the staging vector using that actual contract.
            # Reversing these slices silently produces a structurally valid but
            # semantically unusable training dataset.
            for side, values in (("left", vector[:, :8]), ("right", vector[:, 8:])):
                frame = pd.DataFrame({"timestamp": timestamps, "qpos": list(values)})
                frame.to_parquet(episode / kind / "arms" / side / "state.parquet", index=False)

        for role in roles:
            if args.with_depth:
                (output / "aligned_depth" / CAMERA_NAMES[role]).mkdir(parents=True)
            for target, item in zip(target_ns, selected[role]):
                if args.with_depth:
                    with (source / "depth_raw" / f"{role}.u16le").open("rb") as depth:
                        depth.seek(item["offset_bytes"])
                        pixels = np.frombuffer(depth.read(item["nbytes"]), dtype="<u2").reshape(item["height"], item["width"])
                    path = output / "aligned_depth" / CAMERA_NAMES[role] / f"{target}.png"
                    if not cv2.imwrite(str(path), pixels):
                        raise OSError(f"深度帧写入失败 {path}")
                rgb = read_rgb(source, role, item)
                # OpenCV encodes BGR; raw Orbbec data is RGB.
                ok, encoded = cv2.imencode(".jpeg", cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR),
                                            [cv2.IMWRITE_JPEG_QUALITY, 95])
                if not ok:
                    raise RuntimeError(f"{role}: JPEG encoding failed")
                (camera_dirs[role] / f"{target}.jpeg").write_bytes(encoded.tobytes())

        with (output / "metadata.yaml").open("w", encoding="utf-8") as stream:
            yaml.safe_dump(metadata(args.task, 30.0, args.success, camera_roles=roles), stream, sort_keys=False, allow_unicode=True)
        manifest = {
            "schema_version": 1,
            "source_recording": str(source),
            "camera_roles": list(roles),
            "depth_storage": "source depth_raw/*.u16le with matching JSONL indexes; unmodified",
            "rgb_time_anchor": f"{origin_source} + LeRobot relative timestamp + camera_time_offset_ms",
            "robot_time_origin_ns": origin_ns,
            "robot_time_origin_source": origin_source,
            "time_origin_is_approximate": origin_source == "first_aligned_camera_host_realtime_ns",
            "camera_time_offset_ms": args.camera_time_offset_ms,
            "max_camera_skew_ms": args.max_camera_skew_ms,
            "frames": len(rows),
            "camera_match": {
                role: {"max_skew_ms": max(values) / 1e6, "mean_skew_ms": float(np.mean(values)) / 1e6,
                       "over_limit": failures[role]} for role, values in skew.items()
            },
            "note": "Official OpenArmDataset v0.4 carries RGB cameras only. Depth remains a lossless sidecar."
        }
        if synced:
            (output / PAIR_FILE).write_text(json.dumps(plan, ensure_ascii=False), encoding="utf-8")
            manifest.update(pairing=PAIR_FILE, rgb_time_anchor=origin_source,
                            depth_export="uint16 mm PNG" if args.with_depth else "source sidecar")
        (output / "depth_sidecar_manifest.json").write_text(json.dumps(manifest, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
        output.rename(destination)
    print(json.dumps({"openarm_dataset": str(destination), **manifest}, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
