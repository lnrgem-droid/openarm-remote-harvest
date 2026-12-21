"""Validate completed samples before resuming or counting them."""
import json
from functools import lru_cache
import cv2
import numpy as np

if __package__:
    from .camera import WIDTH, HEIGHT, FPS
    from .followup_poses import MODES, followup_plan
else:
    from camera import WIDTH, HEIGHT, FPS
    from followup_poses import MODES, followup_plan

ROLES = ("chest", "left_wrist", "right_wrist")
MAX_RGBD_DELTA_US = 1_000_000 // FPS
GROUPS = {group: dict(entries) for group, entries in map(followup_plan, MODES)}


def valid_device_pair(header):
    rgb = header.get("rgb_device_timestamp_us")
    depth = header.get("depth_device_timestamp_us")
    return (type(rgb) is int and type(depth) is int and min(rgb, depth) > 0
            and abs(rgb - depth) <= MAX_RGBD_DELTA_US)


def _validate(path, sample, intrinsics):
    if not path.is_dir():
        return False
    try:
        if sample["pose_id"] != path.name or sample["task"] != "CALIB":
            return False
        run_id = sample["run_id"]
        if not isinstance(run_id, str) or len(run_id) != 12 or any(c not in "0123456789abcdef" for c in run_id):
            return False
        if intrinsics["run_id"] != run_id or not all(role in intrinsics["cameras"] for role in ROLES):
            return False
        group = path.parent.name
        if group in GROUPS:
            spec = GROUPS[group].get(path.name)
            if not spec or any(sample.get(key) != value for key, value in spec.items() if key != "instruction"):
                return False
            if group in ("task2_before", "task2_after"):
                boot = sample.get("jetson_boot_id")
                if not boot or boot != intrinsics.get("jetson_boot_id"):
                    return False
            for role in spec.get("board_cameras", []):
                detection = sample["cameras"][role]["charuco"]
                if not detection["usable"] or len(set(detection["corner_ids"])) < 6:
                    return False
        for role in ROLES:
            record = sample["cameras"][role]
            if not valid_device_pair(record):
                return False
            for key, suffix, shape, dtype in (
                ("rgb", "rgb", (HEIGHT, WIDTH, 3), np.uint8),
                ("depth", "depth_mm", (HEIGHT, WIDTH), np.uint16),
            ):
                filename = f"{role}_{suffix}.png"
                if record[key] != filename or not (path / filename).is_file():
                    return False
                image = cv2.imread(str(path / filename), cv2.IMREAD_UNCHANGED)
                if image is None or image.shape != shape or image.dtype != dtype:
                    return False
                if key == "depth" and not image.any():
                    return False
            for side in ("left", "right"):
                index = record["joint_match"][side]["feedback_index"]
                window = sample["joint_feedback_window"][side]
                if type(index) is not int or not 0 <= index < len(window):
                    return False
                pos = np.asarray(window[index]["position"], dtype=float)
                if pos.shape != (8,) or not np.isfinite(pos).all():
                    return False
        return True
    except (FileNotFoundError, ValueError, TypeError, KeyError, AttributeError, cv2.error):
        return False



def signature(path):
    st = path.stat()
    return st.st_ino, st.st_size, st.st_mtime_ns, st.st_ctime_ns


@lru_cache(maxsize=256)
def read_metadata(path, version):
    return json.loads(path.read_text(encoding="utf-8"))


@lru_cache(maxsize=256)
def checked(path, meta, intrinsic_path, intrinsic, images):
    return _validate(path, read_metadata(path / "sample.json", meta),
                     read_metadata(intrinsic_path, intrinsic))


def sample_complete(path):
    try:
        meta = signature(path / "sample.json")
        run_id = read_metadata(path / "sample.json", meta)["run_id"]
        if not isinstance(run_id, str) or len(run_id) != 12 or any(c not in "0123456789abcdef" for c in run_id):
            return False
        intr = path.parent.parent / "intrinsics" / f"{run_id}.json"
        images = tuple(signature(path / f"{role}_{suffix}.png")
                       for role in ROLES for suffix in ("rgb", "depth_mm"))
        return checked(path, meta, intr, signature(intr), images)
    except (OSError, ValueError, KeyError, TypeError):
        return False


def sample_boot(path):
    if sample_complete(path):
        meta = path / "sample.json"
        return read_metadata(meta, signature(meta)).get("jetson_boot_id")
    return None
