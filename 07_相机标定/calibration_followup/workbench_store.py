"""Persist measurements and prepare a self-describing return package."""
from contextlib import contextmanager
from datetime import datetime, timezone
import fcntl
import json
from pathlib import Path
import re
from uuid import uuid4
from zipfile import ZIP_DEFLATED, ZipFile

from capture.sample_validation import GROUPS, sample_complete, sample_boot

FORMS = {
    "task0": ("node_name", "zero", "model", "gains", "effort"),
    "task1": ("board_mm", "left_g", "right_g", "camera_g", "mushroom_g", "open_mm",
              "closed_mm", "open_value", "closed_value", "material", "infill", "bolts", "notes"),
    "task3": ("interface", "confirmed"),
    "task4": ("params", "version", "applied", "accepted"),
    "task6": ("executor", "ready", "points"),
}
P1 = ("board", "left-front", "left-side", "left-top", "right-front", "right-side", "right-top",
      "left-open", "left-closed")
P6 = tuple(f"B{board}P{index}" for board in (1, 2) for index in range(1, 5))
ATTACHMENTS = {
    "task0": ("evidence",),
    "task1": (*P1, "left-wrist", "right-wrist"),
    "task4": ("before-config", "after-config", "advisor"),
    "task6": (*P6, "log"),
}
OUTPUT_GROUPS = {
    "session.json", "intrinsics", "task0_online", "task1_wrist", "task2_before", "task2_after",
    "task3_targets.json", "task3_before", "task3_after", "task5_tool", "daily", "workbench"
}
FRIENDLY = {
    "task0": "任务0_现场配置与证据", "task1": "任务1_测量称重与照片", "task3": "任务3_接口说明",
    "task4": "任务4_重力参数与配置", "task6": "任务6_板角验收",
}


def load(path, default):
    try:
        return json.loads(path.read_text(encoding="utf-8"))
    except FileNotFoundError:
        return default


def write(path, data):
    path.parent.mkdir(parents=True, exist_ok=True)
    tmp = path.with_suffix(".tmp")
    tmp.write_text(json.dumps(data, ensure_ascii=False, indent=2, allow_nan=False) + "\n", encoding="utf-8")
    tmp.replace(path)


def save_form(session, name, data):
    allowed = FORMS.get(name)
    if allowed is None or not isinstance(data, dict) or not set(data) <= set(allowed):
        raise ValueError("此表单包含未知字段")
    for key, value in data.items():
        if key == "points":
            if not isinstance(value, dict) or not set(value) <= set(P6):
                raise ValueError("板角编号无效")
            for point in value.values():
                if (not isinstance(point, dict) or not set(point) <= {"height_mm", "horizontal_mm", "note"}
                        or any(not isinstance(v, str) or len(v) > 1000 for v in point.values())):
                    raise ValueError("板角记录格式无效")
        elif key in ("confirmed", "applied", "accepted", "ready"):
            if not isinstance(value, bool):
                raise ValueError("此字段需要确认状态")
        elif not isinstance(value, str) or len(value) > 12000:
            raise ValueError("表单文本太长或格式无效")
    write(session / "workbench" / f"{name}.json", data)


def keep_attachment(session, name, slot, filename, source, length):
    if slot not in ATTACHMENTS.get(name, ()) or length <= 0:
        raise ValueError("附件位置无效或文件为空")
    safe_name = re.sub(r"[^\w. -]", "_", Path(filename.replace("\\", "/")).name)[:100].strip(". ")
    if not safe_name:
        raise ValueError("附件文件名为空")
    folder = session / "workbench" / "attachments" / name / slot
    folder.mkdir(parents=True, exist_ok=True)
    path = folder / safe_name
    if path.exists():
        path = folder / f"{uuid4().hex[:6]}_{safe_name}"
    temporary = folder / f".{uuid4().hex}.upload"
    try:
        with temporary.open("xb") as out:
            while length:
                data = source.read(min(length, 1024 * 1024))
                if not data:
                    raise ValueError("附件未上传完整")
                out.write(data)
                length -= len(data)
        temporary.replace(path)
    finally:
        temporary.unlink(missing_ok=True)
    return path.name


def capture_count(session, group):
    return sum(sample_complete(session / group / label) for label in GROUPS[group])


def tracked_count(session, phase):
    trials = set()
    for directory in (session / f"task3_{phase}").glob("*"):
        run = load(directory / "run.json", {})
        summary = load(directory / "summary.json", {})
        if (run.get("load") != "empty" or summary.get("rosbag_exit_code") != 0
                or summary.get("missing_required_topics") or not summary.get("bag_message_counts")):
            continue
        events = directory / "events.jsonl"
        if events.is_file():
            for line in events.read_text(encoding="utf-8").splitlines():
                data = json.loads(line)
                if data.get("event") == "hold_end":
                    trials.add((data["target_id"], data["approach"]))
    return len(trials)


def point_results(form):
    result = {}
    for label, point in form.get("points", {}).items():
        try:
            height = float(point["height_mm"])
            horizontal = float(point["horizontal_mm"])
        except (KeyError, ValueError):
            continue
        if not (0 <= height < float("inf") and 0 <= horizontal < float("inf")):
            continue
        result[label] = {
            "height_mm": height, "horizontal_mm": horizontal,
            "within_spec": 2 <= height <= 8 and horizontal < 5,
        }
    return result


def get_state(session):
    folder = session / "workbench"
    forms = {name: load(folder / f"{name}.json", {}) for name in FORMS}
    files = {
        name: {slot: sorted(path.name for path in (folder / "attachments" / name / slot).glob("*")
                           if not path.name.startswith("."))
               for slot in slots}
        for name, slots in ATTACHMENTS.items()
    }
    counts = {group: capture_count(session, group)
              for group in ("task1_wrist", "task2_before", "task2_after", "task5_tool")}
    targets = len(load(session / "task3_targets.json", {}).get("targets", {}))
    before, after = (tracked_count(session, phase) for phase in ("before", "after"))
    points = point_results(forms["task6"])
    required_numbers = ("board_mm", "left_g", "right_g", "camera_g", "mushroom_g",
                        "open_mm", "closed_mm")
    valid_numbers = True
    for field in required_numbers:
        try:
            value = float(forms["task1"].get(field, ""))
            valid_numbers &= (0 if field == "closed_mm" else 1e-20) <= value < float("inf")
        except ValueError:
            valid_numbers = False
    paired_boots = False
    if counts["task2_before"] == counts["task2_after"] == 10:
        boots = [{sample_boot(session / group / label) for label in GROUPS[group]}
                 for group in ("task2_before", "task2_after")]
        paired_boots = all(len(b) == 1 and None not in b for b in boots) and boots[0].isdisjoint(boots[1])
    status = {
        "task0": "已填回答" if all(forms["task0"].get(k, "").strip()
                                 for k in ("zero", "model", "gains", "effort")) else "待填",
        "task1": "已收齐" if (valid_numbers
                            and all(forms["task1"].get(k, "").strip() for k in
                                    ("open_value", "closed_value", "material", "infill", "bolts"))
                            and all(files["task1"][slot] for slot in P1)
                            and (counts["task1_wrist"] == 2 or
                                 all(files["task1"][slot] for slot in ("left-wrist", "right-wrist")))) else "待采集",
        "task2": "已采集，待计算" if paired_boots else "待采集",
        "task3": "已采集，待分析" if before == 40 else (
            "待跟踪试验" if forms["task3"].get("confirmed") else "待现场走位接口"),
        "task4": "已确认通过" if (after == 40 and forms["task4"].get("accepted")
                               and forms["task4"].get("params", "").strip()
                               and forms["task4"].get("version", "").strip()
                               and all(files["task4"][slot] for slot in ("before-config", "after-config"))) else "待更新或复测",
        "task5": "已采集，待计算" if counts["task5_tool"] == 14 else "待采集",
        "task6": "数据已齐" if (forms["task6"].get("ready") and forms["task6"].get("executor", "").strip()
                              and len(points) == 8 and all(files["task6"][slot] for slot in (*P6, "log")))
                 else "待执行验收",
    }
    return {
        "session": str(session), "forms": forms, "files": files, "counts": counts,
        "targets": targets, "trials_before": before, "trials_after": after,
        "points": points, "status": status,
        "check": load(folder / "check.json", {}),
        "online": load(session / "task0_online" / "summary.json", {}),
    }


@contextmanager
def exclusive_file(path, message):
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("a", encoding="utf-8") as handle:
        try:
            fcntl.flock(handle, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError as exc:
            raise RuntimeError(message) from exc
        yield


def export_bundle(session):
    with exclusive_file(session / ".session.lock", "请先停下当前会话的拍照程序"), \
            exclusive_file(session / ".tracking.lock", "请先结束当前会话的跟踪录制"):
        return _archive(session, get_state(session))


def _archive(session, state):
    files = []
    for name in sorted(OUTPUT_GROUPS):
        candidate = session / name
        candidates = candidate.rglob("*") if candidate.is_dir() else (candidate,)
        files.extend(path for path in candidates
                     if path.is_file() and all(not part.startswith(".") for part in path.relative_to(session).parts)
                     and not path.name.endswith(".tmp")
                     and path.resolve().is_relative_to(session))
    if not files:
        raise ValueError("会话还没有可回传的数据")
    folder = session.parent / "deliveries"
    folder.mkdir(parents=True, exist_ok=True)
    timestamp = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%SZ")
    output = folder / f"calib_02_{timestamp}_{uuid4().hex[:6]}.zip"
    temp = output.with_suffix(".part")
    try:
        with ZipFile(temp, mode="w", compression=ZIP_DEFLATED, compresslevel=3) as archive:
            prefix = "calib_02/"
            for path in files:
                archive.write(path, prefix + path.relative_to(session).as_posix())
            manifest = {
                "exported_utc": timestamp, "status": state["status"], "capture_counts": state["counts"],
                "tracking_targets": state["targets"], "trials_before": state["trials_before"],
                "trials_after": state["trials_after"], "point_results": state["points"],
                "file_count": len(files),
            }
            archive.writestr(prefix + "回传清单.json", json.dumps(manifest, ensure_ascii=False, indent=2))
            for name, title in FRIENDLY.items():
                form = state["forms"][name]
                if form:
                    text = title + "\n\n" + json.dumps(form, ensure_ascii=False, indent=2) + "\n"
                    archive.writestr(prefix + title + ".txt", text)
        temp.replace(output)
    finally:
        temp.unlink(missing_ok=True)
    return output
