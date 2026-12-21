"""Episode-local readiness, raw row matching and quality reports for the collector."""
import json
import math
from bisect import bisect_left, bisect_right
from itertools import groupby
from pathlib import Path

ROLES = ("left_wrist", "right_wrist", "chest")
LABEL = dict(zip(ROLES, ("左腕", "右腕", "胸前")))
LIMIT = 100_000_000
PAIR_FILE = "frame-pairs.json"


def publish(path, value):
    tmp = path.with_suffix(".tmp")
    tmp.write_text(json.dumps(value, ensure_ascii=False), encoding="utf-8")
    tmp.replace(path)


def read(path):
    return json.loads(path.read_text(encoding="utf-8"))


def readiness(root, now, roles):
    waiting = []
    for filename, fields in (("joint-progress.json", ("关节状态", "遥操指令")),
                             ("camera-progress.json", roles)):
        try:
            progress = read(root / filename)
        except FileNotFoundError:
            progress = {}
        for field in fields:
            stamp = progress.get(field, 0)
            if not 0 < stamp <= now or now - stamp > 250_000_000:
                waiting.append(LABEL.get(field, field))
    return waiting


def increasing(times, label):
    if not times or any(b <= a for a, b in zip(times, times[1:])):
        raise ValueError(f"{label}时间索引为空或未严格递增")


def load_indexes(root, roles, receipt):
    indexes = {}
    for role in roles:
        entries = [json.loads(line) for line in
                   (root / "depth_raw" / f"{role}.jsonl").read_text().splitlines()]
        rgb_end = depth_end = 0
        for e in entries:
            if (e["role"] != role or e["aligned_depth_to_rgb"] is not True
                    or (e["width"], e["height"]) != (640, 480)
                    or (e["rgb_offset_bytes"], e["offset_bytes"]) != (rgb_end, depth_end)
                    or (e["rgb_nbytes"], e["nbytes"]) != (921600, 614400)):
                raise ValueError(f"{LABEL[role]} RGB-D 索引与帧格式不符")
            rgb_end += e["rgb_nbytes"]
            depth_end += e["nbytes"]
        if (len(entries) != receipt["written"].get(role)
                or (root / "rgb_raw" / f"{role}.rgb24").stat().st_size != rgb_end
                or (root / "depth_raw" / f"{role}.u16le").stat().st_size != depth_end):
            raise ValueError(f"{LABEL[role]} RGB-D 帧数或文件长度不符")
        indexes[role] = entries
    return indexes


def nearest_index(times, t):
    i = bisect_left(times, t)
    if i and (i == len(times) or t - times[i-1] <= times[i] - t):
        return i-1
    return i


def analyze(root, roles=ROLES, stop_ns=None):
    import pyarrow.parquet as pq

    info = read(root / "meta/info.json")
    receipt = read(root / "rgbd-complete.json")
    indexes = load_indexes(root, roles, receipt)
    tab = pq.read_table(root / "data/chunk-000/file-000.parquet")
    if "joint_unix_ns" in tab.column_names:
        robot = tab["joint_unix_ns"].to_pylist()
    else:
        origin = info["started_unix_ns"]
        if type(origin) is not int or origin <= 0:
            raise ValueError("缺少关节时间原点")
        robot = [origin + round(t * 1e9) for t in tab["timestamp"].to_pylist()]
    increasing(robot, "关节")
    issues = []
    if (len(robot) != info["total_frames"] or info.get("recording_error")
            or receipt.get("complete") is not True or receipt.get("error")
            or set(receipt["written"]) != set(roles) or any(receipt["dropped"].values())):
        issues.append("写入中断或写入器计数异常")
    for role, frames in receipt.get("queue_full_frames", {}).items():
        if frames:
            issues.append(f"{LABEL[role]} 写入队列满，{(frames[0]['unix_ns']-robot[0])/1e9:.3f} 秒起，"
                          f"涉及 {len(frames)} 帧，逐帧位置见写入回执")
    for key in ("observation.state", "action"):
        if any(len(v) != 16 or not all(map(math.isfinite, v)) for v in tab[key].to_pylist()):
            issues.append(f"{key} 关节向量无效")
    times = {r: [e["host_realtime_ns"] for e in indexes[r]] for r in roles}
    for r, ts in times.items():
        increasing(ts, LABEL[r])
    start = bisect_left(robot, max(ts[0] for ts in times.values()))
    end = bisect_right(robot, min(ts[-1] for ts in times.values()))
    if end <= start:
        raise ValueError("关节和各路相机没有共同覆盖的关节行")
    anomalies, cadence = [], []
    def event(role, kind, first, last, count, ms):
        return dict(role=role, kind=kind, start_s=round((first-robot[0])/1e9, 6),
                    end_s=round((last-robot[0])/1e9, 6), frames=count, max_ms=ms)
    for gap in info.get("invalid_intervals", []):
        if gap["end_ns"] >= robot[start] and (gap["start_ns"] <= robot[end-1] or stop_ns):
            issues.append(f"{'、'.join(gap['reasons'])}，{(gap['start_ns']-robot[0])/1e9:.3f} 秒起，"
                          f"{gap['messages']} 条桥接消息")
    cadence_limit = 1.5e9 / info.get("fps", 30)
    rows = [{"raw_row": i, "joint_unix_ns": robot[i], "camera_index": {},
             "camera_unix_ns": {}, "camera_sequence": {}} for i in range(start, end)]
    camera_stats = {}
    for r, ts in times.items():
        skews = []
        for row in rows:
            i = nearest_index(ts, row["joint_unix_ns"])
            row["camera_index"][r] = i
            row["camera_unix_ns"][r] = ts[i]
            row["camera_sequence"][r] = indexes[r][i]["frame_sequence"]
            skews.append(abs(ts[i] - row["joint_unix_ns"]))
        for bad, indices in groupby(range(len(rows)), key=lambda i: skews[i] > LIMIT):
            if bad:
                group = list(indices)
                anomalies.append(event(r, "nearest", robot[start+group[0]], robot[start+group[-1]],
                                       len(group), max(skews[i] for i in group)/1e6))
        camera_stats[r] = dict(checked=len(rows), over_100ms=sum(v > LIMIT for v in skews),
                               max_skew_ms=max(skews)/1e6)
        for a,b in zip(indexes[r], indexes[r][1:]):
            delta = b["host_realtime_ns"] - a["host_realtime_ns"]
            seq_gap = b["frame_sequence"] - a["frame_sequence"] - 1
            if seq_gap or delta > cadence_limit:
                cadence.append(event(r, "camera_interval", a["host_realtime_ns"], b["host_realtime_ns"],
                                     max(0, seq_gap), delta/1e6))
    for a,b in zip(robot, robot[1:]):
        if b >= robot[start] and a <= robot[end-1] and b-a > cadence_limit:
            interval = event("joint", "joint_interval", a, b, 2, (b-a)/1e6)
            cadence.append(interval)
            if b-a > LIMIT:
                anomalies.append(interval)
    # A camera or the joint stream can disappear entirely before operator stop.
    # The common interval alone cannot distinguish that failure from a clean stop.
    if stop_ns:
        for r, last in [("joint", robot[-1]), *((r, ts[-1]) for r, ts in times.items())]:
            if stop_ns - last > LIMIT:
                anomalies.append(event(r, "early_end", last, stop_ns,
                                       bisect_right(robot, stop_ns)-bisect_right(robot,last),
                                       (stop_ns-last)/1e6))
    tail = len(robot)-end
    if anomalies:
        message = "中途同步异常，建议复核或补录"
        for e in anomalies:
            kind = {"nearest":"最大偏差", "joint_interval":"采样间隔", "early_end":"提前断流"}[e["kind"]]
            message += (f"；{LABEL.get(e['role'], '关节')} {e['start_s']:.3f}–{e['end_s']:.3f} 秒，"
                        f"{e['frames']} 帧，{kind} {e['max_ms']:.2f} ms")
    elif start or tail:
        message = f"裁剪首尾后可用于训练：开头裁 {start} 帧，结尾裁 {tail} 帧，保留 {len(rows)} 帧"
    else:
        message = f"可用于训练：保留 {len(rows)} 帧"
    if cadence and not anomalies and not issues:
        message += f"；采样间隔或相机序号跳变 {len(cadence)} 处，位置已记入帧配对表"
    if issues:
        message = ("；".join([message, *issues]) if anomalies else "数据不完整，建议复核或补录：" + "；".join(issues))
    quality = dict(usable=not issues and not anomalies, message=message, threshold_ms=100,
                   raw_rows=len(robot), trim_head=start, trim_tail=tail, retained=len(rows),
                   cameras=camera_stats, anomalies=anomalies, errors=issues)
    return dict(schema_version=1, stop_unix_ns=stop_ns, quality=quality, rows=rows,
                sampling_intervals=cadence), indexes
