"""Estimated travel along a straight growing rack, in metres relative to this recording."""
import csv
import json
from pathlib import Path
import shutil
from tempfile import mkdtemp

import numpy as np


def analyse(meta, rows):
    if len(rows) < 4:
        raise ValueError("录像太短，无法判断停车")
    v = np.array([row["index"] / meta["fps"] for row in rows])
    t = np.array([(row["ns"] - meta["first_frame_host_monotonic_ns"]) / 1e9 for row in rows])
    moves = [r.get("motion") for r in rows[1:]]
    missing = sum(m is None for m in moves)
    if missing:
        raise ValueError(f"有 {missing} 个区间跟踪失败，未推断跨段里程")
    dt = np.diff(t)
    if (v[0] != 0 or np.any(np.diff(v) <= 0) or np.any(dt <= 0) or dt.max() > .65
            or meta["duration_s"] - v[-1] > .4):
        raise ValueError("时间索引不连续，无法估算全程")
    delta = np.array([m["delta"] for m in moves])
    rotations = np.array([m["rot"] for m in moves])
    if (not np.isfinite(delta).all() or not np.isfinite(rotations).all()
            or np.any(np.linalg.norm(delta, axis=1) > .02 + .65 * dt)
            or np.linalg.norm(np.cumsum(rotations, axis=0), axis=1).max() > .45):
        raise ValueError("存在大幅转向或跟踪跳变，不适合直线估算")
    axis = np.cumsum(np.vstack((np.zeros(3), delta)), axis=0)
    if np.max(np.linalg.norm(axis[:, 1:], axis=1)) > max(.3, .25 * np.max(abs(axis[:, 0]))):
        raise ValueError("轨迹明显偏离画面横轴，请检查胸前相机方向")
    # This camera faces sideways. The first sustained displacement defines positive travel.
    x = axis[:, 0]
    first = np.flatnonzero(abs(x) >= .12)
    sign = -1 if x[first[0] if len(first) else np.argmax(abs(x))] < 0 else 1
    raw = x * sign
    pos = np.convolve(np.pad(raw, 2, mode="edge"), np.array([1, 4, 6, 4, 1]) / 16, "valid")
    pos[0], pos[-1] = raw[0], raw[-1]
    speed = np.gradient(pos, t)
    distance = np.cumsum(np.r_[0., abs(np.diff(pos))])
    stops = []
    slow = abs(speed) < .011
    for a, end in np.flatnonzero(np.diff(np.r_[False, slow, False])).reshape(-1, 2):
        b = end - 1
        if t[b] - t[a] < .8:
            continue
        stops.append(dict(stop=len(stops) + 1, start_s=round(v[a], 3), end_s=round(v[b], 3),
                          duration_s=round(t[b] - t[a], 2), position_m=round(float(np.median(pos[a:end])), 3),
                          distance_m=round(distance[a], 3), keys=[]))
    marks = []
    last = 0.
    for k in meta["keyframes"]:
        at = k["video_time_s"]
        found = next((s for s in stops if s["start_s"] <= at <= s["end_s"]), None)
        # One sample of tolerance for a key pressed at the edge of a stop.
        at_edge = False
        if not found:
            nearby = [s for s in stops if min(abs(s["start_s"] - at), abs(s["end_s"] - at)) <= .21
                      and abs(s["position_m"] - np.interp(at, v, pos)) < .015]
            if len(nearby) == 1:
                found, at_edge = nearby[0], True
        num = len(marks) + 1
        if found:
            found["keys"].append(num)
        value = float(np.interp(at, v, pos))
        marks.append(dict(key=num, video_frame=k["video_frame_index"], time_s=round(at, 3),
                          position_m=round(value, 3), change_m=round(value - last, 3),
                          distance_m=round(float(np.interp(at, v, distance)), 3),
                          stop=found["stop"] if found else None,
                          stop_s=found["duration_s"] if found else None, edge=at_edge))
        last = value
    report = dict(session=meta["id"], source="chest_rgbd_visual_estimate", positive_image_x=sign,
                  duration_s=meta["duration_s"], position_m=round(pos[-1], 3),
                  distance_m=round(distance[-1], 3), stops=stops, marks=marks,
                  sample_count=len(rows), min_inliers=min(m["n"] for m in moves),
                  stop_threshold_m_s=.011, min_stop_s=.8,
                  trace=np.round(np.column_stack((v, pos)), 3).tolist())
    trajectory = [(r["index"], round(v[i], 3), r["ns"], round(pos[i], 4), round(distance[i], 4),
                   round(speed[i], 4), r["motion"]["n"] if i else None)
                  for i, r in enumerate(rows)]
    return report, trajectory


def html(reports):
    template = Path(__file__).with_name("route.html").read_text()
    return template.replace("/*REPORTS*/[]", json.dumps(reports, ensure_ascii=False, allow_nan=False).replace("<", r"\u003c"))


def table(path, headings, rows):
    with path.open("x", encoding="utf-8-sig", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow(headings.split())
        writer.writerows(rows)


def save(folder, meta, rows):
    if meta["status"] != "complete" or folder.name != meta["id"]:
        raise ValueError("需先结束并保存录像")
    dest = folder / "route"
    if dest.exists():
        raise FileExistsError(dest)
    report, trace = analyse(meta, rows)
    stage = Path(mkdtemp(dir=folder, prefix=".route-"))
    try:
        (stage / "summary.json").write_text(json.dumps(report, allow_nan=False) + "\n")
        (stage / "report.html").write_text(html([report]), encoding="utf-8")
        table(stage / "trajectory.csv", "视频帧号 视频秒 Jetson单调时钟ns 估计位置m 累计路程m 估计速度m每秒 跟踪内点数", trace)
        table(stage / "keyframes.csv", "关键帧组 视频帧号 视频秒 估计位置m 相对上次标记位移m 累计路程m 停车编号 停留秒 接近停车边界",
              (m.values() for m in report["marks"]))
        table(stage / "stops.csv", "停车编号 起始视频秒 结束视频秒 停留秒 估计位置m 到站累计路程m 关联关键帧组",
              ((s["stop"], s["start_s"], s["end_s"], s["duration_s"], s["position_m"],
                s["distance_m"], " / ".join(map(str, s["keys"]))) for s in report["stops"]))
        stage.rename(dest)
    finally:
        if stage.exists():
            shutil.rmtree(stage)
    return report
