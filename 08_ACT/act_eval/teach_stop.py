"""Analyze witnessed stop events against timestamped read-only drive feedback."""
import numpy as np

from geometry import Chain

WINDOW_NS = 500_000_000
MAX_SAMPLE_GAP_NS = 50_000_000
MAX_SETTLE_NS = 8_000_000_000
STILL_JOINT_RAD = .001
STILL_SPEED_RAD_S = .015
STILL_GRIP_M = .0005
JOINTS = [*range(7), *range(8, 15)]
GRIPPERS = [7, 15]


def chains_from_draft(draft):
    geometry = draft["device_autoread"]["scene"]
    reference = draft["calculated_references_pending_review"]
    design = reference["urdf_base_and_tool_design_transforms"]
    radii = reference["urdf_cover_radii_m"]
    return tuple(Chain({**geometry[side], **design[side], **draft["scene"][side],
                        "cover_radius_m": radii[side]}) for side in ("left", "right"))


def stop_metrics(rows, events, chains):
    if not events:
        return []
    if len(rows) < 2:
        return [dict(event=e, status="incomplete", reason="双臂反馈不足") for e in events]
    q = np.asarray([r["position"] for r in rows])
    velocity = np.asarray([r["velocity"] for r in rows])
    stamps = np.asarray([r["drive_sample_ns"] for r in rows], dtype=np.int64)
    to_ms = lambda value: int(value) / 1e6
    results = []

    for event in events:
        report = dict(event=event, status="incomplete")
        results.append(report)
        lo, hi = event["before_ns"], event["after_ns"]
        report["signal_time_window_ms"] = to_ms(hi - lo)
        before = np.flatnonzero(stamps.max(axis=1) <= lo)
        if not len(before) or lo - stamps[before[-1]].min() > MAX_SAMPLE_GAP_NS:
            report["reason"] = "停止信号前没有连续的新鲜反馈"
            continue
        first = int(before[-1])
        stable_start = None
        end = None
        next_stop_ns = min((e["before_ns"] for e in events
                            if e["source"] == event["source"] and e["before_ns"] > hi),
                           default=hi + MAX_SETTLE_NS)
        for i in range(first + 1, len(rows)):
            if stamps[i].max() >= min(next_stop_ns, hi + MAX_SETTLE_NS):
                break
            if np.any(np.diff(stamps[i - 1:i + 1], axis=0) <= 0) or np.any(stamps[i] - stamps[i - 1] > MAX_SAMPLE_GAP_NS):
                report["reason"] = "停止期间双臂反馈断续，停距无法可靠计算"
                break
            if stamps[i].min() < hi:
                continue
            if np.max(abs(velocity[i, JOINTS])) > STILL_SPEED_RAD_S:
                stable_start = None
                continue
            if stable_start is None:
                stable_start = i
            span = np.ptp(q[stable_start:i + 1], axis=0)
            if max(span[JOINTS]) > STILL_JOINT_RAD or max(span[GRIPPERS]) > STILL_GRIP_M:
                stable_start = i
            if stamps[i].min() - stamps[stable_start].max() >= WINDOW_NS:
                end = i
                break
        if end is None:
            report.setdefault("reason", "没有取得停止后连续 500 ms 的停稳反馈")
            continue
        report["stationary_onset_monotonic_ns"] = int(stamps[stable_start].max())
        report["confirmed_stationary_monotonic_ns"] = int(stamps[end].max())
        report["onset_after_signal_ms"] = [
            to_ms(stamps[stable_start].max() - hi), to_ms(stamps[stable_start].max() - lo)]
        report["measured_joint_max_motion_rad"] = np.ptp(q[first:end + 1, :][:, JOINTS], axis=0).tolist()
        if chains is None:
            report["reason"] = "缺少可用的几何草稿，记录了停稳时间和关节位移"
            continue
        per_arm = {}
        try:
            for side, start, chain in zip(("left", "right"), (0, 8), chains):
                points = np.array([chain.points(p[start:start + 7]) for p in q[first:end + 1]])
                possible = np.flatnonzero(stamps[first:end + 1, start // 8] <= hi)
                # Include the immediate sample on the far side of the transition window.
                candidates = range(min(len(points), int(possible[-1]) + 2))
                distances = [np.linalg.norm(points[j:] - points[j], axis=-1).max(axis=0)
                             for j in candidates]
                farthest = np.asarray(distances).max(axis=0)
                per_arm[side] = dict(tcp_m=float(farthest[-1]), modeled_link_point_m=float(farthest.max()))
        except (ValueError, IndexError) as exc:
            report["reason"] = f"名义几何无法换算停距。{exc}"
            continue
        recent_motion = np.any(np.abs(velocity[max(0, first - 4):first + 1, JOINTS]) > STILL_SPEED_RAD_S)
        report.update(status="observed", observed_distance_m=per_arm, motion_observed_before_stop=bool(recent_motion),
                      candidate_stop_distance_m=max(v["modeled_link_point_m"] for v in per_arm.values()),
                      suitable_for_review=event["source"] == "watchdog_status" and bool(recent_motion))
    return results
