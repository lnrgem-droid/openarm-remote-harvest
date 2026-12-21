"""Read-only check of empty-trial feedback. No model inference, commands or site writes."""
import hashlib
import json
from pathlib import Path
import sys

import numpy as np

APP = Path(__file__).resolve().parents[1]
if str(APP) not in sys.path:
    sys.path.insert(0, str(APP))
from geometry import Scene, finite
from pose95 import preflight, wrist_diagnostic as wrist
from autoread.probe import NAMES

BASIS = Path(__file__).with_name("empty_basis.json")


def snapshot():
    raw = (APP / "pose95/review_fixture.json").read_bytes()
    if hashlib.sha256(raw).hexdigest() != preflight.DIGEST:
        raise ValueError("几何副本已变化，请重新核对")
    f = json.loads(raw)
    basis = json.loads(BASIS.read_bytes())
    if basis["fixture_sha256"] != preflight.DIGEST or basis["channels"] != NAMES:
        raise ValueError("复核版本或通道顺序不一致")
    return f, basis


def wrist_bounds(q, half_width=0.0):
    # No reference to the return path. Only the supplied wrist angles are queried.
    q = finite(q, (16,))
    if not np.isfinite(half_width) or half_width < 0:
        raise ValueError("关节容差无效")
    import io
    raw = wrist.GRID.read_bytes()
    if hashlib.sha256(raw).hexdigest() != wrist.GRID_HASH:
        raise ValueError("腕部网格摘要不匹配")
    with np.load(io.BytesIO(raw), allow_pickle=False) as z:
        if str(z["fixture"]) != preflight.DIGEST:
            raise ValueError("腕部网格与场景不一致")
        result = {}
        for key, angles in (("left", -q[5:7]), ("right", q[13:15])):
            if np.any(angles < z["lo"]) or np.any(angles > z["hi"]):
                raise ValueError("腕部角度超出网格")
            box = np.array([np.maximum(z["lo"], angles-half_width),
                            np.minimum(z["hi"], angles+half_width)])
            if np.all(box >= z["low"]) and np.all(box <= z["high"]):
                bounds = wrist.cell_range(z["detail"],z["low"],z["high"],box,float(z["radius"]))
            else:
                bounds = wrist.cell_range(z["full"],z["lo"],z["hi"],box,float(z["radius"]))
            if half_width == 0:
                exact = None
                if key == "left" and np.array_equal(q[5:7], z["left_q"]):
                    exact = float(z["left_d"])
                if key == "right" and np.array_equal(angles, z["right_q"][0]):
                    exact = float(z["right_d"][0])
                if exact is not None:
                    bounds = dict(lower_mm=max(0.,exact-wrist.PAD_MM),upper_mm=exact+wrist.PAD_MM)
            result[key] = dict(lower_mm=bounds["lower_mm"],upper_mm=bounds["upper_mm"])
        return result, str(z["urdf"])


def compare_starts(q, starts, gripper_max_rad, limits):
    """Compare the two saved follower measurements, in the writer's units."""
    if not gripper_max_rad or not np.isfinite(gripper_max_rad):
        raise ValueError("缺少驱动夹爪行程")
    result = {}
    for side, offset in (("left", 0), ("right", 8)):
        reference = finite(starts[side]["actual"], (8,)).copy()
        reference[7] /= gripper_max_rad
        if not 0 <= reference[7] <= 1:
            raise ValueError("保存夹爪开度超出范围")
        delta = q[offset:offset+8] - reference
        outside = [f"J{i+1}" for i in range(7) if abs(delta[i]) > limits["pose_rad"]]
        if abs(delta[7]) > limits["grip_fraction"]:
            outside.append("夹爪")
        result[side] = dict(joint_delta_deg=np.degrees(delta[:7]).tolist(),
                            grip_delta_pp=float(100*delta[7]), outside=outside,
                            saved_sha256=starts[side]["sha256"])
    return result


def recent_rest(rows, speed_limit):
    """Replay only the final 500 ms, using the older drive time of each pair."""
    if not all("drive_sample_ns" in row for row in rows):
        return {"reason": "缺驱动采样时间"}
    pairs = np.array([row["drive_sample_ns"] for row in rows], dtype=np.int64)
    if pairs.shape != (len(rows), 2) or np.any(pairs <= 0) or np.any(np.diff(pairs, axis=0) < 0):
        return {"reason": "驱动时间戳无效或倒退"}
    if any(row.get("drive_epoch") != rows[-1].get("drive_epoch") for row in rows):
        return {"reason": "采样期间驱动重启"}
    stamps = pairs.min(axis=1)
    if np.any(np.diff(stamps) <= 0):
        return {"reason": "驱动反馈重复"}
    first = int(np.searchsorted(stamps, stamps[-1] - 500_000_000, side="right")) - 1
    if first < 0 or np.any(np.diff(stamps[first:]) > 1e9 / 30):
        return {"reason": "末段驱动反馈不连续"}
    window = rows[first:]
    positions = finite([row["position"] for row in window], (len(window),16))
    velocity = np.abs(finite([row["velocity"] for row in window], (len(window),16)))
    moved = np.flatnonzero(np.ptp(positions, axis=0))
    fast = np.flatnonzero(velocity.max(axis=0) > speed_limit)
    # Preserve every peak. These are descriptive encoder statistics only.
    observed = {}
    for i in fast:
        values, counts = np.unique(velocity[:, i], return_counts=True)
        last = np.flatnonzero(velocity[:, i] > speed_limit)[-1]
        observed[NAMES[i]] = dict(position_span=float(np.ptp(positions[:, i])),
            last_over_ms_ago=float((stamps[-1]-stamps[first+last])/1e6),
            over_count=int((velocity[:, i] > speed_limit).sum()),
            absolute_values=values.tolist(), counts=counts.tolist())
    return dict(position_changes=[NAMES[i] for i in moved],
                speed_exceeded=[NAMES[i] for i in fast],
                speed_detail=observed,
                peak_velocity=velocity.max(axis=0).tolist(), samples=len(window))


def speed_history(rows, limit):
    """Longest sampled interval inside the speed limit. No rest authorization."""
    if not rows or not all("drive_sample_ns" in r and "velocity" in r for r in rows):
        return None
    stamps = np.asarray([r["drive_sample_ns"] for r in rows], dtype=np.int64)
    if (stamps.shape != (len(rows), 2) or np.any(stamps <= 0)
            or np.any(np.diff(stamps, axis=0) < 0)
            or np.any(np.diff(stamps.min(axis=1)) <= 0)
            or any(r.get("drive_epoch") != rows[0].get("drive_epoch") for r in rows)):
        return None
    speed = np.abs(finite([r["velocity"] for r in rows], (len(rows),16)))
    over = speed > limit
    start = None
    longest = 0
    for i, bad in enumerate(over.any(axis=1)):
        if bad:
            start = None
            continue
        if start is None or np.max(stamps[i]-stamps[i-1]) > 1e9/30:
            start = stamps[i].max()
        longest = max(longest, int(stamps[i].min()-start))
    trailing = 0 if start is None else max(0,int(stamps[-1].min()-start))
    return dict(longest_within_ms=longest/1e6, trailing_within_ms=trailing/1e6, samples=len(rows),
                counts={NAMES[i]:int(n) for i,n in enumerate(over.sum(axis=0)) if n})


def left_handover(data, review):
    """Compare a completed return to the same saved pose, never to a different session."""
    a,b = [data.get("controller_"+key) or {} for key in ("before", "after")]
    home = b.get("home") or {}
    if (home.get("side") != "left" or home.get("phase") != "completed"
            or home.get("busy") is not False or a.get("home") != home
            or any(not a.get(k) or a[k] != b.get(k) for k in ("leader_session_id","watchdog_session_id"))
            or any(r.get("state") != "RUNNING" or r.get("fault_bits") != 0
                   or not r.get("feedback_fresh_for_control") or not r.get("aligned")
                   or (r.get("modes") or [None])[0] != "FOLLOW" for r in (a,b))):
        return
    saved = data.get("saved_starts", {}).get("left", {}).get("actual")
    if (not saved or b.get("left_saved_actual") != saved or not home.get("handover_target_rad")
            or b.get("left_saved_target") != home["handover_target_rad"]):
        return
    try:
        ref = finite(saved, (8,))[:7]
        at = finite(home["handover_follower_rad"], (8,))[:7] - ref
        now = finite(data["ros"][-1]["position"], (16,))[:7] - ref
        target = finite(b["left_target_rad"], (7,)) - ref
        leader = finite(b["leader_axes"], (16,))[:7]
        leader_delta = leader - finite(home["handover_leader_rad"], (8,))[:7]
        limit = review["draft_reference"]["pose_rad"]
    except (TypeError, KeyError, ValueError, IndexError):
        return
    result = dict(at_handover_deg=np.degrees(at).tolist(), final_deg=np.degrees(now).tolist(),
                target_change_deg=np.degrees(target+ref-finite(home["handover_target_rad"],(8,))[:7]).tolist(),
                tracking_error_deg=np.degrees(now-target).tolist(),
                target_delta_deg=np.degrees(target).tolist(), leader_change_deg=np.degrees(leader_delta).tolist(),
                already_outside=[f"J{i+1}" for i in range(7) if abs(now[i])>limit and abs(at[i])>limit],
                outside_after=[f"J{i+1}" for i in range(7) if abs(now[i])>limit and abs(at[i])<=limit])
    # Snapshot and feedback use different clocks from ROS wall time. Only
    # compare when close in monotonic time. Never subtract PD from raw effort.
    try:
        row = data["ros"][-1]
        lag = b["snapshot_monotonic_ns"] - row["drive_sample_ns"][0]
        stroke = data["parameters"]["gripper_max_rad"]
        if 0 <= lag <= 100_000_000 and stroke and np.isfinite(stroke):
            command = finite(b["applied_axes"], (16,))[7] / stroke
            actual = row["position"][7] / .044
            if 0 <= command <= 1 and 0 <= actual <= 1:
                result["gripper"] = dict(command_pct=float(command*100), actual_pct=float(actual*100),
                                         lag_ms=lag/1e6, raw_effort=row["effort"][7])
    except (TypeError, KeyError, ValueError, IndexError):
        pass
    return result


def assess(rows, channels, urdf_hash=None, *, starts=None, gripper_max_rad=None):
    if list(channels) != NAMES or not rows:
        raise ValueError("缺少双臂标准顺序反馈")
    f,basis = snapshot()
    scene = Scene(f["scene"])
    l = f["limits"]
    q = finite(rows[-1]["position"],(16,)).copy()
    q[[7,15]] /= .044
    if np.any((q[[7,15]] < 0) | (q[[7,15]] > 1)):
        raise ValueError("夹爪位置超界")
    efforts = abs(finite([row["effort"] for row in rows], (len(rows),16)))
    reference = finite(basis["teaching_peaks"],(16,))
    exceed = efforts > reference
    result = dict(motion_authorized=False, scope="末帧静态几何与整段反馈，未检查策略路径",
                  basis_sha256=basis["basis_sha256"], frames=len(rows),
                  effort_frames_over=int(exceed.any(axis=1).sum()),
                  effort=[dict(channel=i+1,name=name,teaching_peak=float(reference[i]),
                               observed_peak=float(efforts[:,i].max()),over_count=int(exceed[:,i].sum()))
                          for i,name in enumerate(channels)])
    limits = basis["draft_reference"]
    result["draft_reference"] = limits
    # The right-pull policy does not command the left gripper. Keep its
    # feedback in every existing bilateral check and report it independently.
    openings = finite([row["position"][7] for row in rows], (len(rows),)) / .044
    result["left_gripper_monitor"] = dict(policy_controlled=False,
        opening_span_pp=float(np.ptp(openings)*100), effort=result["effort"][7])
    if starts is not None:
        try:
            result["saved_start"] = compare_starts(q, starts, gripper_max_rad, limits)
        except (KeyError, TypeError, ValueError) as exc:
            result["start_error"] = str(exc)
    result["final_window"] = recent_rest(rows, limits["rest_rad_s"])
    result["speed_history"] = speed_history(rows, limits["rest_rad_s"])
    if urdf_hash and urdf_hash != basis["urdf_sha256"]:
        result["geometry_error"]="设备 URDF 与存档不一致，停用旧几何复算"
        return result
    result["urdf_matched"]=bool(urdf_hash)
    result["comparison_mm"]=1000*(l["stop_distance_m"]+l["clearance_margin_m"])
    result["fixed_overlaps"]={side:getattr(scene,side).fixed_overlaps() for side in ("left","right")}
    try:
        result["workspace"]=scene.workspace_review(q,q[8:15],l)
        try:
            scene.sweep(q,q[8:15],l)
        except ValueError as exc:
            result["sphere_rejection"]=str(exc)
        bounds,model = wrist_bounds(q)
        if model != basis["urdf_sha256"]:
            raise ValueError("网格模型不匹配")
        result["wrist_mm"]=bounds
    except (ValueError,OSError) as exc:
        result["geometry_error"]=str(exc)
    return result


def lines(r):
    if "error" in r:
        return ["空载复核不可用 · "+r["error"]]
    labels = [side+axis for side in ("左", "右") for axis in
              [*(f"J{i}" for i in range(1,8)), "夹爪"]]
    out=["空载草稿对照 · 不授权运动 · 旧示教峰值和轨迹范围未经标定"]
    if "saved_start" in r:
        limit = np.degrees(r["draft_reference"]["pose_rad"])
        for key, side in (("left", "左"), ("right", "右")):
            info = r["saved_start"][key]
            peak = max(map(abs,info["joint_delta_deg"]))
            outside = "、".join(info["outside"]) or "无"
            out.append(f"{side}臂保存位最大偏差 {peak:.2f}°（容差 {limit:.2f}°），超差项 {outside}")
    elif "start_error" in r:
        out.append("起始位对照不可用 " + r["start_error"])
    h = r.get("left_handover")
    if h and (h["already_outside"] or h["outside_after"]):
        out.append("左臂当前超差项 · 交接时已超差 " + ("、".join(h["already_outside"]) or "无")
                   + "    跟随后超差 " + ("、".join(h["outside_after"]) or "无"))
        for axis in h["already_outside"] + h["outside_after"]:
            i = int(axis[1:])-1
            out.append(f"左{axis} · 交接偏差 {h['at_handover_deg'][i]:+.2f}°，末帧偏差 {h['final_deg'][i]:+.2f}°，"
                       f"主臂变化 {h['leader_change_deg'][i]:+.2f}°，目标变化 {h['target_change_deg'][i]:+.2f}°")
    if h and h.get("gripper"):
        g=h["gripper"]
        out.append(f"左夹爪 · 指令 {g['command_pct']:.2f}% ，反馈 {g['actual_pct']:.2f}%（相隔 {g['lag_ms']:.1f} ms）")
    monitor=r.get("left_gripper_monitor")
    if monitor:
        out.append(f"左夹爪保持监测 · 右拉策略不更新目标，采样开度波动 {monitor['opening_span_pp']:.3f} 个百分点")
    grip=r["effort"][7]
    out.append(f"左夹爪保持力矩 · 峰值 {grip['observed_peak']:.4f}，旧示教峰值 {grip['teaching_peak']:.4f}，"
               f"超过 {grip['over_count']}/{r['frames']} 帧")
    window = r["final_window"]
    if "reason" in window:
        out.append("末段停稳未知 · " + window["reason"])
    else:
        names = dict(zip(NAMES, labels))
        changes = "、".join(names[k] for k in window["position_changes"]) or "无"
        fast = "、".join(names[k] for k in window["speed_exceeded"]) or "无"
        out.append(f"末段 500 ms · 位置变化 {changes} · 速度超差 {fast}")
        for channel, detail in window["speed_detail"].items():
            out.append(f"{names[channel]} · 速度峰值 {max(detail['absolute_values']):.5f}，"
                       f"超差 {detail['over_count']}/{window['samples']} 帧，距末次超差 {detail['last_over_ms_ago']:.1f} ms")
    history = r.get("speed_history")
    if history:
        counts = "、".join(f"{label} {history['counts'][name]} 帧" for name,label in zip(NAMES,labels)
                          if name in history["counts"]) or "无"
        out.append(f"全段速度超差 {counts}，连续限内最长 {history['longest_within_ms']:.1f} ms")
        if "trailing_within_ms" in history:
            out.append(f"截至末帧速度连续限内 {history['trailing_within_ms']:.1f} ms，复核窗口 500 ms，"
                       f"关节速度草稿阈值 {r['draft_reference']['rest_rad_s']:.5f} rad/s")
    persistent = [labels[i] for i,e in enumerate(r["effort"]) if i!=7 and e["over_count"] == r["frames"]]
    occasional = [labels[i] for i,e in enumerate(r["effort"]) if i!=7 and 0 < e["over_count"] < r["frames"]]
    out.append("其余通道每帧均超出旧示教力矩峰值 " + ("、".join(persistent) or "无"))
    out.append("其余通道部分帧超出旧示教力矩峰值 " + ("、".join(occasional) or "无"))
    if "geometry_error" in r:
        return out+[r["geometry_error"]]
    if not r["urdf_matched"]:
        out.append("未取得当前 URDF 摘要，以下仅按历史模型估算")
    w=r["workspace"]
    out.append("工作区对照使用旧示教轨迹范围，现场允许边界尚待核定。")
    for axis, span in zip("XYZ", w["available_mm"]):
        if span < 0:
            out.append(f"{axis} 轴扣除两侧停距和余量后缺 {-span:.2f} mm，需核对现场边界及停距记录")
    out.append("TCP 末帧 XYZ (mm)  "+' / '.join(f'{v:.2f}' for v in w["start_mm"])+
               "    无可用区间 "+(w["empty_axes"] or "无")+"    末帧越界 "+(w["outside_axes"] or "无"))
    b=r["wrist_mm"]
    out.append("腕部网格间距估计 (mm)  "+"   ".join(
        f"{label} {b[k]['lower_mm']:.2f}–{b[k]['upper_mm']:.2f}" for k,label in (("left","左"),("right","右"))))
    if r.get("sphere_rejection"):
        out.append("整臂包络检查未通过 · "+r["sphere_rejection"])
    for side,label in (("left","左"),("right","右")):
        pairs=r["fixed_overlaps"][side]
        if pairs:
            names="、".join(f"{a}–{b}" for a,b in (p["segments"] for p in pairs))
            out.append(f"{label}臂包络在所有姿态都重叠的段对 {names}。须复核包络模型，不能据此推断实物碰撞。")
    return out
