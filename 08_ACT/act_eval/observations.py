"""Read finished collector episodes or subscribe to the existing sensor owners."""
import json
import time
import threading
from bisect import bisect_left
from pathlib import Path

import numpy as np

from registry import ROLES, read

LIMIT = 100_000_000  # collector's 100 ms rejection limit for descriptive replay


def nearest(ts, t):
    i = bisect_left(ts, t)
    if i and (i == len(ts) or t-ts[i-1] <= ts[i]-t):
        return i-1
    return i


def vectors(row):
    for key in ("observation.state", "action"):
        vec = np.asarray(row[key], dtype=float)
        if vec.shape != (16,) or not np.isfinite(vec).all():
            raise ValueError(f"{key} 需要完整的 16 维有限数据")
        if ((vec[[7, 15]] < 0) | (vec[[7, 15]] > 1)).any():
            raise ValueError(f"{key} 夹爪超出 0–1")


def episode(path):
    import pyarrow.parquet as pq

    root = path / "lerobot" if (path / "lerobot").is_dir() else path
    info = read(root / "meta/info.json")
    if info.get("task") != "RIGHT_PULL_LOG" or info.get("format") != "openarm_rgbd_staging_v1":
        raise ValueError("请选择右拉 RIGHT_PULL_LOG 的原始双臂 episode")
    if info.get("vector_order") not in (None, "left_joint1..7,left_gripper,right_joint1..7,right_gripper"):
        raise ValueError("关节排列与模型不符")
    rows = pq.read_table(root/"data/chunk-000/file-000.parquet").to_pylist()
    if not rows or info["total_frames"] != len(rows) or info.get("recording_error"):
        raise ValueError("关节记录未正常结束")
    for row in rows:
        vectors(row)
    pairs = {}
    quality = {}
    lost = {}
    if info.get("pairing_version") or (root/"frame-pairs.json").exists():
        plan = read(root/"frame-pairs.json")
        receipt = read(root/"rgbd-complete.json")
        if receipt.get("complete") is not True or receipt.get("error"):
            raise ValueError("相机录制未正常结束")
        quality = plan.get("quality", {})
        lost = {role: n for role, n in receipt.get("dropped", {}).items() if n}
        for p in plan["rows"]:
            i = p["raw_row"]
            if i in pairs or not 0 <= i < len(rows):
                raise ValueError("封口配对表行号无效")
            pairs[i] = p
        if not pairs:
            raise ValueError("封口配对表为空")
    idx, clocks, pixels = {}, {}, {}
    for r in ROLES:
        entries = [json.loads(s) for s in (root/"depth_raw"/f"{r}.jsonl").read_text().splitlines()]
        if not entries:
            raise ValueError(f"{r} 没有索引")
        for j, e in enumerate(entries):
            if (e["role"] != r or [e["height"], e["width"]] != [480, 640] or
                    e.get("rgb_format", "rgb8") != "rgb8" or e["rgb_nbytes"] != 921600 or
                    e["rgb_offset_bytes"] != j*921600 or e["host_realtime_ns"] <= 0):
                raise ValueError(f"{r} 第 {j} 帧 RGB 索引无效")
        times = [e["host_realtime_ns"] for e in entries]
        if any(b <= a for a,b in zip(times, times[1:])):
            raise ValueError(f"{r} 时间倒退或重复，无法配对")
        file = root/"rgb_raw"/f"{r}.rgb24"
        if file.stat().st_size != len(entries)*921600:
            raise ValueError(f"{r} RGB 数据长度不符")
        idx[r], clocks[r] = entries, times
        pixels[r] = np.memmap(file, dtype=np.uint8, mode="r", shape=(len(entries),480,640,3))
    prev_t, prev_seq, prev_stamps = None, {}, None
    for i, row in enumerate(rows):
        t = row.get("joint_unix_ns")
        if t is None:
            t = info["started_unix_ns"] + round(row["timestamp"] * 1e9)
        notes, bad, images, stamps, seq = [], [], {}, {}, {}
        relative_s = (t-info["started_unix_ns"])/1e9
        if lost or quality.get("errors"):
            notes.append("采集器报告写入或同步异常，本条不参与汇总评分")
        for anomaly in quality.get("anomalies", []):
            if anomaly["start_s"] <= relative_s <= anomaly["end_s"]:
                bad.append(f"{anomaly['role']} {anomaly['kind']} 异常区段")
        js, ac = row.get("joint_stamp_ns"), row.get("action_stamp_ns")
        if js is None or ac is None:
            notes.append("旧格式缺少独立反馈或指令时间戳，仅展示近似对齐")
        else:
            if len(js) != 16 or len(ac) != 2 or min(js+ac) <= 0 or max(abs(t-v) for v in js+ac) > LIMIT:
                bad.append("状态或遥操指令时间偏差超限")
            if prev_stamps and any(a <= b for a,b in zip(js+ac,prev_stamps)):
                bad.append("重复或倒退的关节/指令时间")
            prev_stamps = js+ac
        if prev_t is not None:
            dt = (t-prev_t)/1e6
            if dt <= 0 or dt > 100:
                bad.append(f"关节采样间隔 {dt:.1f} ms")
            elif dt > 50:
                notes.append(f"关节跳帧 {dt:.1f} ms")
        prev_t = t
        if any(g["start_ns"] <= t <= g["end_ns"] for g in info.get("invalid_intervals", [])):
            bad.append("采集器标记无效区段")
        pair = pairs.get(i)
        if pairs and not pair:
            bad.append("已裁剪的首尾行")
        if pair and pair["joint_unix_ns"] != t:
            raise ValueError(f"第 {i} 行配对表与关节时钟不符")
        for r in ROLES:
            j = pair["camera_index"][r] if pair else nearest(clocks[r], t)
            if not 0 <= j < len(idx[r]):
                raise ValueError(f"{r} 配对索引越界")
            e = idx[r][j]
            stamps[r], seq[r] = clocks[r][j], e["frame_sequence"]
            if pair and (pair["camera_sequence"][r] != seq[r] or pair["camera_unix_ns"][r] != stamps[r]):
                raise ValueError(f"{r} 配对表与相机记录不符")
            if not clocks[r][0] <= t <= clocks[r][-1] or abs(t-stamps[r]) > LIMIT:
                bad.append(r+" 超出对齐范围")
            if r in prev_seq:
                gap = seq[r] - prev_seq[r]
                if gap <= 0:
                    bad.append(r+" 帧重复或倒退")
                elif gap > 1:
                    notes.append(f"{r} 间隔 {gap} 帧")
            images[r] = pixels[r][j]
        if max([t,*stamps.values()])-min([t,*stamps.values()]) > LIMIT:
            bad.append("三相机与关节整体偏差超限")
        prev_seq = seq
        yield dict(index=i, t=(t-info["started_unix_ns"])/1e9, state=row["observation.state"],
                   human=row["action"], joint_ns=t, state_ns=js, action_ns=ac, camera_ns=stamps,
                   seq=seq, warnings=notes, rejected=bad, scored=bool(js and ac) and not (bad or lost or quality.get("errors")),
                   images=images)


class FrameContinuity:
    """Count device intervals separately from publisher counters.
    Sensor timestamps are only compared within the same camera.
    """
    def __init__(self):
        self.stamps=self.first_stamps=None
        self.intervals=0
        self.maximum=dict.fromkeys(ROLES,0)
        self.discontinuities=dict.fromkeys(ROLES,0)

    def update(self,sample,*,enforce=True):
        cur=sample.get('camera_device_us')
        if (not isinstance(cur,dict) or set(cur)!=set(ROLES) or
                any(type(v) is not int or v<=0 for v in cur.values())):
            raise ValueError("缺三路相机原始设备时钟")
        bad=[]
        if self.stamps is not None:
            self.intervals+=1
            for role in ROLES:
                dt=cur[role]-self.stamps[role]
                self.maximum[role]=max(self.maximum[role],dt)
                # Exactly 1.5 nominal periods at 30 Hz. A hardware gap can
                # otherwise masquerade as two consecutive publisher frames.
                if dt<=0 or dt>=50000:
                    self.discontinuities[role]+=1
                    bad.append(f"{role} {dt} us")
        if self.first_stamps is None:
            self.first_stamps=cur.copy()
        self.stamps=cur.copy()
        if enforce and bad:
            raise ValueError("相机设备时钟中断或倒退 "+", ".join(bad))

    def summary(self):
        spans={role:self.stamps[role]-self.first_stamps[role] if self.stamps else 0 for role in ROLES}
        return dict(camera_device_intervals=self.intervals,camera_span_us=spans,
                    camera_device_max_gap_us=self.maximum.copy(),
                    camera_device_discontinuities=self.discontinuities.copy())


class Live:
    """One subscription window per preview. No connection to command endpoints."""
    def __init__(self):
        self.previous = None
        self.previous_seq = {}
        self.previous_device = {}
        self.rejected_input_samples=0
        self.rejected_joint_samples=0
        self.rejected_pair_samples=0

    def __enter__(self):
        import zmq
        self.ctx = zmq.Context()
        self.sub = self.ctx.socket(zmq.SUB)
        self.sub.setsockopt(zmq.RCVHWM, 6)
        self.sub.setsockopt(zmq.SUBSCRIBE, b"rgb/")
        self.sub.connect("ipc:///tmp/openarm_rgbd_raw.ipc")
        try:
            self._connect_states()
        except BaseException:
            self.sub.close(0)
            self.ctx.term()
            raise
        self.latest = {}
        return self

    def _connect_states(self):
        from websockets.sync.client import connect
        self.ws = connect("ws://127.0.0.1:9000", open_timeout=2, close_timeout=1, max_queue=2)
        self.latest_state = None
        self.reader_error = None
        self.closing = threading.Event()
        self.state_lock = threading.Lock()
        self.state_reader = threading.Thread(target=self._read_states, daemon=True)
        self.state_reader.start()

    def _read_states(self):
        # Drain the 50 Hz bridge during inference. Never re-date a queued sample.
        try:
            while not self.closing.is_set():
                message = json.loads(self.ws.recv())
                if message.get("type") == "state":
                    with self.state_lock:
                        self.latest_state = message
        except Exception as exc:
            with self.state_lock:
                self.reader_error = exc


    def _close_states(self):
        self.closing.set()
        self.ws.close()
        self.state_reader.join(timeout=2)

    def __exit__(self,*exc):
        try:
            self._close_states()
        finally:
            self.sub.close(0)
            self.ctx.term()
            del self.ws, self.sub

    def _drain_rgb(self):
        # The receive buffer owns the underlying immutable ZeroMQ frame.
        for _ in range(12):
            if not self.sub.poll(0):
                break
            topic, header, frame = self.sub.recv_multipart(copy=False)
            blob = frame.buffer
            h = json.loads(bytes(header))
            role = h["role"]
            if role not in ROLES or bytes(topic) != f"rgb/{role}".encode():
                continue
            if (h["rgb_format"], h["width"], h["height"], len(blob)) != ("rgb8",640,480,921600):
                raise ValueError(f"{role} RGB 格式无效")
            self.latest[role] = (h, blob)

    def _snapshot(self):
        self.sub.poll(2)
        self._drain_rgb()
        with self.state_lock:
            if self.reader_error is not None:
                raise ValueError("关节桥读取中断") from self.reader_error
            return self.latest_state, self.latest

    def sample(self, timeout=3, *, policy=False):
        if not hasattr(self,"sub"):
            with self:
                return self.sample(timeout,policy=policy)
        deadline = time.monotonic()+timeout
        latest = self.latest
        last_rejected=None
        reason = "等待三路相机和双臂反馈"
        while time.monotonic() < deadline:
            msg, latest = self._snapshot()
            if msg is None:
                continue
            arms = [msg["data"].get(s+"_arm",{}) for s in ("left","right")]
            lengths = [len(a.get("position",[])) for a in arms]
            if lengths != [8,8] or any(len(a.get("joint_stamp_ns",[])) != 8 for a in arms):
                reason = f"关节桥已连接，左臂位置 {lengths[0]}/8，右臂位置 {lengths[1]}/8，等待从臂实测反馈"
                continue
            if len(latest) != 3:
                reason = "关节桥已连接，等待三路原始 RGB"
                continue
            stamps = [v for a in arms for v in a["joint_stamp_ns"]]
            cam = {r:h["host_realtime_ns"] for r,(h,_) in latest.items()}
            seq = {r:h["frame_sequence"] for r,(h,_) in latest.items()}
            device_stamps = {r:h["rgb_device_timestamp_us"] for r,(h,_) in latest.items()}
            now = time.time_ns()
            times = stamps + list(cam.values())
            age, skew = (now-min(times))/1e6, (max(times)-min(times))/1e6
            if policy:
                from policy_stream import input_timing, PAIR_NS, STATE_NS
                state_age,pair_gap=input_timing(dict(state_ns=stamps,camera_ns=cam),now)
                if state_age>STATE_NS or pair_gap>PAIR_NS:
                    key=(tuple(stamps),tuple(seq.values()))
                    if key!=last_rejected:
                        self.rejected_input_samples+=1
                        self.rejected_joint_samples+=int(state_age>STATE_NS)
                        self.rejected_pair_samples+=int(pair_gap>PAIR_NS)
                        last_rejected=key
                    reason=f"策略输入未配对：关节年龄 {state_age/1e6:.1f} ms，图像与关节差 {pair_gap/1e6:.1f} ms"
                    continue
            elif min(times) <= 0 or max(times) > now or age > 100 or skew > 100:
                reason = f"反馈或图像过期/错时：最老 {age:.1f} ms，跨路偏差 {skew:.1f} ms"
                continue
            if (self.previous and any(a <= b for a,b in zip(stamps,self.previous))) or any(
                    seq[r] <= self.previous_seq.get(r,-1) or device_stamps[r] <= self.previous_device.get(r,-1) for r in ROLES):
                reason = "关节或相机反馈重复/倒退"
                continue
            state = []
            for a in arms:
                q = a["position"][:8]
                if not np.isfinite(q).all():
                    raise ValueError("反馈含非有限数值")
                if not 0<=q[7]<=.044:
                    raise ValueError("夹爪反馈超出物理范围")
                state.extend([*q[:7], float(q[7]/.044)])
            self.previous, self.previous_seq, self.previous_device = stamps, seq, device_stamps
            human={}
            action=msg["data"].get("teleop_action",{})
            if action.get("valid") is True:
                values=action.get("left",[])+action.get("right",[])
                action_stamps=[action.get("side_stamp_ns",{}).get(s,0) for s in ("left","right")]
                if len(values)==16 and np.isfinite(values).all() and all(0<=now-v<=100_000_000 for v in action_stamps):
                    human=dict(human=values,action_ns=action_stamps)
            return dict(**human,state=state, state_ns=stamps, camera_ns=cam, camera_device_us=device_stamps, seq=seq, observed_ms=age,
                        oldest_ns=min(times), skew_ms=skew, images={
                            r:np.frombuffer(b,dtype=np.uint8).reshape(480,640,3) for r,(_,b) in latest.items()})
        raise ValueError(reason+"；收到相机："+", ".join(sorted(latest)))
