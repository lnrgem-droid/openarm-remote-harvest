"""Retain numeric event metadata through QC, then keep only ±2 s windows."""
import bisect
from collections import Counter, defaultdict, deque
import itertools
import json
from pathlib import Path
import socket
import threading
import time

from episode_sync import LIMIT, publish
from trace_event import PORT

PADDING = 2_000_000_000
LAYOUT = {
    "stop": "operator_or_automatic_stop_unix_ns",
    "pub": "source_ns side_mask publish_return_mono_ns",
    "callback": "source_ns side_mask callback_id", "action": "side_R1 source_ns",
    "snapshot": "snapshot_seq left_source_ns right_source_ns left_action_ns right_action_ns left_callback_id right_callback_id",
    "overwrite": "old_seq new_seq client_port", "send_begin": "seq client_port",
    "sent": "seq client_port", "received": "seq client_port", "consumed": "seq client_port",
    "skip": "seq deadline_ns early unchanged_source", "reject": "seq state_ok action_ok",
    "sample": "seq row joint_unix_ns deadline_ns missed_periods client_port left_action_ns right_action_ns left_action_recv_wall_ns right_action_recv_wall_ns",
    "rgb": "index device_us system_us frame_number sensor_timestamp",
    "depth": "index device_us system_us frame_number sensor_timestamp",
    "group": "rgb_index depth_index", "dequeue": "rgb_index depth_index",
    "aligned": "rgb_index depth_index camera_seq host_realtime_ns",
    "enqueue": "rgb_index depth_index camera_seq", "written": "rgb_index depth_index camera_seq",
    "align_drop": "rgb_index depth_index", "shape_drop": "rgb_index depth_index",
    "incomplete": "rgb_index depth_index", "queue_full": "rgb_index depth_index camera_seq",
    "latest_gap": "first_missing_camera_seq last_missing_camera_seq",
    "group_queue_full": "rgb_index depth_index", "wait_timeout": "",
}
LABEL = {"pub":"JointState 发布","callback":"桥关节回调","snapshot":"桥快照生成",
         "sent":"录制连接发送完成","received":"录制器收到快照","consumed":"录制器消费快照","sample":"录制器取样",
         "rgb":"胸前 RGB 聚合前输入","depth":"胸前深度聚合前输入","group":"SDK 帧组输出",
         "dequeue":"取出完整帧组","aligned":"空间对齐及转换完成","enqueue":"相机写入队列","written":"写盘"}
RAWFILE = ".sync-trace.pending.jsonl"
REPORT = "sync-diagnostics.json"


class TraceHub:
    """One receiver per manager. Keep pre-roll in RAM; only episodes touch disk."""
    def __init__(self, port=PORT):
        self.lock = threading.Lock()
        self.stop = threading.Event()
        self.recent = deque(maxlen=32768)
        self.out = None
        self.error = None
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        try:
            self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 1024*1024)
            self.sock.bind(("127.0.0.1", port))
            self.sock.settimeout(.1)
        except OSError:
            self.sock.close()
            raise
        self.thread = threading.Thread(target=self.run, daemon=True, name="episode-metadata")
        self.thread.start()

    def begin(self, root):
        with self.lock:
            if self.out is not None:
                raise OSError("trace receiver already attached")
            out = (root / RAWFILE).open("xb")
            now = time.monotonic_ns()
            try:
                out.writelines(b for t,b in self.recent if t >= now-PADDING-250_000_000)
            except OSError:
                out.close()
                raise
            self.out = out
            return self

    def run(self):
        while not self.stop.is_set():
            try:
                data = self.sock.recv(1024)+b"\n"
            except socket.timeout:
                continue
            except OSError as exc:
                self.error=str(exc)
                return
            with self.lock:
                t=time.monotonic_ns()
                self.recent.append((t,data))
                while self.recent and self.recent[0][0] < t-PADDING-250_000_000:
                    self.recent.popleft()
                if self.out is not None:
                    try:
                        self.out.write(data)
                    except OSError as exc:
                        self.error=str(exc)

    def recent_counts(self):
        cutoff=time.monotonic_ns()-PADDING
        with self.lock:
            packets=[b for t,b in self.recent if t>=cutoff]
        return dict(Counter(b.split(b'"',2)[1].decode("ascii",errors="replace")
                            for b in packets if b.startswith(b'["')))

    def finish(self):
        with self.lock:
            if self.out is not None:
                try:
                    self.out.close()
                except OSError as exc:
                    self.error=str(exc)
                self.out = None

    def close(self):
        self.stop.set()
        self.thread.join()
        self.sock.close()
        self.finish()


def packet_ok(e):
    return (isinstance(e, list) and len(e) >= 4 and e[0] in LAYOUT
            and len(e) == 4 + len(LAYOUT[e[0]].split())
            and all(type(v) is int for v in e[1:]))


def streams(events):
    out = defaultdict(list)
    for e in sorted(events, key=lambda e:e[1]):
        out[e[0]].append(e)
    return out


def measure(events, key, first, last, source=None):
    """Match the exact two endpoint identities. A missing endpoint is unknown."""
    keys = [key(e) for e in events]
    if first not in keys or last not in keys or first == last:
        return None
    i, j = keys.index(first), keys.index(last)
    if j <= i:
        return None
    rows = events[i:j+1]
    if len({e[2] for e in rows}) != 1:
        return None
    a,b = max(zip(rows,rows[1:]),key=lambda x:x[1][1]-x[0][1])
    observed=(b[1]-a[1])/1e6
    source_gap=None
    metric="monotonic_interval"
    if source is not None:
        stamps=[source(e) for e in rows]
        if any(t is None for t in stamps):
            return None
        j=max(range(1,len(rows)),key=lambda j:stamps[j]-stamps[j-1])
        source_gap=(stamps[j]-stamps[j-1])/1e6
        if source_gap>LIMIT/1e6 and observed<=LIMIT/1e6:
            a,b=rows[j-1],rows[j]
            metric="source_timestamp_step"
    return {"gap_ms":source_gap if metric=="source_timestamp_step" else observed,
            "max_monotonic_ms":observed,"max_source_step_ms":source_gap,"metric":metric,
            "ids":[key(a),key(b)],"event_serials":[a[3],b[3]], "count":len(rows)}


def lost(events):
    for _,group in itertools.groupby(sorted(events,key=lambda e:(e[0],e[2],e[3])),key=lambda e:(e[0],e[2])):
        seq=[e[3] for e in group]
        if any(b != a+1 for a,b in zip(seq,seq[1:])):
            return True
    return False


def diagnose(event, stages, loss=False, chest=False):
    prior=[]
    for name,stats in stages:
        if stats is None:
            prior.append((name,None))
            continue
        if stats["gap_ms"] > LIMIT/1e6:
            missing=[n for n,v in prior if v is None]
            previous=[n for n,v in prior if v is not None]
            result = {"first_observed":LABEL[name], "last_normal":LABEL[previous[-1]] if previous else None,
                      "evidence":stats, "first_abnormal":LABEL[name]}
            if loss or missing:
                result["first_abnormal"]="未确定"
                result["limitation"]=("诊断窗口存在元数据丢包" if loss else
                     ("配对前原因未确定" if chest and any(n in ("rgb","depth") for n in missing)
                      else "上游观测不完整"))
            return result
        prior.append((name,stats))
    return {"first_abnormal":"未确定","last_normal":None,
            "limitation":("配对前原因未确定" if chest and any(v is None for _,v in prior[:2])
                          else "各环节未形成可归因的完整超限证据")}


def report_for(event, events, raw_times, camera_rows, side):
    grouped=streams(events)
    first_wall=raw_times[0]+round(event["start_s"]*1e9)
    last_wall=raw_times[0]+round(event["end_s"]*1e9)
    stages=[]
    center=None
    details={}
    camera=event["role"]=="chest"
    def nearest(seq,value):
        return min(range(len(seq)),key=lambda i:abs(seq[i]-value))
    if event["kind"]=="joint_interval":
        lo,hi=nearest(raw_times,first_wall), nearest(raw_times,last_wall)
        samples={e[5]:e for e in grouped["sample"]
                 if 0 <= e[5] < len(raw_times) and e[6] == raw_times[e[5]]}
        if lo in samples and hi in samples:
            a,b=samples[lo],samples[hi]
            center=(a[1],b[1])
            start,end=a[4],b[4]
            port=a[9]
            for name in ("pub","callback"):
                entries=[e for e in grouped[name] if e[5] & (1<<side)]
                stages.append((name,measure(entries,lambda e:e[4],a[6],b[6],lambda e:e[4])))
            by_seq={e[4]:e[5+side] for e in grouped["snapshot"]}
            for name in ("snapshot","sent","received","consumed","sample"):
                entries=grouped[name]
                if name in ("sent","received","consumed"):
                    entries=[e for e in entries if e[5]==port]
                stages.append((name,measure(entries,lambda e:e[4],start,end,
                                            (lambda e:e[6]) if name=="sample" else
                                            (lambda e:by_seq.get(e[4])) if by_seq else None)))
            details={"snapshot_seq":[start,end], "source_ns":[a[6],b[6]],"raw_rows":[lo,hi],
                     "late_by_ms":(b[1]-b[7])/1e6,"missed_periods":b[8]}
    elif camera and camera_rows:
        times=[r["host_realtime_ns"] for r in camera_rows]
        i=bisect.bisect_left(times,first_wall)
        j=bisect.bisect_right(times,last_wall)
        if event["kind"]=="nearest" and i>0 and j<len(times):
            a,b=camera_rows[i-1],camera_rows[j]
            center=(a["host_monotonic_ns"],b["host_monotonic_ns"])
            if "sdk_frame_ids" in a and "sdk_frame_ids" in b:
                first,last=tuple(a["sdk_frame_ids"]),tuple(b["sdk_frame_ids"])
                for k,name in enumerate(("rgb","depth")):
                    stages.append((name,measure(grouped[name],lambda e:e[4],first[k],last[k],lambda e:e[5]*1000)))
                for name in ("group","dequeue","aligned","enqueue","written"):
                    stages.append((name,measure(grouped[name],lambda e:tuple(e[4:6]),first,last)))
                details={"rgb_depth_indices":[first,last]}
        else:
            a=camera_rows[min(i,len(times)-1)]
            center=(a["host_monotonic_ns"]+first_wall-a["host_realtime_ns"],
                    a["host_monotonic_ns"]+last_wall-a["host_realtime_ns"])
    if event["kind"]=="early_end" and (camera or event["role"]=="joint"):
        boundary=next((e for e in grouped["stop"] if abs(e[4]-last_wall)<1000),None)
        if boundary is not None:
            stop=boundary[1]
            center=(stop-(last_wall-first_wall),stop)
            names=(("rgb","depth","group","dequeue","aligned","enqueue","written") if camera
                   else ("pub","callback","snapshot","sent","received","consumed","sample"))
            for name in names:
                candidates=[e for e in grouped[name] if center[0]-PADDING<=e[1]<=stop]
                if name in ("pub","callback"):
                    candidates=[e for e in candidates if e[5] & (1<<side)]
                e=candidates[-1] if candidates else None
                key=(e[4:6] if name in ("group","dequeue","aligned","enqueue","written") else e[4]) if e else None
                stages.append((name,{"gap_ms":(stop-e[1])/1e6,"metric":"last_event_to_stop",
                                     "ids":[key,"stop"],"event_serials":[e[3],boundary[3]]} if e else None))
            details["stop_mono_ns"]=stop
    if center is None:
        # Only a location estimate for the exported window; never evidence for attribution.
        if camera_rows and "host_monotonic_ns" in camera_rows[0]:
            a=min(camera_rows,key=lambda r:abs(r["host_realtime_ns"]-first_wall))
            offset=a["host_monotonic_ns"]-a["host_realtime_ns"]
            center=(first_wall+offset,last_wall+offset)
        else:
            return dict(qc=event,first_abnormal="未确定",limitation="无单调时钟锚点",events=[])
    window=[e for e in events if center[0]-PADDING<=e[1]<=center[1]+PADDING]
    evidence=diagnose(event,stages,lost(window),camera)
    if camera and not stages:
        evidence["limitation"]="配对前原因未确定；缺少可核对的两端帧号"
    if evidence.get("first_abnormal") == LABEL["group"]:
        evidence["last_normal"] = "胸前 RGB 和深度聚合前输入"
    # RGB and depth are parallel branches; one cannot prove the health of its sibling.
    if evidence.get("first_observed") in (LABEL["rgb"],LABEL["depth"]):
        evidence["last_normal"]=None
    return dict(qc=event,**evidence,details=details,stages=dict(stages),mono_bounds=center,
                counters=dict(Counter(e[0] for e in window)),metadata_loss=lost(window),
                requested_window_ns=[center[0]-PADDING,center[1]+PADDING],
                observed_window_ns=[window[0][1],window[-1][1]] if window else [],events=window)


def camera_counts(events):
    groups=streams(events)
    def ids(stage):
        return {tuple(e[4:6]) for e in groups[stage]}
    queued, written = ids("enqueue"), ids("written")
    full = ids("queue_full")
    return {"wait_timeouts":len(groups["wait_timeout"]),
            "sdk_output_queue_overwrites":len(groups["group_queue_full"]),
            "latest_slot_skipped_frames":sum(e[5]-e[4]+1 for e in groups["latest_gap"]),
            "alignment_discarded":len(groups["align_drop"])+len(groups["incomplete"])+len(groups["shape_drop"]),
            "queue_full_unique_pairs":len(full), "full_pairs_later_written":len(full & written),
            "full_pairs_not_written":len(full-written),
            "enqueued_pairs_without_write_event":len(queued-written)}


def export(root, plan, error=None, *, retain_pending=False):
    import pyarrow.parquet as pq
    root=Path(root)
    raw=root/RAWFILE
    if not raw.exists() and (root/REPORT).exists():
        return json.loads((root/REPORT).read_text())
    events=[]
    if raw.is_file():
        with raw.open() as f:
            for line in f:
                try:
                    e=json.loads(line)
                    if packet_ok(e): events.append(e)
                    else: error="诊断元数据字段不完整"
                except (TypeError, ValueError, KeyError):
                    error="诊断元数据无法解析"
    else:
        error=error or "本条未采到诊断流"
    events.sort(key=lambda e:e[1])
    info=json.loads((root/"meta/info.json").read_text())
    anomalies=plan["quality"].get("anomalies",[])
    rows=[]; cam=[]
    if anomalies:
        rows=pq.read_table(root/"data/chunk-000/file-000.parquet", columns=["joint_unix_ns"]).column(0).to_pylist()
        f=root/"depth_raw/chest.jsonl"
        if f.exists(): cam=[json.loads(v) for v in f.read_text().splitlines()]
    issues=[report_for(a,events,rows,cam,int(info.get("joint_time_side")=="right")) for a in anomalies]
    for issue in issues:
        if error:
            issue.update(first_abnormal="未确定",limitation=error)
    out=dict(schema_version=1,clock="Jetson CLOCK_MONOTONIC ns",window_padding_s=2,
             event_header=["stage","mono_ns","pid","stage_serial"], fields=LAYOUT,
             counters=dict(Counter(e[0] for e in events)),chest_counts=camera_counts(events),
             missing_stages=[name for name in LABEL if not any(e[0]==name for e in events)],
             action_sources={"left":"/follower/left_arm/joint_command","right":"/follower/right_arm/joint_command"},
             boot_id=Path("/proc/sys/kernel/random/boot_id").read_text().strip(),
             capture_error=error,anomalies=issues)
    publish(root/REPORT,out)
    if not error and not retain_pending:
        raw.unlink(missing_ok=True)
    return out
