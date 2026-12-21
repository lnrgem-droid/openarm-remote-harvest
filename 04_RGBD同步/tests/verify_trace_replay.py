"""Deterministic metadata replay through production QC and diagnostics; no ROS or camera IO."""
import json
from collections import Counter
from pathlib import Path
import sys
import tempfile
import pyarrow as pa
import pyarrow.parquet as pq
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/"scripts"))
from episode_sync import ROLES, analyze, publish
from episode_trace import RAWFILE, export, packet_ok, report_for
from record_openarm_fast_staging import advance_deadline

BASE=1_800_000_000_000_000_000
MONO=20_000_000_000
MS=1_000_000
PORT=3456
NAMES=("normal","publisher_pause","bridge_delay","sampler_late","depth_missing","group_missing")

def replay(root, case, legacy=False):
    for name in ("data/chunk-000","depth_raw","rgb_raw","meta"):
        (root/name).mkdir(parents=True)
    events=[]; serial=Counter()
    def event(stage,ns,*data):
        serial[stage]+=1
        e=[stage,MONO+ns,1,serial[stage],*data]
        assert packet_ok(e),e
        events.append(e)
    due=0.; saved=[]; source=0; previous=-1; waiting=None
    for ms in range(0,6101,10):
        ns=ms*MS
        hole=3000<ms<3120
        if not (case=="publisher_pause" and hole):
            source=BASE+ns
            event("pub",ns,source,3,MONO+ns+100)
            event("callback",ns+1000,source,3,serial["pub"])
        if ms%20:continue
        seq=ms//20+1
        event("snapshot",ns+2000,seq,source,source,source,source,serial["callback"],serial["callback"])
        if waiting is not None:event("overwrite",ns+2500,waiting,seq,PORT)
        if case=="bridge_delay" and hole:
            waiting=seq
            continue
        waiting=None
        event("send_begin",ns+3000,seq,PORT);event("sent",ns+4000,seq,PORT)
        event("received",ns+5000,seq,PORT)
        if case=="sampler_late" and hole:continue
        event("consumed",ns+6000,seq,PORT)
        now=(ns+7000)/1e9
        if now<due or source<=previous: continue
        following,missed=advance_deadline(due,now,1/30)
        event("sample",ns+7000,seq,len(saved),source,MONO+round(due*1e9),missed,PORT,source,source,source,source)
        if legacy:
            due += 1/30
            if due <= now-1/30:
                due = now+1/30
        else:
            due = following
        saved.append(source)
        previous=source
    pq.write_table(pa.table({"joint_unix_ns":saved,"observation.state":[[0.]*16]*len(saved),
                             "action":[[0.]*16]*len(saved)}),root/"data/chunk-000/file-000.parquet")
    publish(root/"meta/info.json",{"total_frames":len(saved),"fps":30,"joint_time_side":"right"})
    counts={}
    for role in ROLES:
        rows=[]
        for k in range(184):
            ns=k*33_333_333
            hole=90<k<98
            ids=(k+1000,k+2000)
            if role=="chest":
                for name,fid in zip(("rgb","depth"),ids):
                    if name=="depth" and hole and case=="depth_missing":continue
                    event(name,ns,fid,ns//1000,(BASE+ns)//1000,fid,ns//1000)
                if hole and case in ("depth_missing","group_missing"):continue
                for delay,name in enumerate(("group","dequeue","aligned","enqueue","written"),1):
                    fields=list(ids)
                    if name in ("aligned","enqueue","written"):fields.append(k)
                    if name=="aligned":fields.append(BASE+ns)
                    event(name,ns+delay*100,*fields)
            j=len(rows)
            rows.append(dict(role=role,frame_sequence=k,host_realtime_ns=BASE+ns,host_monotonic_ns=MONO+ns+300,
                        sdk_frame_ids=ids,width=640,height=480,aligned_depth_to_rgb=True,rgb_offset_bytes=j*921600,
                        offset_bytes=j*614400,rgb_nbytes=921600,nbytes=614400))
        counts[role]=len(rows)
        (root/"depth_raw"/(role+".jsonl")).write_text("".join(json.dumps(r)+"\n" for r in rows))
        for path,size in ((root/"depth_raw"/(role+".u16le"),614400),(root/"rgb_raw"/(role+".rgb24"),921600)):
            with path.open("wb") as f:f.truncate(len(rows)*size)
    publish(root/"rgbd-complete.json",dict(written=counts,complete=True,dropped=dict.fromkeys(ROLES,0)))
    (root/RAWFILE).write_text("".join(json.dumps(e)+"\n" for e in events))
    plan,_=analyze(root,stop_ns=saved[-1])
    result=export(root,plan)
    assert not (root/RAWFILE).exists()
    expected={"publisher_pause":"JointState 发布","bridge_delay":"录制连接发送完成","sampler_late":"录制器消费快照",
              "depth_missing":"胸前深度聚合前输入","group_missing":"SDK 帧组输出"}
    anomalies=result["anomalies"]
    if case=="normal":
        assert not anomalies and plan["quality"]["usable"]
        return dict(case=case,time_s=[0,(saved[-1]-BASE)/1e9],max_gap_ms=max(b-a for a,b in zip(saved,saved[1:]))/1e6,
                    last_normal="关节取样、胸前写盘",first_abnormal="无",ids=[1,seq])
    assert len(anomalies)==1
    a=anomalies[0]
    assert a["first_abnormal"]==expected[case],(case,a["first_abnormal"],a["stages"],a.get("limitation"))
    assert not a["metadata_loss"]
    if case=="group_missing":
        chest=[json.loads(line) for line in (root/"depth_raw/chest.jsonl").read_text().splitlines()]
        paired_only=[e for e in events if e[0] not in ("rgb","depth")]
        partial=report_for(a["qc"],paired_only,saved,chest,1)
        assert partial["first_abnormal"]=="未确定" and partial["limitation"]=="配对前原因未确定"
        incomplete=[e for e in events if not(e[0]=="depth" and e[4]==2094)]
        assert report_for(a["qc"],incomplete,saved,chest,1)["first_abnormal"]=="未确定"
    low,high=a["mono_bounds"];assert all(low-2e9<=e[1]<=high+2e9 for e in a["events"])
    return dict(case=case,time_s=[a["qc"]["start_s"],a["qc"]["end_s"]],qc_ms=a["qc"]["max_ms"],
                max_gap_ms=a["evidence"]["gap_ms"],last_normal=a["last_normal"],first_abnormal=a["first_abnormal"],
                ids=a["evidence"]["ids"],event_serials=a["evidence"]["event_serials"],selection=a["details"],
                first_post_recovery_s=next(((t-BASE)/1e9 for t in saved if t>BASE+3120*MS),None))

if __name__=="__main__":
    with tempfile.TemporaryDirectory() as tmp:
        out=[replay(Path(tmp)/case,case) for case in NAMES]
        before=replay(Path(tmp)/"legacy","sampler_late",legacy=True)
        after=out[3]
        assert before["qc_ms"] == after["qc_ms"] == 120
        assert before["first_post_recovery_s"] > after["first_post_recovery_s"]
    # Identical 120 ms delayed invocation. Old code rephased to actual+period.
    t=1/30
    new,missed=advance_deadline(0,.12,t)
    assert missed==3 and abs(new-4*t)<1e-12
    old=t
    if old<=.12-t: old=.12+t
    out.append(dict(case="deadline_fix",old_next_ms=old*1000,new_next_ms=new*1000,missed_periods=missed,
                    same_replay_old_next_row_s=before["first_post_recovery_s"],same_replay_new_next_row_s=after["first_post_recovery_s"]))
    print(json.dumps(out,ensure_ascii=False,indent=2))
