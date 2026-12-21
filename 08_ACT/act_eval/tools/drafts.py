"""Produce unsigned, offline-only review inputs. No loader accepts these drafts."""
import argparse,gzip,sys,json,hashlib
from pathlib import Path
V=Path(__file__).resolve().parents[1]
APP=V if (V/"site_config.py").is_file() else V/"app"
sys.path.insert(0,str(APP))
import site_config as sc, geometry as gm
cli=argparse.ArgumentParser(description=__doc__)
cli.add_argument("--facts",type=Path,help="95 设备只读草稿")
cli.add_argument("--capture",type=Path,help="同工况一次完整采样 JSON 或 JSON.gz")
cli.add_argument("--output",type=Path,help="新建草稿目录")
args=cli.parse_args()
folder=args.output or V/('review95' if args.facts or args.capture else 'review')
folder.mkdir(parents=True,exist_ok=APP!=V and not (args.output or args.facts or args.capture))
def save(name,data):
    (folder/name).write_text(json.dumps(data,indent=2,ensure_ascii=False,allow_nan=False)+'\n')
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def read(p):return json.loads(p.read_bytes())
data=APP/'tests95'
ep=data/'episode_0095.json'
if sha(ep)!=sc.PULL95_SHA256:raise ValueError('第95条文件摘要错误')
e=read(ep)['collection_motion_at_start']
left=e['saved_left'];right=e['saved']
sc.require_pair(left,right)
if right['target']==right['actual'] or left!=read(data/'left.json'):raise ValueError('目标或左臂保存文件不符')
save('pair95.review.json',dict(motion_authorized=False,approved=False,
    source_sha256=sha(ep),previous_right_sha256=sha(data/'saved_0096.json') if (data/'saved_0096.json').is_file() else None,left_sha256=sha(data/'left.json'),
    intended_right_file_content=right,reference_only=right['actual'],
    instruction='右侧整体对象待审。原目标、实测、主臂参考及时间不可互换。左侧不改，绝不自动应用。'))
rv=sc.RIGHT_PULL_REVISION
required=['drive_epoch','expires_unix_s','record_id']
d=dict(version=sc.EMPTY_GUARD,episode_sha256=sha(ep),boot_id=None)
for side in ('left','right'):
    d[side]=dict(**dict.fromkeys(required),approved=False,commands=[side+'_return'],witnesses=[None,None],
                 proofs=dict.fromkeys(['sweep','stop','leader_and_follower','attachments']),
                 **{k:[[None]*16 for _ in range(2)] for k in ('actual','published','leader')})
save('return95.draft.json',d)
from empty95_draft import draft95
doc=draft95()
l=doc["models"][rv]["policy"]["empty"]
# Only import observed facts. Never infer thresholds or approve a trace.
if args.facts:
    facts=read(args.facts)
    if (facts.get("kind")!="empty-trial-draft" or facts.get("motion_authorized") is not False
            or facts.get("revision")!=rv or facts.get("episode_sha256")!=sha(ep) or not facts.get("boot_id")):
        raise ValueError("设备草稿与模型或起姿不符")
    draft95(facts["hardware"])  # validate the measured geometry including tighter software limits
    timing=facts.get("live_report")
    if timing:
        if (timing["boot_id"]!=facts["boot_id"] or timing["revision"]!=rv or timing["graph_sha256"]!=sc.RIGHT_PULL_GRAPH
                or timing.get("source")!="live" or timing.get("input_route")!="camera_dispatch_joint_bridge"
                or timing.get("continuous_v6") is not True or not sc.covers_empty_segment(timing)):
            raise ValueError("时序与设备草稿不属于同次启动或同一版本")
        l["live_report"]=timing
        doc["evidence"]["现场30Hz时序"]=sha(args.facts)
        if timing.get("shadow_path"):print("同次影子记录可供复核",timing["shadow_path"])
    if args.capture:
        buf=args.capture.read_bytes()
        capture=json.loads(gzip.decompress(buf) if buf.startswith(b"\x1f\x8b") else buf)
        params=capture["parameters"]
        from preflight import master_idle
        from autoread.probe import NAMES
        a,b=(capture["controller_"+k] for k in ("before","after"))
        snapshots=[a,*capture.get("rest_checks",[]),b]
        rows=capture["ros"]
        if (not rows or capture["channels"]!=NAMES or capture["boot_id"]!=facts["boot_id"]
                or capture.get("diagnostic_only") or capture.get("warnings")
                or any(params.get(k+"_sha256")!=facts["device_files"][k] for k in ("urdf_path","joint_limits_path"))
                or any(params.get(k)!=v for k,v in facts["parameters"].items())
                or params.get("gripper_max_rad")!=-1.0472
                or any(capture["saved_starts"][k]["actual"]!=v["actual"]
                       or capture["saved_starts"][k].get("object_sha256")!=sc.canonical_hash(v)
                       for k,v in (("left",left),("right",right)))
                or any(not master_idle(x) or x.get("fault_bits")!=0 or x.get("state")!="RUNNING"
                       or x.get("feedback_fresh_for_control") is not True or x.get("modes")!=["FOLLOW","FOLLOW"] for x in snapshots)
                or any(not a.get(k) or a[k]!=x.get(k) for x in snapshots for k in ("leader_session_id","watchdog_session_id","applied_axes"))
                or any(x.get("fault_bits",0)!=0 or x.get("modes")!=[0,0] or x.get("drive_epoch")!=rows[-1]["drive_epoch"]
                       or x.get("velocity_unit")!="motor_rad_s" or not x.get("drive_frame","").startswith("act-v6/") for x in rows)):
            raise ValueError("采样故障、会话/设备变化或数据不完整，未并入草稿")
        previous=None
        for row in rows:
            fields=row["drive_frame"].split("/")
            if previous and any(t<u for t,u in zip(row["drive_sample_ns"],previous)):
                raise ValueError("驱动源时间倒退，拒绝合并")
            previous=row["drive_sample_ns"]
            drives=sc.drive_trace(fields)
            if (list(map(int,fields[1:7]))!=row["drive_sample_ns"]+row["modes"]+row["drive_epoch"]
                    or min(row["drive_epoch"]+row["drive_sample_ns"])<=0
                    or not 0<params["act_stop_kp_scale"]<1
                    or any(d["scale"]!=params["act_stop_kp_scale"] for d in drives)):
                raise ValueError("驱动采样、编号或停机刚度与记录不符")
        c=l["commissioning"]
        c.update(drive_epoch=rows[-1]["drive_epoch"],stop_kp_scale=params["act_stop_kp_scale"])
        torques=gm.finite([x["effort"] for x in rows],(len(rows),16))[:,[7,15]]
        save("observed95.json",dict(motion_authorized=False,diagnostic_only=True,
            capture_sha256=sha(args.capture),facts_sha256=sha(args.facts),frames=len(rows),
            grip_min_nm=torques.min(0).tolist(),grip_max_nm=torques.max(0).tolist()))
elif args.capture:
    raise ValueError("采样合并需要同工况设备草稿")
save('site.draft.json',doc)
sys.path.insert(0,str(V/'tools'))
from coverage_import import template
save('coverage95.template.json',template())
save('optional.review.json',dict(
    static_release=dict(approved=False,episode_sha256=sha(ep),trace_sha256=None,condition_sha256=None,
                        gap_min=[None]*16,gap_max=[None]*16,release_bound=[None]*16),
    j1_calibration=dict(approved=False,slow_motion_rejected=False,stationary_verified=False,
        independent_trace_sha256=None,condition_sha256=None,max_fraction=None,max_interval_ms=None)))
save('missing.json',dict(motion_authorized=False,unmeasured_policy_fields=[k for k,v in l.items() if v is None],
    joint_report_approved=False,missing_site=[k for k,v in doc["evidence"].items() if not v],
    missing_empty=[k for k,v in l["evidence"].items() if not v],evidence_hashes=list(sc.PROOFS),
    not_verified=['主臂释放与交接','附件质量重心与动态包络','同工况停止与防坠',
                  '465项装配和外部障碍覆盖','Jetson构建、开机、双人签核','真实新协议反馈与回执']))
print('Unsigned review artifacts only.')
