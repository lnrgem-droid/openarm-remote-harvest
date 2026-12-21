"""Site-owned, revision-specific commissioning records, independent of model imports."""
import hashlib
import json
import math
from pathlib import Path
import stat
import time

import numpy as np

from geometry import Scene, finite

CONFIG = Path("/etc/openarm-act/site.json")
RIGHT_PULL_REVISION = "14f960993fe901b820057d759c26d56f33467cf1f3502a62fa5f58abe7eaa935"
RIGHT_PULL_GRAPH = "10448dab4968ca6773eb3698aaefa2c231f753253bc91464ef51fa775d7cd8ff"
EMPTY_GUARD = "right-pull-1s-3mm-v6.3-ep0095"
# episode_0095 / collection_motion_at_start.saved.actual. Arm radians,
# gripper OPEN fraction converted once from the archive's -1.0472 rad scale.
# Never use this measurement as an actuator command.
PULL95_SHA256 = "e18edcae0f608ceaf0d966ef235069b286393a3873a803989c269b0ac7d2d9ed"
PULL95_STATE = (-1.236171511406118, 0.013160906385900617, 0.05970092317082454, 1.7843518730449368, 0.07763027389944277, 0.07953765163652982, 1.066414892805371, 0.19944410065988669)



# Pinned to the verified model release and schema-2 archive, not site-editable.
STATE_MIN = (0.1463, -1.4406, -0.8116, 2.3909, -1.5528, -0.7757, -0.3565, 0.0679, -1.3861, -0.0063, 0.0059, 1.3479, -0.1135, -0.0273, -0.0048, 0.0279)
STATE_MAX = (1.3823, -0.3038, 0.1715, 2.4252, -0.5659, -0.4152, 1.4612, 0.0905, -0.186, 0.2478, 0.3626, 2.0563, 0.2977, 0.4381, 1.4963, 0.9622)
ACTION_MIN = (0.1383, -1.4559, -0.8024, 2.4134, -1.5585, -0.783, -0.358, 0.0665, -1.3994, -0.012, -0.0006, 1.3499, -0.1101, -0.0345, 0.0444, 0.0089)
ACTION_MAX = (1.3899, -0.297, 0.1642, 2.4351, -0.5777, -0.4152, 1.4597, 0.0767, -0.1547, 0.2604, 0.4004, 2.133, 0.3195, 0.3874, 1.5784, 1.0)
START_STATE_MEDIAN = (0.1493, -0.3042, -0.3389, 2.405, -1.5341, -0.7723, 1.3933, 0.0683, -1.2251, 0.0132, 0.078, 1.7885, 0.0784, 0.0891, 1.0637, 0.2002)
START_STATE_MIN = (0.1463, -1.4406, -0.8116, 2.3909, -1.5524, -0.7753, -0.3565, 0.0679, -1.2549, -0.0059, 0.0418, 1.7134, 0.0723, 0.0669, 1.0615, 0.0279)
START_STATE_MAX = (1.3823, -0.3042, 0.1715, 2.4252, -0.5659, -0.4152, 1.4612, 0.0905, -1.211, 0.0246, 0.0784, 1.7893, 0.0902, 0.0963, 1.1015, 0.2115)
SAVED_HASHES = ('0881833770329a6135d0cbe8e2192f9e50c3531236d6a580f8aa378c866117cc', '17511892e187631d1f8494c2e82c9641b7207a501d2d09b178d3161b0cd6d66c')
LEFT95_STATE = (0.13790341039139342, -0.3206301976043342, -0.3500038147554747, 2.414168001831083, -1.5413519493400472, -0.768101014724957, 1.4604791332875564, 0.06830277419859075)


def canonical_hash(data):
    return hashlib.sha256(json.dumps(data, sort_keys=True, separators=(",", ":"), allow_nan=False).encode()).hexdigest()


def require_pair(left, right):
    if (canonical_hash(left), canonical_hash(right)) != SAVED_HASHES:
        raise ValueError("双臂保存位与第 95 条原件不符，禁止回退或以实测值代替目标")


def model_start(right, source, median=START_STATE_MEDIAN, low=START_STATE_MIN, high=START_STATE_MAX):
    a=finite(right,(8,))
    centre=finite(median,(16,))[8:15]
    if (np.any((a[:7]<centre-.05)|(a[:7]>centre+.05))
            or not low[15]<=a[7]<=high[15]):
        raise ValueError(source+"不满足训练中位数 ±0.05 rad 或起始夹爪范围")


def model_range(q, target=None):
    q=finite(q,(16,))
    if (np.any(q<np.asarray(STATE_MIN)-.1) or np.any(q>np.asarray(STATE_MAX)+.1)
            or np.any((q[[7,15]]<0)|(q[[7,15]]>1))):
        raise ValueError("实测超出训练或夹爪物理范围")
    if target is not None:
        x=finite(target,(7,))
        if np.any(x<np.asarray(ACTION_MIN[8:15])-.05) or np.any(x>np.asarray(ACTION_MAX[8:15])+.05):
            raise ValueError("右臂目标超出模型范围")


def positive(x,name):
    if type(x) not in (int,float) or not math.isfinite(x) or x<=0:
        raise ValueError("缺少已核定的正值 "+name)
    return x


def is_digest(x):
    return type(x) is str and len(x)==64 and len(set(x))>1 and all(a in '0123456789abcdef' for a in x)


def mixed_exceeds(delta,limits,arm_key):
    d=np.abs(finite(delta,(16,)))
    tol=np.full(16,limits[arm_key],dtype=float)
    if limits.get('_v6'):
        tol[[7,15]]=limits['handover_grip_fraction' if arm_key=='handover_rad' else 'grip_fraction']
    return bool(np.any(d>tol))


def risk_reserve(q, old, limits, budget):
    # Target minus feedback. Mixed vector: radians and normalized opening.
    # Absence of a certified release envelope retains the original full L1 charge.
    if not np.isfinite(budget) or budget<=0:raise ValueError("交接预算无效")
    e=finite(old,(16,))-finite(q,(16,))
    record=limits.get('static_release')
    if record is None:
        return np.abs(e)
    if not isinstance(record,dict) or any(k not in record for k in ("gap_min","gap_max","release_bound")):
        raise ValueError("缺静差与切换释放实测区间")
    lo,hi,release=[finite(record[k],(16,)) for k in ('gap_min','gap_max','release_bound')]
    if (record.get('episode_sha256')!=PULL95_SHA256 or record.get('approved') is not True
            or not is_digest(record.get('trace_sha256')) or not is_digest(record.get('condition_sha256'))
            or record['condition_sha256']!=limits['commissioning']['condition_sha256']
            or np.any(lo>=hi) or np.any(release<=0) or np.any(e<lo) or np.any(e>hi)
            or mixed_exceeds(np.maximum(abs(lo),abs(hi)),limits,'handover_rad')
            or np.max(release[:7])>np.deg2rad(.2) or np.max(release[[7,15]])>.01
            or release[8:15].sum()>=budget):
        raise ValueError("静差或释放风险不在已核定区间")
    return release


def transfer_allowance(q,old,l,budget):
    """Separate absolute tracking limits from the one-time switch reserve."""
    gap=abs(finite(old,(16,))-finite(q,(16,)))
    handover=positive(l.get("handover_rad"),"handover_rad")
    grip=positive(l.get("handover_grip_fraction",handover),"handover_grip_fraction")
    problems=[]
    for offset,side in [(0,"左"),(8,"右")]:
        for j,v in enumerate(gap[offset:offset+7]):
            if v>handover:
                problems.append(f"{side}J{j+1}差{np.degrees(v):.3f}°")
    reserve=risk_reserve(q,old,l,budget)
    if np.max(reserve[:7])>np.deg2rad(.2):
        problems.append("左臂保持偏差")
    if np.max(reserve[[7,15]])>.01 or np.max(gap[[7,15]])>grip:
        problems.append("夹爪保持偏差")
    used=float(reserve[8:15].sum())
    if used>=budget:
        problems.append(f"切换预留{np.degrees(used):.3f}°，预算{np.degrees(budget):.3f}°")
        if l.get("static_release") is None:
            problems.append("缺同工况释放上界，按全差预留")
    if problems:
        raise ValueError("限动空载交接拒绝，"+"、".join(problems))
    return budget-used


# One full 1 s empty segment at ACT's 30 Hz, including the initial sample.
# Longer 300-frame profiling remains available as a soak diagnostic.
EMPTY_INTERVALS = 30


def covers_empty_segment(t):
    """Require elapsed time as well as the nominal 30 intervals. No clock mixing."""
    spans=t.get("camera_span_us")
    elapsed=t.get("sample_span_ns")
    return (type(elapsed) is int and elapsed>=1_000_000_000
            and isinstance(spans,dict) and set(spans)=={"left_wrist","right_wrist","chest"}
            and all(type(v) is int and v>=1_000_000 for v in spans.values()))


def check_live_timing(t, l):
    clocks=t.get('camera_device_max_gap_us')
    def metric(name):
        value=t.get("metrics",{}).get(name,{}).get("max")
        if type(value) not in (int,float) or not math.isfinite(value):
            raise ValueError("时序缺少有限峰值 "+name)
        return value
    if (type(t.get('camera_device_intervals')) is not int or type(t.get("frames")) is not int
            or t["camera_device_intervals"]!=t["frames"]-1
            or not isinstance(clocks,dict) or set(clocks)!={'chest','left_wrist','right_wrist'}
            or any(type(v) is not int or not 0<v<50000 for v in clocks.values())
            or t.get('camera_device_discontinuities')!=dict.fromkeys(clocks,0)):
        raise ValueError('相机设备时钟不完整或存在断帧')
    if (t["frames"]<=EMPTY_INTERVALS or not covers_empty_segment(t)
            or type(t.get("requested")) is not int or t.get("requested")!=t["frames"]
            or t.get("source")!="live" or t.get("revision")!=RIGHT_PULL_REVISION
            or t.get("policy_inputs_passed") is not True
            or not 0<=metric("state_age_ms")<=50
            or not 0<=metric("camera_joint_gap_ms")<=100
            or t.get("input_route")!="camera_dispatch_joint_bridge"
            or type(t.get("rejected_input_samples")) is not int or t.get("rejected_input_samples")!=0 or t.get("continuous_v6") is not True
            or t.get("camera_sequence_gaps")!={"left_wrist":0,"right_wrist":0,"chest":0}
            or t.get("graph_sha256")!=RIGHT_PULL_GRAPH or t.get("reason")
            or not 0<=metric("predict_ms")<100
            or not 0<=metric("jitter_ms")<=1000*positive(l.get("jitter_s"),"jitter_s")
            or not 0<=metric("output_age_ms")<100):
        raise ValueError("空载需连续覆盖 1 秒且至少 30 个间隔，检查三相机、配对、时序与推理看门狗")


# Return sweeps belong to verify_return. A document preflight is not physical evidence.
PROOFS=('standstill','effort','tracking','stop','payload','watchdogs','cameras',
        'shadow','wiring','estop_fall','handover')
def binding(l,site):
    settings={k:v for k,v in l.items() if k!="commissioning"}
    if settings.get('rest_rad') in (None,""):settings['rest_rad']=0.0
    settings['commissioning']={k:v for k,v in l['commissioning'].items() if k!='settings_sha256'}
    return canonical_hash([settings,{k:site.get(k) for k in
        ('empty_trial_report','witnesses','valid_until_unix_s','evidence','scene')}])


def grip_bands(l):
    """Bounds in signed motor N m, left then right. Never subtract a holding torque."""
    c=l['commissioning']
    g=c.get('gripper_empty')
    if (not isinstance(g,dict) or g.get('condition_sha256')!=c.get('condition_sha256')
            or not is_digest(g.get('condition_sha256')) or not is_digest(g.get('trace_sha256'))
            or g['trace_sha256']!=c.get('proofs',{}).get('effort')):
        raise ValueError('夹爪空载标定未绑定本次工况与力矩证据')
    def pair(k):
        v=g.get(k)
        if not isinstance(v,list) or len(v)!=2 or any(type(x) not in (float,int) for x in v):
            raise ValueError('缺少左右夹爪实测值 '+k)
        return finite(v,(2,))
    a,b=pair('empty_min_nm'),pair('empty_max_nm')
    d=pair('uncertainty_nm')
    low,high=a-d,b+d
    safety=finite(l['effort_abs_max'],(16,))[[7,15]]
    # u is the worst one-sided error for either measurement. The reference
    # responses closest to empty must still be distinguishable after error.
    if np.any((a>b)|(d<=0)|(low>=high)|(low < -safety)|(high>safety)|
              (pair('lower_challenge_max_nm')+d>=low)|(pair('upper_challenge_min_nm')-d<=high)):
        raise ValueError('夹爪空载与受力区间不可分或超过独立绝对上限')
    return low,high


def effort_violation(values,l):
    """Used by the tail, every incoming packet, preparation and hold."""
    e=np.asarray(values,dtype=float)
    if e.ndim not in (1,2) or e.shape[-1]!=16 or e.size==0 or not np.isfinite(e).all():
        return '力矩反馈缺失或无效'
    cap=finite(l['effort_abs_max'],(16,))
    bad=np.any(np.abs(e.reshape(-1,16))>cap,axis=0)
    if bad.any():
        names=[('左' if k<8 else '右')+('夹爪' if k%8==7 else 'J'+str(k%8+1)) for k in np.flatnonzero(bad)]
        return '反馈力矩绝对值越限 '+','.join(names)
    if l.get('_v6') or (l.get('commissioning') or {}).get('version')==EMPTY_GUARD:
        low,high=grip_bands(l)
        grips=e.reshape(-1,16)[:,[7,15]]
        out=np.any((grips<low)|(grips>high),axis=0)
        if out.any():
            return '夹爪有符号力矩脱离空载标定带 '+','.join(k for k,z in zip(('左','右'),out) if z)
    return None


START95_RULE = "ep0095-certified-cell-and-training-median"


def start95_box(cell):
    """Intersect the approved right-arm cell with README 6.4. No pose is generated."""
    center=finite(START_STATE_MEDIAN,(16,))[8:15]
    low=np.maximum(finite(cell["low"],(16,))[8:15],center-.05)
    high=np.minimum(finite(cell["high"],(16,))[8:15],center+.05)
    q=finite(PULL95_STATE,(8,))[:7]
    if np.any((low>q)|(high<q)):
        raise ValueError("验收域未覆盖第95条右臂实测起点")
    return low.tolist(),high.tolist()


def validate_v6(l,site,scene):
    if "_start95_box" in l or "_v6" in l:
        raise ValueError("配置含内部派生字段")
    if max(l['tracking_rad'])>.18:
        raise ValueError("右拉跟随阈值高于原说明 0.18 rad")
    if not 0<positive(l.get('handover_grip_fraction'),'夹爪交接开度')<=l['grip_fraction']<=1:
        raise ValueError('夹爪交接幅度超过核定开度容差')
    check_live_timing(l['live_report'],l)
    c=l.get("commissioning",{})
    epochs=c.get("drive_epoch")
    if not isinstance(epochs,list) or len(epochs)!=2 or any(type(i)!=int or i<=0 for i in epochs):
        raise ValueError('缺少本次双侧驱动编号')
    if (c.get("version")!=EMPTY_GUARD or c.get("episode_sha256")!=PULL95_SHA256
            or not is_digest(c.get("condition_sha256")) or c.get("scene_sha256")!=canonical_hash(site['scene'])
            or any(not is_digest(c.get("proofs",{}).get(k)) for k in PROOFS)
            or not 0<positive(c.get('stop_kp_scale'),'停止刚度比例')<1
            or c.get('approved') is not True):
        raise ValueError("第95条空载实证、工况、场景版本或停止参数未核定")
    if (len({s.strip().casefold() for s in site["witnesses"]})!=2
            or not _reference(site.get("empty_trial_report",{}).get("record_id"))
            or site["empty_trial_report"].get("approved") is not True):
        raise ValueError("缺联合验收编号或双人签核")
    if c.get("settings_sha256")!=binding(l,site):
        raise ValueError("验收后策略参数或证据已更换")
    for key,n in [('drive_torque_abs_nm',14),('switch_feedforward_nm',14),('grip_rest_span',2)]:
        if np.any(finite(c[key],(n,))<=0):
            raise ValueError('反馈或交接上限未核定 '+key)
    grip_bands(l)
    if l.get('j1_calibration') is not None:
        j1_proof(l)
    if not 0<l['rest_rad_s']<=.01485 or l['feedback_age_s']>1/30:
        raise ValueError("速度标定或采样年龄超限")
    if scene.frame!='openarm_body_link0':
        raise ValueError('工作区基座坐标系不符')
    scene.validate_cell(l)
    report=site["empty_trial_report"]
    box=None
    if "right_start_rule" in report:
        if report["right_start_rule"]!=START95_RULE or not scoped_report(site,RIGHT_PULL_REVISION,l):
            raise ValueError("未核定右拉起点规则")
        # Requires certified whole-box coverage (including stops) and both 95 anchors.
        scene.in_cell(np.r_[LEFT95_STATE,PULL95_STATE],l)
        box=start95_box(l["geometry_cell"])
    return dict(l, _v6=True, _start95_box=box)


def check_pull95(right, limits, source):
    q = finite(right, (8,))
    delta = np.abs(q - PULL95_STATE)
    tol = finite([limits["pose_rad"], limits["grip_fraction"]], (2,))
    if np.any(tol < 0):
        raise ValueError("起姿容差无效")
    if limits.get("_v6") and limits.get("_start95_box") is not None:
        lo,hi=finite(limits["_start95_box"],(2,7))
        bad_axes=(q[:7]<lo)|(q[:7]>hi)
    else:
        bad_axes=delta[:7]>tol[0]
    bad = [f"J{i+1}" for i in np.flatnonzero(bad_axes)]
    if not 0 <= q[7] <= 1 or delta[7] > tol[1]:
        bad.append("夹爪")
    if bad:
        raise ValueError(f"{source}与右拉第 95 条起姿不符（{'、'.join(bad)}），未接管")


def empty_guard(revision, phase):
    return EMPTY_GUARD if revision == RIGHT_PULL_REVISION and phase == "empty" else None


def empty_budget(chain):
    # Sum of absolute joint increments times reach bounds the nominal tip
    # arc length. This does not bound braking, flexure or tracking errors.
    reach = float(chain.reach)
    if not math.isfinite(reach) or reach <= 0:
        raise ValueError("无法核实右臂设计臂展")
    return min(math.radians(1), .003 / reach)


def limited_delta(delta, allowance):
    delta = finite(delta, (7,))
    if not math.isfinite(allowance) or allowance < 0:
        raise ValueError("空载行程额度无效")
    length = float(np.abs(delta).sum())
    return delta if length <= allowance else delta * (allowance / length)

RIGHT_PULL_TRACKING = (.20,.05,.08,.22,.16,.23,.22)
POLICY_EVIDENCE = ("影子审查","夹爪力矩与方向","交接下沉及防坠","采集增益一致","连续策略看门狗")
LOADED_EVIDENCE = ("连续空载验收","带棒接触及停机承载")
EVIDENCE = ("双人空载验收","独立急停","停机承重及防坠","CAN失联保持","停距测量",
            "关节限位与全臂包络","障碍物与现场坐标","写端及驱动看门狗","现场30Hz时序")
SCALARS = ("total_rad","tool_m","speed_rad_s","step_rad","duration_s","pose_rad",
           "heartbeat_s","feedback_age_s","jitter_s","stop_distance_m",
           "clearance_margin_m","rest_rad_s","rest_rad","handover_rad","grip_fraction")
JOG_ONLY = ("settle_rad","target_age_s")

# A single report can cover these checks for one model's short empty trial.
# Existing independent CAN, timing and shadow reports still need their own references.
JOINT_GLOBAL = frozenset(EVIDENCE) - {"CAN失联保持", "现场30Hz时序"}
JOINT_POLICY = frozenset(POLICY_EVIDENCE) - {"影子审查"}


# Scope shown before approval. It is part of the authenticated settings.
EMPTY_SCOPE = tuple(k for k in EVIDENCE + POLICY_EVIDENCE if k in JOINT_GLOBAL | JOINT_POLICY)
FIXED_GRIP_RATES = ("grip_step","grip_speed_s")


def fixed_pull_trial(revision, phase, joint, limits):
    return (joint and revision==RIGHT_PULL_REVISION and phase=="empty"
            and isinstance(limits.get("commissioning"),dict)
            and limits["commissioning"].get("version")==EMPTY_GUARD)


def scoped_report(data,revision,empty):
    report=data["empty_trial_report"]
    if "covered_checks" not in report:
        return False
    keys=report["covered_checks"]
    if (not fixed_pull_trial(revision,"empty",True,empty)
            or report.get("revision")!=revision or report.get("approved") is not True
            or not isinstance(keys,list) or not all(type(k) is str for k in keys)
            or len(keys)!=len(EMPTY_SCOPE) or set(keys)!=set(EMPTY_SCOPE)):
        raise ValueError("右拉联合报告的核定范围不完整或版本不符")
    for records in (data["evidence"],empty.get("evidence",{})):
        if not isinstance(records,dict) or set(EMPTY_SCOPE).intersection(records):
            raise ValueError("联合结论不可覆盖或混入原逐项结果")
    return True


def check_tcp_workspace(limits):
    """Necessary static condition only. The writer also checks the swept path."""
    lo, hi = (finite(limits[k], (3,)) for k in ("tcp_min_m", "tcp_max_m"))
    if np.any(lo >= hi):
        raise ValueError("末端工作空间无效")
    for name in ("stop_distance_m","clearance_margin_m"):
        v=limits.get(name)
        if type(v) not in (int,float) or not math.isfinite(v) or v<=0:
            raise ValueError("停距或额外净空余量未核定："+name)
    pad = limits["stop_distance_m"] + limits["clearance_margin_m"]
    remaining = hi - lo - 2*pad
    bad = [f"{axis} 轴缺 {-span*1000:.2f} mm" for axis,span in zip("XYZ", remaining) if span <= 0]
    if bad:
        raise ValueError("末端工作区扣除两侧停距和净空余量后无可用范围，" + "、".join(bad))


def _reference(value):
    return isinstance(value, str) and bool(value.strip())


def _blank(value):
    return value is None or (isinstance(value, str) and not value.strip())


def _current_boot():
    return Path("/proc/sys/kernel/random/boot_id").read_text().strip()


def _check_records(records, required, grouped=()):
    for key in required:
        entry = records.get(key)
        if key in grouped:
            if not isinstance(entry, dict) or entry.get("approved") is not True:
                raise ValueError("空载联合验收未通过："+key)
        elif not _reference(entry):
            raise ValueError("缺少验收记录："+key)


class SiteParameters:
    _joint_revision = None

    def __init__(self, data):
        self.data = data
        joint = "empty_trial_report" in data
        until = data.get("valid_until_unix_s") if joint else data["valid_until_unix_s"]
        if not joint and _blank(until):
            raise ValueError("缺少现场验收有效期")
        self.until = None if _blank(until) else float(until)
        operators=data["witnesses"]
        if len(operators)!=2 or any(not isinstance(n,str) or not n.strip() for n in operators) or operators[0]==operators[1]:
            raise ValueError("需要两名不同的验收人员")
        self.models = data["models"]
        if joint:
            report = data["empty_trial_report"]
            if not isinstance(report, dict):
                raise ValueError("空载联合验收报告格式无效")
            if report.get("record_id") is not None and not isinstance(report["record_id"], str):
                raise ValueError("空载联合验收报告编号格式无效")
            rev = report.get("revision")
            if not _reference(rev) or rev not in self.models:
                raise ValueError("空载联合验收模型不匹配")
            if report.get("approved") is not True:
                raise ValueError("空载联合验收未签核")
            empty = self.models[rev].get("policy",{}).get("empty",{})
            if scoped_report(data,rev,empty):
                _check_records(data["evidence"],set(EVIDENCE)-JOINT_GLOBAL)
                _check_records(empty.get("evidence",{}),set(POLICY_EVIDENCE)-JOINT_POLICY)
            else:
                _check_records(data["evidence"], EVIDENCE, JOINT_GLOBAL)
                _check_records(empty.get("evidence",{}), POLICY_EVIDENCE, JOINT_POLICY)
            # A boot-scoped record must expire before the wizard can refresh its timing.
            if self.until is None and empty.get("live_report", {}).get("boot_id") != _current_boot():
                raise ValueError("空载短测记录仅适用于本次开机")
            self._joint_revision = rev
        else:
            _check_records(data["evidence"], EVIDENCE)
        self.valid()
        self.scene = Scene(data["scene"])

    def valid(self):
        if self.until is not None and (not math.isfinite(self.until) or time.time() >= self.until):
            raise ValueError("现场验收已过期")

    def limits(self, revision, phase=None, *, for_return=False):
        self.valid()
        joint = self._joint_revision is not None
        if joint and (phase != "empty" or revision != self._joint_revision or for_return):
            raise ValueError("联合报告仅适用于对应模型的空载短测")
        if revision not in self.models:
            raise ValueError("这个模型版本尚无现场点动验收")
        l = self.models[revision]
        if phase is not None:
            if phase not in ("empty","loaded") or phase not in l.get("policy",{}):
                raise ValueError("该模型缺少此阶段连续策略的独立现场验收")
            l=l["policy"][phase]
            required=POLICY_EVIDENCE + (LOADED_EVIDENCE if phase=="loaded" else ())
            if joint and scoped_report(self.data,revision,l):
                _check_records(self.data["evidence"],set(EVIDENCE)-JOINT_GLOBAL)
                required=tuple(k for k in required if k not in JOINT_POLICY)
            _check_records(l.get("evidence",{}), required, JOINT_POLICY if joint else ())
            if joint and l["duration_s"] > 5:
                raise ValueError("空载联合验收只支持最多 5 秒")
            fixed=fixed_pull_trial(revision,phase,joint,l) and not for_return
            for key in FIXED_GRIP_RATES+("grip_tracking","grip_seam"):
                if fixed and key in (*FIXED_GRIP_RATES,"grip_seam") and key not in l:
                    continue
                if type(l.get(key)) not in (int,float) or not 0<l[key]<=1:raise ValueError("无效夹爪阈值："+key)
            if l.get("grip_step",0)>.05 or l["duration_s"]>40:
                raise ValueError("连续策略步长或时限超限")
        # Only the fixed-target controller waits for arrival and expires a jog target.
        required_scalars = SCALARS + JOG_ONLY if phase is None else SCALARS
        exact_rest = joint and _blank(l.get("rest_rad"))
        for key in required_scalars:
            if key == "rest_rad" and exact_rest:
                continue
            value = l.get(key)
            if type(value) not in (float,int) or not math.isfinite(value) or value <= 0:
                raise ValueError("现场阈值缺失或无效："+key)
        if phase is not None:
            check_tcp_workspace(l)
            if revision==RIGHT_PULL_REVISION and phase=="empty":
                old=[[.08771317,-.15153227,.45037536],[.20809201,-.14407094,.50975745]]
                if np.allclose([l["tcp_min_m"],l["tcp_max_m"]],old,rtol=0,atol=1e-5):
                    raise ValueError("不能用历史示教极值充当右拉现场边界")
        for k,n in (("tracking_rad",7),("prediction_jump_rad",7),("effort_abs_max",16)):
            if np.any(finite(l[k],(n,))<=0):
                raise ValueError("无效阈值："+k)
        tracking_cap=.25 if phase else .18
        if max(l["tracking_rad"])>tracking_cap or l["step_rad"]>.02 or l["heartbeat_s"]>.1 or l["feedback_age_s"]>1/30:
            raise ValueError("现场阈值超过程序硬上限")
        timing=l["live_report"]
        boot = _current_boot()
        if (timing["revision"]!=revision or timing["source"]!="live"
                or (not empty_guard(revision,phase) and timing["frames"]<300) or timing["boot_id"]!=boot
                or not 0<=timing["golden_max_error"]<.005):
            raise ValueError("本次启动的现场时序报告未通过")
        m=timing["metrics"]
        if phase is None:
            if (timing["passed"] is not True or not 0<=m["output_age_ms"]["max"]<=1000/30
                    or not 0<=m["jitter_ms"]["max"]<=l["jitter_s"]*1000):
                raise ValueError("单次点动端到端时序未通过")
        elif not empty_guard(revision,phase) and (timing.get("policy_inputs_passed") is not True or not 0<=m["state_age_ms"]["max"]<=50
                or not 0<=m["camera_joint_gap_ms"]["max"]<=100 or not 0<=m["predict_ms"]["p95"]<=100):
            raise ValueError("本次启动连续策略输入时序未通过")
        # Without a measured tolerance the follower must see identical positions
        # throughout its rest window. Keep the source record untouched.
        l=dict(l,rest_rad=0.0) if exact_rest else l
        if empty_guard(revision,phase):
            return validate_v6(l,self.data,self.scene)
        return l


class Commission(SiteParameters):
    def __init__(self):
        try:
            st = CONFIG.stat()
        except FileNotFoundError as exc:
            raise ValueError("缺少现场验收记录 /etc/openarm-act/site.json（急停、防坠、停距和控制权交接）") from exc
        if st.st_uid or st.st_mode & 0o022 or not stat.S_ISREG(st.st_mode):
            raise ValueError("现场记录须由系统管理员管理")
        if CONFIG.is_symlink() or CONFIG.parent.stat().st_uid or CONFIG.parent.stat().st_mode & 0o022:
            raise ValueError("现场验收目录权限无效")
        self.identity=(st.st_ino,st.st_mtime_ns,st.st_ctime_ns)
        raw = CONFIG.read_bytes()
        self.digest = hashlib.sha256(raw).hexdigest()
        super().__init__(json.loads(raw))
        # A non-joint file may cover unrelated models. Validate the 95 evidence
        # only for this motion. Preload a dedicated short-trial file at status.
        if self._joint_revision==RIGHT_PULL_REVISION:
            self.limits(RIGHT_PULL_REVISION,"empty")

    def limits(self,revision,phase=None,*,for_return=False):
        if for_return or not empty_guard(revision,phase):
            return super().limits(revision,phase,for_return=for_return)
        if not hasattr(self,"_verified_empty"):
            validated=super().limits(revision,phase)
            l=validated
            c=l['commissioning']
            evidence={c['condition_sha256'], *(c['proofs'][k] for k in PROOFS)}
            evidence.update(row['source_sha256'] for row in l['geometry_cell']['pairs'].values())
            if l.get('static_release'):evidence.add(l['static_release']['trace_sha256'])
            if l.get('j1_calibration'):evidence.add(l['j1_calibration']['independent_trace_sha256'])
            for digest in evidence:evidence_file(digest,CONFIG.parent/'evidence')
            self.valid()
            self._verified_empty=validated

        self.valid()
        if self._verified_empty['live_report']['boot_id']!=_current_boot():
            raise ValueError('现场报告与本次开机不符')
        return dict(self._verified_empty)

    def valid(self):
        st=CONFIG.stat()
        if self.identity!=(st.st_ino,st.st_mtime_ns,st.st_ctime_ns):
            raise ValueError("现场验收记录已更换，请重新连接")
        super().valid()


def drive_trace(fields):
    if len(fields)!=9 or fields[0]!='act-v6':
        raise ValueError('缺v6驱动原始数据')
    out=[]
    for arm in fields[7:]:
        vals=arm.split(',')
        if len(vals)!=35 or vals[1] not in ('0','1') or vals[2] not in ('0','1'):
            raise ValueError('驱动向量不完整')
        x=finite(vals[3:],(32,))
        if int(vals[0])<0 or not 0<=x[3]<=1:
            raise ValueError('驱动回执无效')
        out.append(dict(source=int(vals[0]),verified=vals[1]=='1',assist=vals[2]=='1',
                        scale=float(x[0]),motor_q=float(x[1]),motor_dq=float(x[2]),
                        grip=float(x[3]),axes=x[4:].reshape(7,4).tolist()))
    return out


def rest_window(history,limits,now,cutoff=0):
    """Drive monotonic time only. Latest common tail; no median, clipping or filling."""
    c=limits['commissioning']
    age=positive(limits['feedback_age_s'],'驱动年龄')*1e9
    if not history or type(now)!=int or not 0<=now-min(history[-1][0])<=age:
        raise ValueError('停稳反馈过期或缺失')
    end=min(history[-1][0])
    newer=None
    rows=[]
    for item in reversed(history):
        t,rx,q,v,e,tr=item
        if (len(t)!=2 or any(type(a)!=int or a<=0 for a in t) or type(rx)!=int
                or min(t)<cutoff or not max(t)<=rx<=now or rx-min(t)>age):
            raise ValueError('双侧源时间过期、超前或跨会话')
        if newer is not None:
            if not 0<newer[1]-rx<=age:
                raise ValueError('接收间断或倒退')
            for i,(a,b) in enumerate(zip(t,newer[0])):
                if not 0<=b-a<=age:
                    raise ValueError('驱动间断或倒退')
                if a==b:
                    sl=slice(i*8,i*8+8)
                    if any(not np.array_equal(item[k][sl],newer[k][sl]) for k in (2,3,4)):
                        raise ValueError('同一驱动采样值冲突')
        newer=item
        rows.append(item)
        if end-max(t)>=500_000_000:
            break
    else:
        raise ValueError('双侧共同采样时间不足 500 ms')
    q,v,e=(finite([x[i] for x in rows],(len(rows),16)) for i in (2,3,4))
    if any(len(x[-1])!=2 or any(a['scale']!=c['stop_kp_scale'] for a in x[-1]) for x in rows):
        raise ValueError('停机参数变化')
    excess=effort_violation(e,limits)
    if excess:raise ValueError('停稳窗口'+excess)
    torque=finite([[j[3] for a in x[-1] for j in a['axes']] for x in rows],(len(rows),14))
    if np.any(abs(torque)>finite(c['drive_torque_abs_nm'],(14,))):
        raise ValueError('停稳窗口原始力矩超限')
    # Calibrated motor rad/s. ROS finger velocity in m/s is checked at the source.
    central=np.array([45,45,20,20,50,50,50,50]*2)/4095
    if not 0<positive(limits['rest_rad_s'],'停稳速度')<=.01485:
        raise ValueError('停稳速度配置越界')
    bad=(abs(v)>limits['rest_rad_s'])|(abs(abs(v)-central)>1e-10)
    if bad.any():
        calibrated_j1(rows,limits,q,v,bad,central)
    span=np.ptp(q,axis=0)
    tol=np.full(16,limits['rest_rad'],dtype=float)
    tol[[7,15]]=c['grip_rest_span']
    if np.any(span>tol):
        raise ValueError('停稳位置全窗极差超限')
    # Even within a calibrated jitter band a persistent one-direction change is drift.
    dq=np.diff(q,axis=0)
    if np.any((span>0)&((dq.min(0)>=0)|(dq.max(0)<=0))):
        raise ValueError('停稳窗口存在单向漂移')
    return dict(window_ms=(end-max(t))/1e6,sample_ns=end,rows=len(rows),
                peak_speed_rad_s=float(abs(v).max()),peak_span=span.tolist(),
                right_j1_isolated_count=len({r[0][1] for i,r in enumerate(rows) if bad[i,8]}),
                grip_min_nm=e[:,[7,15]].min(0).tolist(),grip_max_nm=e[:,[7,15]].max(0).tolist())


def evidence_file(digest, folder):
    if not is_digest(digest):
        raise ValueError("未提供证据文件摘要")
    f=folder/digest
    for path in (folder,f):
        st=path.lstat()
        if (path.is_symlink() or st.st_uid or st.st_mode&0o022 or
                (not stat.S_ISREG(st.st_mode) if path==f else not stat.S_ISDIR(st.st_mode))):
            raise ValueError("证据文件权限不合格")
    h=hashlib.sha256()
    with f.open('rb') as src:
        for block in iter(lambda:src.read(1048576),b''):
            h.update(block)
    if h.hexdigest()!=digest:
        raise ValueError("证据文件摘要不符")


def verify_return(node,cmd,request,now):
    """Commission the saved-return trajectory separately, before ACT can be commissioned."""
    f=CONFIG.with_name('return95.json')
    for path in (f.parent,f):
        st=path.lstat()
        if st.st_uid or st.st_mode&0o022 or path.is_symlink():
            raise ValueError('回位验收权限异常')
    if not stat.S_ISREG(st.st_mode):raise ValueError('回位验收文件异常')
    doc=json.loads(f.read_bytes())
    if cmd=='resume_after_saved_return':
        side=(node.collection.saved_return_timeout or {}).get('side')
    else:side=cmd.split('_')[0]
    if side not in ('left','right'):raise ValueError("缺回位侧别")
    proof=doc[side]
    if (doc.get('episode_sha256')!=PULL95_SHA256 or doc.get('boot_id')!=_current_boot()
            or doc.get('version')!=EMPTY_GUARD or proof.get('approved') is not True
            or not _reference(proof.get('record_id')) or cmd not in proof['commands']
            or not 0<positive(proof['expires_unix_s'],'回位有效期')-time.time()
            or len({s.strip().casefold() for s in proof['witnesses'] if _reference(s)})!=2):
        raise ValueError('缺本次开机的双人回位扫掠和停止验收')
    if (not node.act.driver_ok or node.act.telemetry is None or node.act.modes!=(0,0)
            or list(node.act.driver_epoch)!=proof['drive_epoch']
            or node.stop_intent or not node.latest_action):
        raise ValueError("回位驱动或反馈无效")
    for key in ('sweep','stop','leader_and_follower','attachments'):
        evidence_file(proof['proofs'][key],f.parent/'evidence')
    # Start-domain proof is in motor rad for both grippers, as in collection_motion.
    for k,values in [('actual',node.positions),('published',node.applied_axes),('leader',node.latest_action.axes)]:
        lo,hi=finite(proof[k],(2,16))
        v=finite(values,(16,))
        if np.any(lo>hi) or np.any(v<lo) or np.any(v>hi):
            raise ValueError("起点不在本次回位已核定起点域 "+k)
    if not 0<=time.monotonic_ns()-node.act.sample_ns<=33_333_333:
        raise ValueError('回位核对期间反馈过期')

def j1_proof(l):
    proof=l.get('j1_calibration')
    if (not isinstance(proof,dict)
            or proof.get('approved') is not True
            or not is_digest(proof.get('independent_trace_sha256'))
            or proof.get('condition_sha256')!=l['commissioning']['condition_sha256']
            or proof.get('slow_motion_rejected') is not True
            or proof.get('stationary_verified') is not True):
        raise ValueError('停稳速度越限或并非已标定中心码')
    cap=positive(proof.get('max_fraction'),'右J1异常码占比')
    dt=positive(proof.get('max_interval_ms'),'右J1采样间隔')*1e6
    if cap>=.5 or dt>l['feedback_age_s']*1e9:
        raise ValueError('右J1标定边界无效')
    return cap,dt


def calibrated_j1(rows,l,q,v,bad,central):
    # No other channel can be rescued by a J1 calibration.
    if set(np.nonzero(bad)[1])!={8}:
        raise ValueError('停稳速度越限或并非已标定中心码')
    cap,dt=j1_proof(l)
    pos_lsb=25/65535
    span=np.ptp(q[:,8])
    if (span>pos_lsb+1e-10 or span>l['rest_rad']
            or not np.allclose(v[bad[:,8],8],-3*central[8],atol=1e-10,rtol=0)):
        raise ValueError('右J1超出核定编码或位置范围')
    # Only isolated, bracketed code 2046. Reject an unresolved tail and runs.
    codes={r[0][1]:bool(bad[i,8]) for i,r in enumerate(rows)}
    it=list(codes.values())
    if (it[0] or it[-1] or sum(it)/len(it)>cap or any(a and b for a,b in zip(it,it[1:]))
            or np.max(-np.diff(list(codes)))>dt):
        raise ValueError('右J1异常码持续、未闭合或超频')
