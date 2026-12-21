"""Interactive, read-only device discovery and offline preparation of an empty-trial site file."""
import argparse
import datetime
import fcntl
import hashlib
import json
import math
import os
from pathlib import Path
import sys
import tempfile
import time
import xml.etree.ElementTree as ET

import yaml

from registry import LIBRARY, graph_path, open_release, sha256
from site_config import (CONFIG, Commission, EVIDENCE, SiteParameters, POLICY_EVIDENCE, LOADED_EVIDENCE,
                         RIGHT_PULL_REVISION, RIGHT_PULL_TRACKING)

# Sources are taken from the running follower, never from an arbitrary installed overlay.
def driver_parameters(proc=Path("/proc")):
    matches = []
    for path in proc.glob("[0-9]*/cmdline"):
        try:
            args = os.fsdecode(path.read_bytes()).split("\0")
        except (FileNotFoundError, PermissionError, ProcessLookupError):
            continue
        if Path(args[0]).name == "openarm_gravity_pd_node" and "__node:=follower_gravity_pd" in args:
            matches.append(args)
    if len(matches) != 1:
        raise ValueError("请确认当前从臂跟随器可读取。发现的 follower_gravity_pd 进程数为 " + str(len(matches)))
    args, values = matches[0], {}
    for i, arg in enumerate(args):
        if arg == "--params-file":
            for scope, node in yaml.safe_load(Path(args[i+1]).read_text()).items():
                if scope in ("/**", "follower_gravity_pd", "/follower_gravity_pd"):
                    values.update(node["ros__parameters"])
        if arg in ("-p", "--param"):
            name, value = args[i+1].split(":=", 1)
            values[name] = yaml.safe_load(value)
    return values


def triplet(text):
    v = [float(n) for n in text.split()]
    if len(v) != 3 or not all(map(math.isfinite, v)):
        raise ValueError("URDF 三维参数无效")
    return v


def hardware(params):
    if not all(params.get("enable_"+side) is True for side in ("left","right")):
        raise ValueError("未发现双侧均启用的从臂配置")
    urdf = Path(params["urdf_path"])
    limits = Path(params["joint_limits_path"])
    print("从臂启动参数引用的设备文件", urdf, limits)
    joints = ET.parse(urdf).getroot().findall("joint")
    table = yaml.safe_load(limits.read_text())
    sides = {}
    for side in ("left","right"):
        prefix = "openarm_" + side + "_"
        arm = {key: [] for key in ("joint_xyz_m","joint_rpy_rad","joint_axis","lower_rad","upper_rad")}
        for i in range(1,8):
            joint, = [j for j in joints if j.get("name") == prefix+"joint"+str(i)]
            if (joint.get("type") != "revolute" or joint.find("parent").get("link") != prefix+"link"+str(i-1)
                    or joint.find("child").get("link") != prefix+"link"+str(i)):
                raise ValueError("URDF 关节链不匹配 " + joint.get("name"))
            origin = joint.find("origin")
            attrs = {} if origin is None else origin.attrib
            arm["joint_xyz_m"].append(triplet(attrs.get("xyz","0 0 0")))
            arm["joint_rpy_rad"].append(triplet(attrs.get("rpy","0 0 0")))
            arm["joint_axis"].append(triplet(joint.find("axis").attrib["xyz"]))
            # Mirror and offset exactly as the V10 follower transforms its YAML limits.
            bound = table[f"joint{i}"]["limit"]
            sign = -1 if side=="left" and i==2 else 1
            offset = (-2.094396 if side=="left" else 0) if i==1 else 0
            if i==2:
                offset = sign*math.pi/2
            ends = [float(bound[k]) for k in ("lower","upper")]
            if not all(map(math.isfinite, ends)) or ends[0] >= ends[1]:
                raise ValueError("驱动关节限位无效")
            lo, hi = sorted(sign*x+offset for x in ends)
            urdf_limits = joint.find("limit").attrib
            model_lo, model_hi = (float(urdf_limits[k]) for k in ("lower","upper"))
            if not all(map(math.isfinite,(model_lo,model_hi))):
                raise ValueError("URDF 关节限位无效")
            lo, hi = max(lo,model_lo), min(hi,model_hi)
            if not math.isfinite(lo+hi) or lo >= hi:
                raise ValueError("URDF 与跟随器的关节限位不相容")
            arm["lower_rad"].append(lo)
            arm["upper_rad"].append(hi)
        sides[side] = arm
    return sides


def latest_report(logdir, revision, boot, metadata):
    latest = None
    for path in logdir.glob("*.jsonl"):
        with path.open() as src:
            for line in src:
                if '"timing"' not in line or '"metrics"' not in line:
                    continue
                try:
                    event = json.loads(line)
                except json.JSONDecodeError:
                    continue
                r = event.get("timing", {})
                if (event.get("type")=="done" and event.get("op")=="timing" and r.get("source")=="live"
                        and r.get("revision")==revision and r.get("boot_id")==boot
                        and (latest is None or r["measured_unix_s"] > latest["measured_unix_s"])):
                    latest = r
    if (not latest or latest.get("policy_inputs_passed") is not True or latest.get("frames",0)<300
            or any(latest.get(k) != metadata.get(k) for k in ("graph_sha256","provider"))
            or latest.get("gpu_io","default") != metadata.get("gpu_io","default")):
        raise ValueError("下一步：在验证窗口对当前模型点「现场时序检查」，完成 300 帧后再打开向导。")
    return latest


def atomic(path, data):
    with tempfile.NamedTemporaryFile("w", dir=path.parent, delete=False) as tmp:
        try:
            json.dump(data,tmp,ensure_ascii=False,indent=2,allow_nan=False)
            tmp.flush()
            os.fsync(tmp.fileno())
        except BaseException:
            Path(tmp.name).unlink(missing_ok=True)
            raise
    os.replace(tmp.name,path)


def numbers(raw, count):
    vals = [float(n) for n in raw.replace("，"," ").replace(","," ").split()]
    if len(vals)!=count or not all(map(math.isfinite,vals)):
        raise ValueError(f"请输入 {count} 个有限数值，用空格分开")
    return vals


def positive(raw):
    value, = numbers(raw,1)
    if value <= 0:
        raise ValueError("数值须大于零")
    return value


LABELS = {
    "clearance_margin_m":"实测净空余量（米）",
    "total_rad":"允许的关节总位移（rad）", "tool_m":"末端最大总位移（米）",
    "speed_rad_s":"关节速度上限（rad/s）", "step_rad":"单步角度上限（rad）",
    "duration_s":"本阶段单段时限（秒，最多 40）", "settle_rad":"跟随到位容差（rad）",
    "pose_rad":"起姿偏差上限（rad）", "rest_rad":"停稳位置容差（rad）",
    "rest_rad_s":"停稳速度容差（rad/s）", "handover_rad":"控制交接容差（rad）",
    "grip_fraction":"夹爪保持容差（0–1）", "heartbeat_s":"心跳时限（秒）",
    "target_age_s":"目标有效期（秒）", "feedback_age_s":"驱动反馈有效期（秒）",
    "jitter_s":"录三路视频时的步间抖动余量（秒；按影子记录最大步间隔减 1/30 秒核对）", "grip_step":"夹爪每步最大开度变化（0–1）",
    "grip_speed_s":"夹爪每秒最大开度变化（比例/秒）", "grip_tracking":"夹爪跟随误差（比例）",
    "grip_seam":"接管时夹爪目标与预览的容差（比例）"
}


def run(revision, reset=False, *, simple=False, stage="empty"):
    open_release(revision)
    base = LIBRARY.parent
    graph = graph_path(base/"graphs",revision)
    meta = json.loads(graph.with_suffix(".json").read_text())
    if meta["revision"] != revision or sha256(graph) != meta["graph_sha256"]:
        raise ValueError("模型图摘要不匹配")
    boot = Path("/proc/sys/kernel/random/boot_id").read_text().strip()
    params = driver_parameters()
    arms = hardware(params)
    print("双臂 14 个关节的设备几何和硬限位读取成功。")
    for field in ("left_arm_can","right_arm_can","kp","kd","left_kp","left_kd","max_joint_vel",
                  "left_velocity_feedback_scale","right_velocity_feedback_scale"):
        if field in params:
            print(field, params[field])
    report = latest_report(base/"logs",revision,boot,meta)
    # Fingerprint the launch values (including gains), but not ephemeral filenames.
    identity = dict(params)
    for k in ("urdf_path","joint_limits_path"):
        identity[k] = sha256(Path(params[k]))
    key = hashlib.sha256(json.dumps([Path("/etc/machine-id").read_text().strip(),revision,identity,meta["graph_sha256"]],sort_keys=True).encode()).hexdigest()
    folder = base/"site-setup"/key
    if stage=="loaded":
        folder=folder/"loaded"
    folder.mkdir(mode=0o700,parents=True,exist_ok=True)
    with (folder/"lock").open("a") as lock:
        fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
        prepare(folder,revision,arms,report,reset,simple=simple,stage=stage)


def prepare(folder, revision, arms, report, reset, *, simple=False, stage="empty"):
    label_stage={"empty":"空载","loaded":"带棒"}[stage]
    progress = folder/"answers.json"
    # Never replace existing motion settings or extend another model's approval.
    if CONFIG.exists():
        commissioned = Commission()
        original = json.loads(CONFIG.read_text())
        commissioned.valid()
    else:
        original = {}
    source_hash = hashlib.sha256(json.dumps(original,sort_keys=True).encode()).hexdigest()
    saved = json.loads(progress.read_text()) if progress.exists() and not reset else {}
    if saved and saved["base"] != source_hash:
        raise ValueError("原现场配置已变化，请用 --reset 重新核对")
    answers = saved.get("answers",{})
    if reset:
        atomic(progress,dict(base=source_hash,answers={}))
    def ask(key, label, parse=str):
        if key in answers:
            return answers[key]
        while True:
            raw = input(label+"（回车保存并退出）\n> ").strip()
            if not raw:
                raise EOFError
            try:
                value = parse(raw)
            except ValueError as e:
                print(e)
                continue
            answers[key] = value
            atomic(progress,dict(base=source_hash,answers=answers))
            return value

    data = original.copy()
    phase = data.setdefault("models",{}).setdefault(revision,{}).setdefault("policy",{}).setdefault(stage,{})
    phase["live_report"] = report
    print("已读取本机双臂关节轴、关节原点、限位及本次开机时序报告。每次只询问一项。")
    if "stop_distance_m" not in phase and (not simple or "stop_distance_m" in answers):
        phase["stop_distance_m"] = ask("stop_distance_m","本机最坏实测停距（米）",positive)
    missing_stop_record = simple and (
        "stop_distance_m" not in phase or
        not (data.get("evidence",{}).get("停距测量") or answers.get("全局停距测量"))
    )
    if missing_stop_record:
        print("简版已跳过停距录入。其他参数可继续保存，实机放行仍需有效停距记录。")
    if revision==RIGHT_PULL_REVISION:
        print("该模型右臂 J1–J7 建议跟随阈值（rad）", *RIGHT_PULL_TRACKING)
        print("本阶段夹爪建议跟随阈值", .45 if stage=="loaded" else .2)
    scene = data.setdefault("scene",{})
    if not scene.get("frame"):
        scene["frame"] = ask("frame","标定使用的现场坐标系名")
    for side, arm in arms.items():
        dest = scene.setdefault(side,{})
        for k,v in arm.items():
            if k in dest:
                # Existing calibrated joint windows can be narrower than URDF.
                if k in ("lower_rad","upper_rad"):
                    fn = max if k=="lower_rad" else min
                    if len(dest[k])!=7 or any(fn(a,b)!=a for a,b in zip(dest[k],v)):
                        raise ValueError(f"已有现场关节限位超出当前设备范围：{side}.{k}")
                elif dest[k]!=v:
                    raise ValueError(f"现场标定与当前设备描述不同，请复核 {side}.{k}")
            else:
                dest[k] = v
        label = "左臂" if side=="left" else "右臂"
        for k,n,description in (("base_xyz_m",3,"基座 link0 在现场坐标系的位置（米）"),
                ("base_rotation",9,"基座旋转矩阵，按行输入九个数"),("tip_xyz_m",3,"工具端相对 link7 的位置（米）"),
                ("cover_radius_m",8,"从基座到工具的八段实测包络半径（米）")):
            if k not in dest:
                val = ask(side+k,label+description,lambda raw:numbers(raw,n))
                dest[k] = [val[:3],val[3:6],val[6:]] if k=="base_rotation" else val
    if "obstacle_spheres" not in scene:
        def count(raw):
            n = int(raw)
            if n<1: raise ValueError("至少需覆盖机身及工作台")
            return n
        obstacles = []
        for i in range(ask("obstacle_count","覆盖机身、工作台及现场障碍的球体数",count)):
            row = ask(f"sphere{i}",f"第 {i+1} 个包络球 x y z 半径（米）",lambda raw:numbers(raw,4))
            obstacles.append(dict(xyz_m=row[:3],radius_m=row[3]))
        scene["obstacle_spheres"] = obstacles
    for k,label in LABELS.items():
        if k in phase:continue
        if k=="grip_tracking" and revision==RIGHT_PULL_REVISION:
            suggested=.45 if stage=="loaded" else .20
            phase[k]=ask(k,f"{label}（输入数值或「建议」采用 {suggested}）",
                         lambda raw:suggested if raw=="建议" else positive(raw))
        else:
            phase[k]=ask(k,label,positive)
    for k,n,label in (("tcp_min_m",3,"末端工作区下界 x y z（现场坐标，米）"),
                      ("tcp_max_m",3,"末端工作区上界 x y z（现场坐标，米）"),
                      ("tracking_rad",7,"右臂七轴跟随容差（rad）"),("prediction_jump_rad",7,"右臂七轴预测衔接容差（rad）"),
                      ("effort_abs_max",16,"左右各七轴及夹爪的实测力矩上限，按模型顺序输入")):
        if k in phase:continue
        if k=="tracking_rad" and revision==RIGHT_PULL_REVISION:
            phase[k]=ask(k,label+"（输入七个数或「建议」采用上面的逐轴阈值）",
                         lambda raw:list(RIGHT_PULL_TRACKING) if raw=="建议" else numbers(raw,7))
        else:
            phase[k]=ask(k,label,lambda raw:numbers(raw,n))
    for dest,required,prefix in ((data,EVIDENCE,"全局"),(phase,POLICY_EVIDENCE + (LOADED_EVIDENCE if stage=="loaded" else ()),label_stage)):
        evidence = dest.setdefault("evidence",{})
        for k in required:
            if simple and k == "停距测量" and prefix+k not in answers:
                continue
            if not evidence.get(k):
                evidence[k] = ask(prefix+k,prefix+"「"+k+"」已完成实测的记录编号或路径")
    if "valid_until_unix_s" not in data:
        def expiry(raw):
            value = datetime.datetime.strptime(raw,"%Y-%m-%d %H:%M").timestamp()
            if value<=time.time(): raise ValueError("有效期须在将来")
            return value
        data["valid_until_unix_s"] = ask("expires","现场签核有效期（Jetson 本地时间 YYYY-MM-DD HH:MM）",expiry)
    if "witnesses" not in data:
        data["witnesses"] = [ask("w1","第一位现场签核人姓名"),ask("w2","第二位现场签核人姓名")]
    if missing_stop_record:
        print("其他参数已保存到",progress,"。缺少停距记录，当前进度仅供续填。")
        return None
    SiteParameters(data).limits(revision,stage)
    out = folder/"site.candidate.json"
    atomic(out,data)
    print(label_stage+"候选配置已通过程序校验，供管理员审核安装：",out)
    return out


if __name__=="__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("revision")
    parser.add_argument("--simple",action="store_true",help="跳过停距和对应记录编号的录入")
    parser.add_argument("--stage",choices=("empty","loaded"),default="empty")
    parser.add_argument("--reset",action="store_true",help="重新录入本设备本版本的现场值")
    args = parser.parse_args()
    try:
        run(args.revision,args.reset,simple=args.simple,stage=args.stage)
    except (EOFError, KeyboardInterrupt):
        print("\n已退出。下次可继续填写。")
    except BlockingIOError:
        sys.exit("已有配置向导正在运行")
    except Exception as exc:
        sys.exit("配置向导：" + str(exc))
