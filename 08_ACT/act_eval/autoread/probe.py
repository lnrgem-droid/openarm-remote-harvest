"""Jetson read-only ROS, camera and controller status probe."""
import json, math, os, sys, time, uuid, subprocess, hashlib, socket
from pathlib import Path

NAMES = [f'openarm_{s}_{j}' for s in ('left','right')
         for j in [*(f'joint{i}' for i in range(1,8)), 'finger_joint1']]
KEYS = ('enable_left','enable_right','left_arm_can','right_arm_can','kp','kd','left_kp','left_kd',
        'gripper_kp','gripper_kd','gripper_max_rad','control_rate','max_joint_vel',
        'left_velocity_feedback_scale','right_velocity_feedback_scale','act_stop_kp_scale',
        'command_interp_s','grav_scale','tracking_assist_enabled','tracking_assist_kp',
        'tracking_assist_kd','tracking_assist_limit')
CAM = """
import time,json,zmq
with zmq.Context() as ctx:
    with ctx.socket(zmq.SUB) as sub:
        sub.setsockopt(zmq.RCVHWM,6)
        sub.setsockopt(zmq.SUBSCRIBE,b'rgb/')
        sub.connect('ipc:///tmp/openarm_rgbd_raw.ipc')
        rows=[]
        end=time.monotonic()+11
        while time.monotonic()<end:
            if not sub.poll(80):continue
            parts=sub.recv_multipart(copy=False)
            if len(parts)!=3:continue
            try:
                h=json.loads(bytes(parts[1]))
                role=h['role']
                if role not in ('left_wrist','right_wrist','chest') or bytes(parts[0])!=('rgb/'+role).encode():continue
                if (h['rgb_format'],h['width'],h['height'],len(parts[2].buffer))!=('rgb8',640,480,921600):continue
                t=int(h['host_realtime_ns'])
                if 0<=time.time_ns()-t<=300000000:
                    print(json.dumps([role,t,int(h['frame_sequence'])]),flush=True)
            except (TypeError,ValueError,KeyError):continue
"""

def parameters():
    import yaml
    found=[]
    for p in Path('/proc').glob('[0-9]*/cmdline'):
        try:args=os.fsdecode(p.read_bytes()).split('\0')
        except OSError:continue
        if Path(args[0]).name=='openarm_gravity_pd_node' and '__node:=follower_gravity_pd' in args:
            found.append(args)
    if len(found)!=1:raise ValueError('未找到唯一的从臂驱动')
    vals={}
    args=found[0]
    for i,key in enumerate(args):
        if key=='--params-file':
            for scope,d in yaml.safe_load(Path(args[i+1]).read_text()).items():
                if scope in ('/**','follower_gravity_pd','/follower_gravity_pd'):
                    vals.update(d['ros__parameters'])
        if key in ('--param','-p'):
            k,v=args[i+1].split(':=',1)
            vals[k]=yaml.safe_load(v)
    result={k:vals[k] for k in KEYS if k in vals}
    for k in ('urdf_path','joint_limits_path'):
        if k in vals:
            try:result[k+'_sha256']=hashlib.sha256(Path(vals[k]).read_bytes()).hexdigest()
            except OSError:pass
    return result


def sample(msg,now,wall):
    names=list(msg.name)
    if len(set(names))!=len(names) or not set(NAMES)<=set(names):return
    idx=[names.index(k) for k in NAMES]
    stamp=msg.header.stamp.sec*10**9+msg.header.stamp.nanosec
    if not 0<=wall-stamp<=100000000:return
    row=dict(ros_stamp_ns=stamp,received_monotonic_ns=now,received_unix_ns=wall)
    for key in ('position','velocity','effort'):
        values=getattr(msg,key)
        if len(values)!=len(names) or not all(math.isfinite(values[i]) for i in idx):return
        row[key]=[float(values[i]) for i in idx]
    fields=msg.header.frame_id.split('/')
    if fields[0] in ('act-v2','act-v6'):
        if fields[0]=='act-v6':
            if len(fields)!=9:return
            row['drive_frame']=msg.header.frame_id
        try:left,right,lm,rm,le,re=map(int,fields[1:7])
        except ValueError:return
        if min(left,right,le,re)<=0 or not 0<=now-max(left,right)<=now-min(left,right)<=100000000:return
        row.update(drive_sample_ns=[left,right],drive_epoch=[le,re],modes=[lm,rm])
    if fields[0]=="act-v6":
        row["finger_velocity_m_s"]=[row["velocity"][i] for i in (7,15)]
        for i in (7,15):row['velocity'][i]*=-1.0472/.044
        row["velocity_unit"]="motor_rad_s"
    return row


def saved_starts(folder):
    result = {}
    for side in ("left", "right"):
        raw = (folder / (side + "-start-pose.json")).read_bytes()
        data = json.loads(raw)
        if (not isinstance(data, dict) or data.get("schema_version") != 2
                or data.get("robot") != "OpenArm-v10-" + side):
            raise ValueError(side + " 起始位版本或侧别错误")
        actual = data.get("actual")
        if (not isinstance(actual, list) or len(actual) != 8
                or any(type(v) not in (float, int) or not math.isfinite(v) for v in actual)):
            raise ValueError(side + " 起始位实测值无效")
        # Bind every field including target, leader, schema and save time, independent of whitespace.
        canonical=json.dumps(data,sort_keys=True,separators=(",",":"),allow_nan=False).encode()
        result[side] = dict(actual=actual, sha256=hashlib.sha256(raw).hexdigest(),
                            object_sha256=hashlib.sha256(canonical).hexdigest())
    return result


def controller_snapshot():
    # A private reply address and a fixed status request. No motion client.
    try:
        with socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM) as client:
            client.settimeout(.4)
            client.bind("\0act-read-status-" + uuid.uuid4().hex)
            client.connect("/tmp/openarm_remote_runtime.sock")
            client.send(b'{"command":"status"}')
            raw = json.loads(client.recv(65536))
        if not 0 <= time.monotonic_ns() - raw["snapshot_monotonic_ns"] <= 300_000_000:
            raise ValueError("状态快照已过期")
        if not isinstance(raw["state"], str) or type(raw["fault_bits"]) is not int:
            raise ValueError("状态字段无效")
        d = {k: raw.get(k) for k in (
            "snapshot_monotonic_ns", "leader_session_id", "watchdog_session_id",
            "state", "fault_bits", "reason", "aligned", "feedback_fresh_for_control",
            "action_age_ms", "feedback_age_ms", "reaction", "reaction_verified",
            "left_target_rad", "right_target_rad", "applied_axes")}
        d["first_fault_age_ms"] = (raw.get("first_fault") or {}).get("action_age_ms")
        d["max_action_gap_ns"] = (raw.get("io_diagnostics") or {}).get("max_valid_action_gap_ns")
        c = raw.get("collection") or {}
        home = c.get("standard_home") or {}
        d["home"] = {k: home.get(k) for k in (
            "phase", "busy", "side", "message", "progress", "handover_follower_rad",
            "handover_leader_rad", "handover_target_rad")}
        d["leader_axes"] = raw.get("leader_axes")
        for key in ("left_master_align_detail","right_master_align_detail","left_static_hold_phase",
                    "left_master_align_active","right_master_align_active","left_align_active",
                    "transitioning_arms","recording","right_servo_release_required","right_servo_release_pending"):
            d[key]=c.get(key)
        saved = c.get("saved_left") or {}
        d["left_saved_actual"] = saved.get("actual")
        d["left_saved_target"] = saved.get("target")
        d["modes"] = [c.get("left_mode"), c.get("right_mode")]
        d["right_return_phase"] = c.get("return_phase")
        json.dumps(d, allow_nan=False)
        return d
    except (OSError, KeyError, TypeError, AttributeError, ValueError, OverflowError) as err:
        return {"error": str(err)[:100]}


def rest_capture_ready(s,first):
    return (s.get('state')=='RUNNING' and s.get('fault_bits')==0
        and s.get('feedback_fresh_for_control') is True and s.get('aligned') is True
        and s.get('modes')==['FOLLOW','FOLLOW'] and s.get('home',{}).get('busy') is False
        and s.get('right_return_phase')=='idle' and s.get('recording',True) is None
        and all(type(s.get(k)) is int and s[k]>0 and s[k]==first.get(k)
                for k in ('leader_session_id','watchdog_session_id')))


def main():
    os.nice(8)
    before = controller_snapshot()
    rest_only=os.environ.get('ACT_REST_ONLY')=='1'
    if before.get('state')=='FAULT' or before.get('fault_bits',0):
        raise ValueError('控制器故障，未启动传感采样')
    if rest_only and not rest_capture_ready(before,before):
        raise ValueError('缺少健康的双侧 FOLLOW，未启动停稳采样')
    home = before.get("home", {})
    if home.get("busy"):
        raise ValueError("回位尚未结束，暂停采样。" + (home.get("message") or "请查看控制台状态"))
    if before.get("right_return_phase") not in (None, "idle", "hold"):
        raise ValueError("右臂回位尚未结束，暂停采样。请查看控制台状态")
    import rclpy
    from rclpy.qos import QoSProfile,ReliabilityPolicy
    from sensor_msgs.msg import JointState
    d=dict(boot_id=Path('/proc/sys/kernel/random/boot_id').read_text().strip(),channels=NAMES,
           site_installed=Path('/etc/openarm-act/site.json').is_file(),ros=[],camera=[],warnings=[])
    try:d['parameters']=parameters()
    except Exception as err:d['warnings'].append('驱动启动参数不可用 '+str(err)[:95])
    folder = Path.home() / "openarm-rgbd-runtime"
    try:
        starts = saved_starts(folder)
    except (OSError, ValueError, OverflowError) as err:
        starts = None
        d["warnings"].append("保存起始位不可用 " + str(err)[:100])
    d["controller_before"] = before
    rclpy.init(args=[])
    node=rclpy.create_node('act_autoread_'+uuid.uuid4().hex[:8],enable_rosout=False,start_parameter_services=False)
    def receive(msg):
        now=time.monotonic_ns()
        rows=d['ros']
        row=sample(msg,now,time.time_ns())
        if row is None:return
        if rows:
            prev=rows[-1]
            if prev.get('drive_epoch')!=row.get('drive_epoch'):raise ValueError('驱动发生变化，请重新读取')
            if row['ros_stamp_ns']<=prev['ros_stamp_ns']:return
            if 'drive_sample_ns' in row:
                current, previous = row['drive_sample_ns'], prev['drive_sample_ns']
                if any(a < b for a,b in zip(current,previous)):
                    raise ValueError("驱动时间戳倒退，请重新读取")
                # Match JogAuthority.observed. Either side can become the older
                # sample while the other side is still on its preceding tick.
                # Keep duplicates, one-sided updates and conflicts for offline verification.
                row["repeated_sources"]=[a==b for a,b in zip(current,previous)]
        rows.append(row)
    sub=node.create_subscription(JointState,'/follower/joint_states',receive,QoSProfile(depth=1,reliability=ReliabilityPolicy.BEST_EFFORT))
    camera=None
    try:
        if not rest_only and Path('/tmp/openarm_rgbd_raw.ipc').exists():
            py=Path.home()/'miniconda3/envs/lerobot/bin/python'
            try:
                camera=subprocess.Popen([str(py) if py.is_file() else sys.executable,'-B','-u','-c',CAM],
                                        stdin=subprocess.DEVNULL,stdout=subprocess.PIPE,text=True)
                import threading
                def collect():
                    for line in camera.stdout:d['camera'].append(json.loads(line))
                thread=threading.Thread(target=collect,daemon=True)
                thread.start()
            except OSError:d['warnings'].append('相机时间戳订阅不可用')
        start=time.monotonic()
        next_check=start+.5
        if rest_only:d['rest_checks']=[]
        while time.monotonic()-start<10:
            if rest_only and time.monotonic()>=next_check:
                current=controller_snapshot()
                d['rest_checks'].append(current)
                if not rest_capture_ready(current,before):
                    d['warnings'].append('停稳观察中断，样本仅供排障')
                    break
                next_check=time.monotonic()+.5
            rclpy.spin_once(node,timeout_sec=.025)
            if d['ros'] and time.monotonic_ns()-d['ros'][0]['received_monotonic_ns']>=6*10**9:break
    finally:
        if camera:
            if camera.poll() is None:camera.terminate()
            try:camera.wait(timeout=1)
            except subprocess.TimeoutExpired:camera.kill();camera.wait()
            thread.join(1)
        node.destroy_subscription(sub)
        node.destroy_node()
        rclpy.try_shutdown()
    if not d['ros']:raise ValueError('未收到双臂完整且新鲜的 16 路关节反馈，请核对从臂反馈服务')
    d['end_monotonic_ns']=time.monotonic_ns()
    d["controller_after"] = controller_snapshot()
    if rest_only:
        d['diagnostic_only']=True
        d['motion_authorized']=False
        if not rest_capture_ready(d["controller_after"],before):
            d['warnings'].append('结束状态异常，样本仅供排障')
    if starts is not None:
        try:
            if saved_starts(folder) != starts:
                raise ValueError("采样期间保存起始位已更新，请重新读取")
            d["saved_starts"] = starts
        except (OSError, ValueError, OverflowError) as err:
            d["warnings"].append("本轮跳过起始位对照 " + str(err)[:100])
    return d

if __name__=='__main__':
    try:print('ACT_READ='+json.dumps(main(),allow_nan=False))
    except Exception as exc:
        print('ACT_ERROR='+str(exc)[:175])
        sys.exit(1)
