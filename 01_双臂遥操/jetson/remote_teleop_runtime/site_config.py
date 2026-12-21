"""Site-owned, revision-specific commissioning records, independent of model imports."""
import hashlib
import json
import math
from pathlib import Path
import stat
import time

import numpy as np

from .geometry import Scene, finite

CONFIG = Path("/etc/openarm-act/site.json")
RIGHT_PULL_REVISION = "14f960993fe901b820057d759c26d56f33467cf1f3502a62fa5f58abe7eaa935"
RIGHT_PULL_TRACKING = (.20,.05,.08,.22,.16,.23,.22)
POLICY_EVIDENCE = ("影子审查","夹爪力矩与方向","交接下沉及防坠","采集增益一致","连续策略看门狗")
LOADED_EVIDENCE = ("连续空载验收","带棒接触及停机承载")
EVIDENCE = ("双人空载验收","独立急停","停机承重及防坠","CAN失联保持","停距测量",
            "关节限位与全臂包络","障碍物与现场坐标","写端及驱动看门狗","现场30Hz时序")
SCALARS = ("total_rad","tool_m","speed_rad_s","step_rad","duration_s","settle_rad","pose_rad",
           "heartbeat_s","target_age_s","feedback_age_s","jitter_s","stop_distance_m",
           "clearance_margin_m","rest_rad_s","rest_rad","handover_rad","grip_fraction")


class SiteParameters:
    def __init__(self, data):
        self.until = float(data["valid_until_unix_s"])
        self.valid()
        for k in EVIDENCE:
            if not isinstance(data["evidence"].get(k),str) or not data["evidence"][k].strip():
                raise ValueError("缺少验收记录："+k)
        self.scene = Scene(data["scene"])
        operators=data["witnesses"]
        if len(operators)!=2 or any(not isinstance(n,str) or not n.strip() for n in operators) or operators[0]==operators[1]:
            raise ValueError("需要两名不同的验收人员")
        self.models = data["models"]

    def valid(self):
        if not math.isfinite(self.until) or time.time() >= self.until:
            raise ValueError("现场验收已过期")

    def limits(self, revision, phase=None):
        self.valid()
        if revision not in self.models:
            raise ValueError("这个模型版本尚无现场点动验收")
        l = self.models[revision]
        if phase is not None:
            if phase not in ("empty","loaded") or phase not in l.get("policy",{}):
                raise ValueError("该模型缺少此阶段连续策略的独立现场验收")
            l=l["policy"][phase]
            required=POLICY_EVIDENCE + (LOADED_EVIDENCE if phase=="loaded" else ())
            for key in required:
                if not isinstance(l.get("evidence",{}).get(key),str) or not l["evidence"][key].strip():
                    raise ValueError("缺少实测记录："+key)
            for key in ("grip_step","grip_speed_s","grip_tracking","grip_seam"):
                if type(l.get(key)) not in (int,float) or not 0<l[key]<=1:raise ValueError("无效夹爪阈值："+key)
            if l["grip_step"]>.05 or l["duration_s"]>40:
                raise ValueError("连续策略步长或时限超限")
            lower,upper=(finite(l[k],(3,)) for k in ("tcp_min_m","tcp_max_m"))
            if np.any(lower>=upper):raise ValueError("末端工作空间无效")
        if any(type(l[k]) not in (float,int) or not math.isfinite(l[k]) or l[k]<=0 for k in SCALARS):
            raise ValueError("现场阈值缺失或无效")
        for k,n in (("tracking_rad",7),("prediction_jump_rad",7),("effort_abs_max",16)):
            if np.any(finite(l[k],(n,))<=0):
                raise ValueError("无效阈值："+k)
        tracking_cap=.25 if phase else .18
        if max(l["tracking_rad"])>tracking_cap or l["step_rad"]>.02 or l["heartbeat_s"]>.1 or l["feedback_age_s"]>1/30:
            raise ValueError("现场阈值超过程序硬上限")
        timing=l["live_report"]
        boot=Path("/proc/sys/kernel/random/boot_id").read_text().strip()
        if (timing["revision"]!=revision or timing["source"]!="live"
                or timing["frames"]<300 or timing["boot_id"]!=boot
                or not 0<=timing["golden_max_error"]<.005):
            raise ValueError("本次启动的现场时序报告未通过")
        m=timing["metrics"]
        if phase is None:
            if (timing["passed"] is not True or not 0<=m["output_age_ms"]["max"]<=1000/30
                    or not 0<=m["jitter_ms"]["max"]<=l["jitter_s"]*1000):
                raise ValueError("单次点动端到端时序未通过")
        elif (timing.get("policy_inputs_passed") is not True or not 0<=m["state_age_ms"]["max"]<=50
                or not 0<=m["camera_joint_gap_ms"]["max"]<=100 or not 0<=m["predict_ms"]["p95"]<=100):
            raise ValueError("本次启动连续策略输入时序未通过")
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

    def valid(self):
        st=CONFIG.stat()
        if self.identity!=(st.st_ino,st.st_mtime_ns,st.st_ctime_ns):
            raise ValueError("现场验收记录已更换，请重新连接")
        super().valid()
