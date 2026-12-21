"""Local client for the existing follower's sole command arbitration point."""
import json
import os
from pathlib import Path
import secrets
import socket
import time

import numpy as np

from site_config import Commission, empty_guard


class FollowerPlant:
    def __init__(self, evidence):
        self.evidence = evidence
        self.site = Commission()
        self.lease = None
        self.nonce = None
        self.seq = 0
        self.audit = Path.home()/"openarm-act-eval"/"logs"/"jog-commands.jsonl"
        self.revision = None

    def rpc(self, op, **kwargs):
        with socket.socket(socket.AF_UNIX,socket.SOCK_DGRAM) as s:
            s.bind("\0openarm-act-"+secrets.token_hex(16))
            s.settimeout(2. if op=="status" and self.lease is None and self.nonce is None else .1)
            s.connect("/tmp/openarm_remote_runtime.sock")
            req = dict(command="act_"+op, config=self.site.digest, **kwargs)
            s.send(json.dumps(req,allow_nan=False).encode())
            reply = json.loads(s.recv(8192))
            if "error" in reply or reply.get("act_protocol")!=1:
                raise ValueError(reply.get("error","遥操作写端未安装点动版本"))
            if op=="status" and reply.get("saved_start_protocol")!=1:
                raise ValueError("当前跟随器尚未加载双臂保存起始位核验，模型运动锁定")
            return reply

    def policy(self,op,args):
        if op=="prepare":
            status=self.rpc("status")
            guard=empty_guard(args["revision"],args["phase"])
            if guard and (status.get("read_only_split")!=1 or args.get("empty_guard")!=guard or status.get("empty_guard")!=guard):
                raise ValueError("写端不支持右拉空载限动，禁止接管")
            if status.get("policy_protocol")!=2:
                raise ValueError("实际跟随器尚未加载新版连续策略许可与停机保持协议")
            reply=self.rpc("policy_prepare",**args)
            self.nonce=reply["nonce"]
            return {k:reply[k] for k in ("inherited","remaining_rad","budget_rad")} if guard else {}
        if op=="claim":
            self.seq=0
            self.lease=secrets.token_hex(16)
            return self.rpc("policy_claim",nonce=self.nonce,lease=self.lease,**args)
        if op=="step" and self.lease:
            self.seq+=1
            return self.rpc("policy_step",seq=self.seq,lease=self.lease,**args)
        raise ValueError("连续策略写权限已撤销")

    def verified_limits(self):
        return self.site.limits(self.revision)

    def output_revoked(self):
        return self.rpc("status")["owner"] != "model"

    def verify_preview(self,start,goal,req,limits):
        if self.rpc("status")["owner"] == "model":
            raise ValueError("写端仍有旧点动")
        path=self.site.scene.sweep(start,goal,limits)
        reply=self.rpc("prepare",revision=req["revision"],start=start.tolist(),goal=goal.tolist())
        self.nonce=reply["nonce"]
        return path

    def check_stream(self, ticket):
        with self.evidence.get_lock():
            stamp, *pred = self.evidence[:]
        age = time.time() - stamp
        if not 0<=age<=min(1/30,ticket["limits"]["feedback_age_s"]):
            raise ValueError("三路相机、关节或推理心跳过期")
        if np.any(np.abs(np.asarray(pred)-ticket["goal"])>ticket["limits"]["prediction_jump_rad"]):
            raise ValueError("新鲜预测已经偏离确认目标")

    def claim_fixed(self,t):
        self.check_stream(t)
        self.lease = secrets.token_hex(16)
        self.seq = 0
        self.rpc("claim",nonce=self.nonce,lease=self.lease,revision=t["revision"],start=t["start"].tolist(),
                 goal=t["goal"].tolist(),expires_ns=int(t["deadline"]*1e9))

    def checked_feedback(self,t):
        self.check_stream(t)
        s = self.rpc("feedback",lease=self.lease)
        return dict(state=s["state"],oldest_monotonic=s["sample_ns"]/1e9,sequence=s["sample_ns"])

    def check_segment(self,q,target,t):
        self.check_stream(t)
        path=self.site.scene.sweep(q,target,t["limits"])
        start_tip=self.site.scene.right.points(t["start"][8:15])[-1]
        points=np.asarray(path["links_xyz_m"])
        curve_error=self.site.scene.right.reach*np.sum(abs(q[8:15]-target))/(2*(len(points)-1))
        if np.max(np.linalg.norm(points[:,-1]-start_tip,axis=1))+curve_error>t["limits"]["tool_m"]:
            raise ValueError("实测或指令末端总位移超限")
        self.check_stream(t)

    def write_right7(self,target):
        self.seq += 1
        self.rpc("step",lease=self.lease,seq=self.seq,q=target.tolist(),sent_ns=time.monotonic_ns())

    def revoke_and_hold(self,reason):
        if self.lease:
            self.rpc("stop",lease=self.lease)
            self.lease=None
        if self.nonce:
            self.rpc("discard",nonce=self.nonce)
            self.nonce=None

    def confirm_stop(self):
        end=time.monotonic()+1.5
        while True:
            try:return self.rpc("rest")
            except ValueError:
                if time.monotonic()>=end:raise
                time.sleep(.02)

    def handback(self):
        self.rpc("handback")
        end=time.monotonic()+.25
        while time.monotonic()<end:
            if self.rpc("status")["owner"]=="teleop":return
            time.sleep(.01)
        raise ValueError("驱动尚未确认交还遥操，请保持停稳")

    def log_command(self,revision,token,now,measured,q,error):
        with self.audit.open("a") as f:
            print(json.dumps(dict(revision=revision,token=token,monotonic=now,
                                  state=measured.tolist(),command=q.tolist(),error=error.tolist())),file=f)
