"""Independent fixed-target supervisor for the commissioned follower adapter."""
import dataclasses
import math
import multiprocessing
import secrets
import time

import numpy as np

BACKEND_UNAVAILABLE = "实机执行端不可用，请检查现场连接和验收配置"
PERIOD=1/30


def vector(x,n):
    a=np.asarray(x,dtype=float)
    if a.shape!=(n,) or not np.isfinite(a).all():
        raise ValueError("执行侧收到无效关节向量")
    return a


class Supervisor:
    def __init__(self,plant=None,clock=time.monotonic):
        self.plant=plant
        self.clock=clock
        self.ticket=self.run=self.beat=None
        self.last_seq=None
        self.stop_reason="启动锁定"

    def cancel(self,reason):
        self.ticket=self.run=self.beat=None
        self.stop_reason=reason
        if self.plant is not None:
            # Adapter handles stale feedback using its independently verified stop path.
            self.plant.revoke_and_hold(reason)

    def locked(self):
        return self.run is None and (self.plant is None or self.plant.output_revoked())

    def stage(self,req):
        self.ticket=None
        if self.plant is None:raise ValueError(BACKEND_UNAVAILABLE)
        if not self.locked():raise ValueError("旧指令权尚未撤销")
        p=self.plant
        p.revision=req["revision"]
        limits=p.verified_limits()
        fields=("total_rad","tool_m","speed_rad_s","step_rad","duration_s","settle_rad","pose_rad",
                "heartbeat_s","target_age_s","feedback_age_s","jitter_s")
        if any(not math.isfinite(limits[k]) or limits[k]<=0 for k in fields):
            raise ValueError("缺少经过现场验收的阈值")
        start=vector(req["start"],16)
        goal=vector(req["goal"],7)
        if not np.allclose(goal,req["chunk"][0][8:15],rtol=0,atol=0):
            raise ValueError("确认目标与原始当前步不同")
        thresholds=vector(limits["tracking_rad"],7)
        if np.any(thresholds<=0) or np.any(thresholds>.18):
            raise ValueError("跟随误差阈值未经标定或大于 0.18 rad")
        jumps=vector(limits["prediction_jump_rad"],7)
        overlap=req["sample"].get("overlap_delta_rad")
        if overlap is None or np.any(jumps<=0) or np.any(vector(overlap,7)>jumps):
            raise ValueError("缺少有效的相邻预测一致性测量，或跳变超过本模型阈值")
        stamp=req["sample"]["oldest_ns"]
        age=(time.time_ns()-stamp)/1e9
        ttl=PERIOD-age
        if not 0<=age or ttl<=0:raise ValueError("观测或候选目标已过期")
        ref=req["reference"]
        idx=slice(8,15)
        if (not ref["start_state_min"][15]<=start[15]<=ref["start_state_max"][15] or
            np.any(goal<np.array(ref["action_min"])[idx]) or np.any(goal>np.array(ref["action_max"])[idx])):
            raise ValueError("右夹爪起始开度或原始目标超出本模型参考范围")
        if np.max(abs(goal-start[idx]))>limits["total_rad"]:
            raise ValueError("候选目标过大")
        # Must validate whole swept geometry (including left arm and obstacles),
        # endpoint displacement, current/torque, stop margins, ownership, collision
        # sensing, and policy overlap/timing evidence before issuing a ticket.
        geometry=p.verify_preview(start,goal,req,limits)
        points=np.asarray(geometry["links_xyz_m"],dtype=float)
        if (points.ndim!=3 or points.shape[0]<2 or points.shape[1]<5 or points.shape[2]!=3
                or not np.isfinite(points).all()):
            raise ValueError("缺少整臂路径预览")
        if np.max(np.linalg.norm(points[:,-1]-points[0,-1],axis=1))>limits["tool_m"]:
            raise ValueError("路径中的末端位移超过首测限制")
        clearance=float(geometry["min_clearance_m"])
        margin=float(geometry["required_margin_m"])
        if not math.isfinite(clearance) or not math.isfinite(margin) or clearance<=margin or margin<=0:
            raise ValueError("全臂路径净空不足")
        now=self.clock()
        deadline=now+limits["target_age_s"]-(time.time_ns()-stamp)/1e9
        if deadline<=now:raise ValueError("验证路径后目标已过期")
        self.ticket=dict(nonce=secrets.token_hex(16),generation=req.get("generation"),start=start.copy(),goal=goal.copy(),limits=limits,deadline=deadline,
                         revision=req["revision"],stamp=stamp,reference=ref)
        return {**geometry, "deadline":deadline,"nonce":self.ticket["nonce"]}

    def press(self,t):
        ticket,self.ticket=self.ticket,None
        if not ticket or not self.locked() or self.clock()>=ticket["deadline"]:
            raise ValueError("目标已失效")
        if (ticket["revision"]!=t["revision"] or not np.array_equal(ticket["start"],t["start"]) or
            not np.array_equal(ticket["goal"],t["goal"]) or self.clock()>=t["expires"]):
            raise ValueError("屏幕目标与执行端预览不一致")
        if ticket["generation"] is not None and (t["generation"]!=ticket["generation"] or t["token"]!=ticket["nonce"]):
            raise ValueError("点动会话或预览标识已变化")
        # Atomic exclusive handoff in the current CAN owner, includes old queue purge,
        # standstill, independent stop protection and fresh-pose/path revalidation.
        self.plant.claim_fixed(ticket)
        current=self.plant.checked_feedback(ticket)
        q=vector(current["state"],16)
        age=self.clock()-current["oldest_monotonic"]
        if (not 0<=age<=min(PERIOD,ticket["limits"]["feedback_age_s"]) or
                np.any(abs(q-ticket["start"])>ticket["limits"]["pose_rad"])):
            raise ValueError("确认时姿态已改变或反馈过期")
        now=self.clock()
        if now>=ticket["deadline"]:raise ValueError("控制权交接后确认已过期")
        self.run=dict(**ticket,token=t["token"],q=ticket["start"][8:15].copy(),began=now,last=now,violations=np.zeros(7,dtype=int))
        self.last_seq=None
        self.beat=now

    def tick(self):
        r=self.run
        if r is None:return
        now=self.clock()
        l=r["limits"]
        if now-self.beat>=min(.1,l["heartbeat_s"]) or now-r["began"]>=min(45,l["duration_s"]):
            raise ValueError("使能心跳或动作时限已到")
        # Fresh snapshot of all 16 joints, cameras, drive health and authority.
        # The plant's status/geometry checks must run independently of inference.
        s=self.plant.checked_feedback(r)
        measured=vector(s["state"],16)
        now=self.clock()
        if now-self.beat>=min(.1,l["heartbeat_s"]) or now-r["began"]>=min(45,l["duration_s"]):
            raise ValueError("使能心跳或动作时限已到")
        if not 0<=now-s["oldest_monotonic"]<=min(PERIOD,l["feedback_age_s"]):
            raise ValueError("执行反馈过期")
        if self.last_seq is not None and s["sequence"]<=self.last_seq:
            raise ValueError("执行反馈重复或倒退")
        self.last_seq=s["sequence"]
        ref=r["reference"]
        if (np.any(measured<np.asarray(ref["state_min"])-.1) or np.any(measured>np.asarray(ref["state_max"])+.1)
                or np.any(measured[[7,15]]<0) or np.any(measured[[7,15]]>1)):
            raise ValueError("从臂实测超出 reference 或夹爪范围")
        error=abs(measured[8:15]-r["q"])
        r["violations"]=np.where(error>l["tracking_rad"],r["violations"]+1,0)
        if np.any(r["violations"]>=3):
            raise ValueError(f"连续三次跟随误差超限 {error.tolist()}")
        if np.max(abs(measured[8:15]-r["start"][8:15]))>l["total_rad"]:
            raise ValueError("实测总位移超限")
        elapsed=now-r["last"]
        if elapsed<=0 or elapsed>min(.1,PERIOD+l["jitter_s"]):raise ValueError("控制周期异常")
        if np.max(abs(measured[8:15]-r["goal"]))<=l["settle_rad"]:
            self.cancel("已达固定目标，等待新鲜反馈确认停稳")
            return
        step=min(.02,l["step_rad"],l["speed_rad_s"]*elapsed)
        q=r["q"]+np.clip(r["goal"]-r["q"],-step,step)
        # Revalidate full-arm swept path, FK/tool limit and measured tracking
        # on each segment. Command accepts only right J1–J7, with a fixed gripper.
        self.plant.check_segment(measured,q,r)
        now=self.clock()
        if (now-self.beat>=min(.1,l["heartbeat_s"]) or now-r["began"]>=min(45,l["duration_s"])
                or not 0<=now-s["oldest_monotonic"]<=min(PERIOD,l["feedback_age_s"])):
            raise ValueError("路径检查后使能或反馈过期")
        self.plant.write_right7(q)
        self.plant.log_command(r["revision"],r["token"],now,measured,q,error)
        r.update(q=q,last=now)

    def renew(self,token,sent):
        now=self.clock()
        if self.run is None:
            raise ValueError("执行侧已停止："+self.stop_reason)
        if (token!=self.run["token"] or not self.beat<=sent<=now or
                now-self.beat>=self.run["limits"]["heartbeat_s"] or now-sent>=self.run["limits"]["heartbeat_s"]):
            raise ValueError("使能会话已失效")
        self.beat=sent


def owner(pipe,evidence):
    from plant import FollowerPlant
    problems=[]
    try:
        plant=FollowerPlant(evidence)
        plant.rpc("status")
    except Exception as exc:
        plant=None
        problems=[str(exc) or type(exc).__name__]
    guard=Supervisor(plant)
    pipe.send((True,problems))
    try:
        while True:
            wait=max(0,PERIOD-(guard.clock()-guard.run["last"])) if guard.run else .1
            if pipe.poll(wait):
                op,args=pipe.recv()
                try:
                    if op=="handback" and guard.plant and guard.locked():value=guard.plant.handback()
                    elif op=="stationary" and guard.plant and guard.locked():
                        from site_config import EMPTY_GUARD
                        value=guard.plant.rpc('stationary',empty_guard=EMPTY_GUARD)
                    elif op=="rest" and guard.plant and guard.locked():value=guard.plant.confirm_stop()
                    elif op=="cancel":value=guard.cancel("松手、取消或会话失效")
                    elif op=="locked":value=guard.locked()
                    elif op=="policy" and guard.plant and guard.run is None:
                        value=guard.plant.policy(*args)
                    elif op=="stage":value=guard.stage(args)
                    elif op=="press":value=guard.press(args)
                    elif op=="beat":value=guard.renew(*args)
                    else:raise ValueError("未知执行请求")
                    pipe.send((True,value))
                except Exception as exc:
                    try:guard.cancel(str(exc))
                    except Exception as stop:exc=ValueError(f"{exc}；撤销未确认 {stop}")
                    pipe.send((False,str(exc)))
            if guard.run and guard.clock()-guard.run["last"]>=PERIOD:
                try:guard.tick()
                except Exception as exc:guard.cancel(str(exc))
    except (EOFError,BrokenPipeError,OSError):
        pass
    finally:
        guard.cancel("上游断开")
        pipe.close()


class Site:
    blockers=(BACKEND_UNAVAILABLE,)

    def __init__(self):
        ctx=multiprocessing.get_context("spawn")
        self.pipe,other=ctx.Pipe()
        self.evidence=ctx.Array("d",8)
        self.process=ctx.Process(target=owner,args=(other,self.evidence),daemon=True)
        self.process.start()
        other.close()
        if not self.pipe.poll(5):
            self.close()
            raise ValueError("执行侧初始化超时")
        _, self.blockers=self.pipe.recv()

    def call(self,op,args=None):
        self.pipe.send((op,args))
        if not self.pipe.poll(3):
            self.pipe.close()
            raise ValueError("执行侧无响应，停稳未知")
        ok,value=self.pipe.recv()
        if not ok:raise ValueError(value)
        return value

    def revoke(self):self.call("cancel")

    def locked(self):return self.call("locked")

    def preview_path(self,start,goal,sample,chunk,release):
        return self.call("stage",dict(start=start.tolist(),goal=goal.tolist(),sample=sample,
                         chunk=chunk.tolist(),revision=release.id,generation=sample["generation"],reference=release.reference))

    def begin_fixed_target(self,t):self.call("press",dataclasses.asdict(t))

    def renew_deadman(self,token):self.call("beat",(token,time.monotonic()))

    def close(self):
        self.pipe.close()
        self.process.join(timeout=2)
