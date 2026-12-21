"""Single-use continuous-policy preview, operator challenge and supervised writer requests."""
import secrets
import threading
import time

import numpy as np

from experiment import save
from policy_stream import EXEC_NS, GRIP_MARGIN, MAX_PLAN_AGE_NS, STATE_NS, PAIR_NS, input_timing
from site_config import Commission, check_pull95, model_start, mixed_exceeds, empty_guard, empty_budget, limited_delta


def start_offsets_deg(state, reference):
    """Diagnostic only. Commissioned task poses are checked by the follower."""
    return np.degrees(np.asarray(state)[8:15] - np.asarray(reference["start_state_median"])[8:15]).tolist()


class PolicyMotion:
    def __init__(self,trial,site,criterion,condition):
        self.trial=trial
        self.site=site
        self.record=Commission()
        model=trial.model
        self.limits=l=self.record.limits(model.release.id,trial.phase)
        timing=l["live_report"]
        if (getattr(model,"graph_digest",None)!=timing["graph_sha256"]
                or getattr(model,"provider",None)!=timing["provider"]
                or getattr(model,"gpu_io",None)!=timing.get("gpu_io","default")):
            raise ValueError("当前模型推理图或 GPU 环境与现场验收不符")
        if trial.phase=="loaded" and not all(x.strip() for x in (trial.series,criterion,condition)):
            raise ValueError("带棒试次需要实验组、成功标准及工况")
        self.criterion,self.condition=criterion,condition
        self.ref=model.release.reference
        demo=self.ref.get("tracking_error_max")
        if trial.phase=="loaded" and demo is not None:
            demonstrated=float(demo[15])
            if not 0<=demonstrated<l["grip_tracking"]:
                raise ValueError(f"带棒夹爪跟随阈值须高于本模型示教最大差 {demonstrated:.4f}，请复核现场配置")
        # Empty 95 never issues the predicted gripper. Keep its seam in logs.
        self.seam=(np.asarray(l["prediction_jump_rad"]) if l.get("_v6") else
                   np.r_[l["prediction_jump_rad"],l["grip_seam"]])
        self.duration=min(trial.seconds,l["duration_s"])
        self.guard=empty_guard(model.release.id,trial.phase)
        if self.guard:
            self.duration=min(1.,self.duration)
        self.lock=threading.Lock()
        self.io_lock=threading.Lock()
        self.token=self.challenge=self.preview=None
        self.expiry=self.sent=self.permit=0
        self.claimed=False
        self.closed=False
        self.armed_at=None

    def gesture(self,op,token,challenge=None):
        with self.lock:
            now=time.monotonic_ns()
            if (self.trial.stop.is_set() or self.token is None or token!=self.token
                    or (not self.claimed and now>=self.expiry)):
                raise ValueError("策略预览已撤销或过期")
            if op=="policy_press":
                if self.challenge is not None:raise ValueError("使能已按下")
            elif op=="policy_beat":
                ttl=int(self.limits["heartbeat_s"]*1e9)
                if (self.challenge is None or challenge!=self.challenge or now-self.sent>=ttl
                        or (self.permit and now>=self.permit)):
                    raise ValueError("使能应答已过期或重复")
                # Bound by the time the challenge LEFT Jetson, not its delayed return.
                self.permit=self.sent+ttl
            else:raise ValueError("无效使能请求")
            self.challenge=secrets.token_hex(16)
            self.sent=now
            return self.challenge

    def write(self,op,args):
        with self.io_lock:
            if self.trial.stop.is_set():raise ValueError("策略已撤销")
            return self.site.call("policy",(op,args))

    def tick(self,s,target,plan,notify):
        stamp=time.monotonic_ns()
        wall=time.time_ns()
        plan_age=wall-plan[1]
        if not 0<=plan_age<MAX_PLAN_AGE_NS:
            raise ValueError("动作块过期或源时间超前")
        sensor=stamp+min(EXEC_NS,MAX_PLAN_AGE_NS-plan_age)
        # Before handover the displayed pose still needs a fresh observation.
        if self.preview is not None and not self.claimed and stamp>=self.expiry:
            raise ValueError("策略预览超时，请重新确认")
        age,gap=input_timing(s,wall)
        if self.guard:
            if self.claimed and (age>STATE_NS or gap>PAIR_NS or wall-min(s['camera_ns'].values())>=100_000_000):
                raise ValueError("策略执行期间输入失效")
            if self.limits.get('_v6'):
                if wall-min(s['camera_ns'].values())>=100_000_000:
                    raise ValueError("相机失效")
                if len(plan)!=4 or not 0<=wall-plan[3]<100_000_000:
                    raise ValueError("预测原图已失效")
                plan_age=max(plan_age,wall-plan[3])
                if plan_age>=100_000_000:
                    raise ValueError("右拉策略预测源超过100 ms")
                sensor=min(sensor,stamp+100_000_000-max(plan_age,age,wall-min(s['camera_ns'].values())))
        if not self.claimed and (age>STATE_NS or gap>PAIR_NS):return {}
        q=np.asarray(s["state"])
        l=self.limits
        if self.guard and not self.claimed:
            check_pull95(q[8:16],l,"模型输入")
            model_start(q[8:16],"模型输入",*(self.ref[k] for k in ("start_state_median","start_state_min","start_state_max")))
        if (not np.isfinite(q).all() or np.any(q<np.asarray(self.ref["state_min"])-.1)
                or np.any(q>np.asarray(self.ref["state_max"])+.1)
                or not np.isfinite(target).all()
                or (not l.get("_v6") and not -GRIP_MARGIN<=target[7]<=1+GRIP_MARGIN)
                or np.any(target[:7]<np.asarray(self.ref["action_min"])[8:15]-.05)
                or np.any(target[:7]>np.asarray(self.ref["action_max"])[8:15]+.05)):
            raise ValueError("实测或预测超出本模型参考范围")
        target=target.copy()
        target[7]=np.clip(target[7],0.,1.)
        if self.preview is None:
            if not self.guard and not self.ref["start_state_min"][15]<=q[15]<=self.ref["start_state_max"][15]:
                raise ValueError(f"右夹爪起始开度 {q[15]:.4f} 超出训练范围")
            if not self.guard:path=self.record.scene.sweep(q,target[:7],l)
            self.preview=dict(start=q.tolist(),goal=target[:7].tolist(),
                              revision=self.trial.model.release.id,phase=self.trial.phase)
            self.grip=float(target[7])
            shown=target.copy()
            if self.guard:
                self.preview["empty_guard"]=self.guard
            info=self.write("prepare",self.preview)
            extra={}
            if self.guard:
                old=np.asarray(info["inherited"],dtype=float)
                remaining=float(info["remaining_rad"])
                budget=empty_budget(self.record.scene.right)
                if (old.shape!=(16,) or not np.isfinite(old).all()
                        or not 0<remaining<=budget or budget!=info["budget_rad"]):
                    raise ValueError("预览交接参考无效")
                shown=np.r_[old[8:15]+limited_delta(target[:7]-old[8:15],remaining),old[15]]
                # Show only what will change relative to the inherited setpoint.
                origin=old if l.get("static_release") else q
                path=self.record.scene.sweep(origin,shown[:7],l)
                extra=dict(first_target=old[8:].tolist(),remaining_rad=remaining,budget_rad=budget)
            self.expiry=stamp+8_000_000_000
            self.token=secrets.token_hex(16)
            notify("policy_ready",revision=self.preview["revision"],token=self.token,phase=self.trial.phase,path=path,start=q.tolist(),
                   start_offsets_deg=start_offsets_deg(q,self.ref),
                   goal=shown.tolist(),empty_guard=self.guard,seconds=self.duration,**extra,
                   remaining_ms=(self.expiry-time.monotonic_ns())/1e6)
            return {}
        with self.lock:
            permit=self.permit
        if self.trial.stop.is_set():raise ValueError("策略已撤销")
        if not self.claimed:
            if (mixed_exceeds(q-self.preview["start"],l,"pose_rad")
                    or np.any(abs(target-np.r_[self.preview["goal"],self.grip])[:len(self.seam)]>self.seam)):
                raise ValueError("起点或预测已偏离屏幕预览")
            if not permit:return {}
        if stamp>=permit:raise ValueError("操作者使能已超时")
        if not self.claimed:
            if self.trial.phase=="loaded":
                save(self.trial.path/"attempt.json",dict(revision=self.preview["revision"],
                     series=self.trial.series,criterion=self.criterion,condition=self.condition,
                     source="连续策略实际接管尝试",started_ns=time.time_ns()))
            self.trial.takeover_attempted=True
            ack=self.write("claim",dict(**self.preview,expires_ns=self.expiry,
                                                  permit_ns=permit,sensor_ns=sensor))
            self.claimed=True
            if l.get('_v6'):
                self.trial.record("handover.jsonl",dict(time_ns=time.monotonic_ns(),response=ack))
            self.armed_at=time.monotonic()
            notify("policy_running",phase=self.trial.phase,empty_guard=self.guard)
            return {}
        return self.write("step",dict(q=target.tolist(),permit_ns=permit,
                              sensor_ns=sensor,sent_ns=stamp))

    def close(self):
        self.trial.stop.set()
        with self.io_lock:
            if self.closed:return
            self.site.revoke()
            if not self.site.locked():raise ValueError("策略输出撤销未获确认")
            self.closed=True
