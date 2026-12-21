"""Bind a single preview and hold-to-run gesture to one active model generation."""
from dataclasses import dataclass
import math
import secrets
import time

import numpy as np


from execution import Site


@dataclass(frozen=True)
class Target:
    token: str
    generation: str
    revision: str
    start: tuple
    goal: tuple
    expires: float
    path: dict


class OneShot:
    def __init__(self,site=None,clock=time.monotonic):
        self.site=site if site is not None else Site()
        self.clock=clock
        self.target=None
        self.running=None
        self.challenge=None
        self.held=False
        self.watch=None
        self.stop_pending=False

    def cancel(self):
        self.target=self.running=self.challenge=None
        try:
            self.site.revoke()
        finally:
            if self.watch:
                self.watch.close()
                self.watch=None

    def release(self):
        self.cancel()
        self.held=False

    def require_locked(self):
        if self.running is not None or not self.site.locked():
            raise ValueError("执行侧尚未确认运动输出锁定")

    def ready(self):
        if self.stop_pending:raise ValueError("上次点动停稳未知，请先复核停稳")
        if self.site.blockers:
            raise ValueError("点动锁定："+"；".join(self.site.blockers))

    def stage(self,session,sample,chunk):
        self.target=None
        self.ready()
        self.require_locked()
        if self.held or session.active is None:
            raise ValueError("需松开使能并重新选择活动模型")
        model=session.active
        ref=model.release.reference
        start=np.array(sample["state"],dtype=float)
        chunk=np.asarray(chunk)
        if start.shape!=(16,) or chunk.shape!=(100,16) or not np.isfinite(start).all() or not np.isfinite(chunk).all():
            raise ValueError("状态或预测无效")
        if np.max(abs(start[8:15]-np.array(ref["start_state_median"])[8:15]))>.05:
            raise ValueError("右臂起姿超出参考中位数 ±0.05 rad")
        if not ref["start_state_min"][15]<=start[15]<=ref["start_state_max"][15]:
            raise ValueError("右夹爪起姿超出本模型的参考范围")
        goal=chunk[0,8:15]
        if np.any(goal<ref["action_min"][8:15]) or np.any(goal>ref["action_max"][8:15]):
            raise ValueError("候选关节目标超出模型参考范围")
        # Fixed left arm and both grippers. The plant checks the whole swept path,
        # fresh observations, overlapping predictions, tracking and calibrated bounds.
        path=self.site.preview_path(start,goal,{**sample,"generation":session.generation},chunk,model.release)
        lease=path["deadline"]
        if not math.isfinite(lease) or lease<=self.clock():
            raise ValueError("执行侧未签发新鲜的目标有效期")
        self.target=Target(path["nonce"],session.generation,model.release.id,tuple(start),tuple(goal),lease,path)
        return self.target

    def press(self,session,token):
        self.ready()
        t,self.target=self.target,None
        if self.held or not t or token!=t.token or session.generation!=t.generation or self.clock()>=t.expires:
            raise ValueError("确认无效或过期，请松开并重新预览")
        self.require_locked()
        if session.active is None or session.active.release.id!=t.revision:
            raise ValueError("模型版本已改变")
        self.held=True
        self.stop_pending=True
        # The independent owner atomically rechecks start pose, ownership, path,
        # timing and protections, then tracks only this fixed target with a deadman.
        try:
            self.site.begin_fixed_target(t)
            self.running=t
            self.challenge=secrets.token_hex(16)
            return self.challenge
        except BaseException:
            self.cancel()
            raise

    def heartbeat(self,token,challenge):
        if self.running is None or token!=self.running.token or challenge!=self.challenge or not self.held:
            raise ValueError("使能会话已失效")
        self.site.renew_deadman(token)
        self.challenge=secrets.token_hex(16)
        return self.challenge
