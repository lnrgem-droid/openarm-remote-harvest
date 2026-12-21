"""Time-indexed right-pull ACT targets. No hardware interfaces."""
import numpy as np

HZ=30
NS=1_000_000_000
REPLAN=10
BLEND=5
OVERLAP=10
MAX_PLAN_AGE_NS=2*REPLAN*NS//HZ
PAIR_NS=100_000_000
STATE_NS=50_000_000
EXEC_NS=90_000_000
GRIP_MARGIN=.05


def input_timing(sample,now):
    stamps=sample["state_ns"]
    cameras=list(sample["camera_ns"].values())
    if len(stamps)!=16 or len(cameras)!=3 or not all(type(s) is int and 0<s<=now for s in stamps+cameras):
        raise ValueError("状态或相机源时钟无效")
    return now-min(stamps),max(abs(c-j) for c in cameras for j in stamps)


class Timeline:
    def __init__(self):
        self.current=self.old=None
        self.switched_ns=0
        self.block_id=0

    @staticmethod
    def index(block,now):
        age=now-block[0]
        i=age*HZ//NS
        if age<0 or i>=100:
            raise ValueError("动作块已失效或状态时间超前")
        return i

    def replace(self,stamp,chunk,now,max_seam=None):
        chunk=np.asarray(chunk,dtype=float)
        if chunk.shape!=(100,16) or not np.isfinite(chunk).all():raise ValueError("无效动作块")
        if max_seam is not None and np.size(max_seam)!=7 and np.any((chunk[:,15] < -GRIP_MARGIN) | (chunk[:,15] > 1+GRIP_MARGIN)):
            raise ValueError("动作块夹爪预测超出允许范围")
        chunk=chunk.copy()
        # Compare and blend the gripper positions that can actually be issued.
        chunk[:,15]=np.clip(chunk[:,15],0.,1.)
        new=(stamp,chunk)
        j=self.index(new,now)
        if now-stamp>=MAX_PLAN_AGE_NS:raise ValueError("新动作块已过期")
        seam=None
        if self.current is not None:
            if stamp<=self.current[0] or now-self.current[0]>=MAX_PLAN_AGE_NS:
                raise ValueError("动作块重复、倒退或预测中断")
            i=self.index(self.current,now)
            seam=np.max(abs(self.current[1][i:i+OVERLAP,8:]-chunk[j:j+OVERLAP,8:]),axis=0)
            if max_seam is not None and np.any(seam[:7]>np.broadcast_to(np.atleast_1d(max_seam)[:7],(7,))):
                raise ValueError("新旧动作块关节接缝超过现场阈值")
        self.old,self.current=self.current,new
        self.switched_ns=now
        self.block_id+=1
        return None if seam is None else seam.tolist()

    def target(self,now,*,blend=True):
        if self.current is None or now-self.current[0]>=MAX_PLAN_AGE_NS:
            raise ValueError("等待新的有效动作块")
        i=self.index(self.current,now)
        q=self.current[1][i,8:].copy()
        k=(now-self.switched_ns)*HZ//NS
        if k<0:raise ValueError("策略时钟倒退")
        if blend and self.old is not None and k<BLEND:
            old=self.old[1][self.index(self.old,now),8:]
            q=old+(q-old)*((k+1)/BLEND)
        return i,q
