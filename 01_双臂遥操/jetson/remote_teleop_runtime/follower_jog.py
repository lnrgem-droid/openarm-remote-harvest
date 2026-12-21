"""Loaded inside the existing ROS follower. No publisher or CAN handle of its own."""
from collections import deque
import secrets
import time

import numpy as np
from .geometry import finite
from .site_config import Commission

NS = 1_000_000_000
EXPECTED_NAMES = {name for side in ("left","right") for name in
                  (*[f"openarm_{side}_joint{i}" for i in range(1,8)],f"openarm_{side}_finger_joint1")}


class JogAuthority:
    def __init__(self, grip_rad):
        self.grip = grip_rad
        self.phase = None
        self.owner = "teleop"
        self.lease = None
        self.prepared = None
        self.stop_pose = None
        self.contact_hold = False
        self.record = None
        self.sample_ns = 0
        self.samples = deque(maxlen=256)
        self.driver_ok = False
        self.modes = ()
        self.driver_epoch=()
        self.claim_epoch=()
        self.last_lease_end = 0
        self.command_ns = 0
        self.exit_until = 0

    def observed(self, node, msg):
        # The drive control loops supply the two independent acquisition times.
        # A repeated ROS publication must not advance a rest window or lease.
        try:
            tag, left, right, lm, rm, le, re = msg.header.frame_id.split("/")
            epochs=(int(le),int(re))
            if epochs!=self.driver_epoch:self.samples.clear()
            self.driver_epoch=epochs
            self.modes=(int(lm),int(rm))
            stamp = min(int(left),int(right))
            now = time.monotonic_ns()
            complete=(len(msg.name)==16 and set(msg.name)==EXPECTED_NAMES and
                      all(len(v)==16 and np.isfinite(v).all() for v in (msg.position,msg.velocity,msg.effort)))
            self.driver_ok = complete and tag=="act-v2" and max(int(left),int(right))<=now and 0<=now-stamp<=NS/30
            if not self.driver_ok or stamp<self.sample_ns:
                self.samples.clear()
                self.driver_ok=False
            elif stamp>self.sample_ns:
                if stamp-self.sample_ns>NS/30:
                    self.samples.clear()
                self.sample_ns=stamp
                self.samples.append((stamp,self.state(node),finite(node.velocities,(16,)).copy()))
        except (AttributeError,ValueError,TypeError):
            self.driver_ok=False
            self.samples.clear()

    def state(self,node):
        q = finite(node.positions,(16,)).copy()
        q[[7,15]] /= self.grip
        return q

    def saved_start(self, node, limits):
        """Compare follower feedback with the collection console's two saved measurements."""
        collection = node.collection
        measured = self.state(node)
        versions = []
        for side, label, saved, offset in (
                ("left", "左", collection.saved_left, 0), ("right", "右", collection.saved, 8)):
            if saved is None:
                raise ValueError(f"缺少{label}臂采集起始位")
            collection.validate_saved(saved, side)
            expected = finite(saved["actual"], (8,)).copy()
            versions.append((saved["saved_unix_s"], tuple(expected)))
            expected[7] /= self.grip
            error = abs(measured[offset:offset + 8] - expected)
            joint = int(np.argmax(error[:7]))
            if error[joint] > limits["pose_rad"]:
                raise ValueError(f"{label}臂 J{joint + 1} 未到保存起始位，偏差 {error[joint]:.4f} rad")
            if error[7] > limits["grip_fraction"]:
                raise ValueError(f"{label}夹爪未到保存起始开度，开度偏差 {error[7]:.3f}")
        return tuple(versions)

    def at_rest(self,l):
        if self.sample_ns-self.last_lease_end<500_000_000 or len(self.samples)<2 or self.sample_ns-self.samples[0][0]<500_000_000:
            raise ValueError("驱动反馈尚无连续 500 ms 停稳窗口")
        q0=self.samples[-1][1]
        for stamp,q,v in reversed(self.samples):
            if np.max(abs(q-q0))>l["rest_rad"] or np.max(abs(v))>l["rest_rad_s"]:
                raise ValueError("停稳窗口内检测到位移或速度")
            if self.sample_ns-stamp>=500_000_000:
                return

    def healthy(self,node,now):
        l=self.limits
        if (not node.enable_left or not self.driver_ok or not 0<=now-self.sample_ns<=NS*l["feedback_age_s"]
                or node.safety.get("state")!="RUNNING" or node.safety.get("fault_bits",1)
                or (self.owner=="model" and self.driver_epoch!=self.claim_epoch)
                or node.stop_intent or not 0<=now-node.safety_rx_ns<100_000_000
                or node.latest_action is None or not 0<=now-node.last_action_rx_ns<100_000_000):
            raise ValueError("双臂驱动、遥操链路或安全许可不新鲜")
        if np.any(abs(finite(node.efforts,(16,)))>l["effort_abs_max"]):
            self.stop(node,contact=True)
            raise ValueError("反馈力矩越限")
        self.record.valid()

    def stop(self,node,*,contact=False):
        if self.owner=="model":
            self.owner="hold"
            # If feedback was lost the independent driver latches its own hold.
            self.contact_hold=bool(self.phase and contact)
            self.stop_pose=list(self.selected)
            if self.driver_ok and (not self.phase or contact):
                self.stop_pose=list(node.positions)
                if self.phase:
                    self.stop_pose[7]=self.selected[7]
                    self.stop_pose[15]=self.selected[15]
            self.last_lease_end=time.monotonic_ns()
            self.lease=None
            node.clear_run_reference()

    def policy_path(self,q,target,start,l):
        path=self.record.scene.sweep(q,target,l)
        tips=np.asarray(path["links_xyz_m"])[:,-1,:]
        chain=self.record.scene.right
        interpolation=chain.reach*np.sum(abs(q[8:15]-target))/(2*(len(tips)-1))
        margin=path["required_margin_m"]+interpolation
        if (np.any(tips<np.asarray(l["tcp_min_m"])+margin) or np.any(tips>np.asarray(l["tcp_max_m"])-margin)
                or np.max(np.linalg.norm(tips-chain.points(start[8:15])[-1],axis=1))+interpolation>l["tool_m"]):
            raise ValueError("连续策略末端路径或停止余量超出现场范围")
        return path

    def policy_step(self,node,r,now,q):
        l=self.limits
        if (self.modes!=(1,1) or r["seq"]!=self.seq+1 or self.sample_ns<=self.last_sample
                or not 0<=now-r["sent_ns"]<=NS/30 or not now<r["permit_ns"]<=now+NS*l["heartbeat_s"]
                or now>=self.permit_ns or not now<r["sensor_ns"]<=now+100_000_000):
            raise ValueError("策略步失序、使能过期或驱动反馈未更新")
        dt=(r["sent_ns"]-self.command_ns)/NS
        target=finite(r["q"],(8,))
        if (not 0<dt<=1/30+l["jitter_s"] or not 0<=target[7]<=1
                or np.any(abs(target[:7]-self.start[8:15])>l["total_rad"])):
            raise ValueError("策略周期、夹爪范围或总位移越限")
        # The writer computes the issued setpoint; upstream supplies an absolute desired target.
        step=min(.02,l["step_rad"],dt*l["speed_rad_s"])
        grip_step=min(.05,l["grip_step"],dt*l["grip_speed_s"])
        max_step=np.array([step]*7+[grip_step])
        issued=self.last_right+np.clip(target-self.last_right,-max_step,max_step)
        self.tracking=np.where(abs(q[8:]-self.last_right)>np.r_[l["tracking_rad"],l["grip_tracking"]],self.tracking+1,0)
        if np.any(self.tracking>=3):
            self.stop(node,contact=True)
            raise ValueError("连续三次关节或夹爪跟随误差超限")
        self.policy_path(q,issued[:7],self.start,l)
        prev=q.copy()
        prev[8:]=self.last_right
        self.policy_path(prev,issued[:7],self.start,l)
        later=time.monotonic_ns()
        self.healthy(node,later)
        if (later>=min(self.permit_ns,r["permit_ns"],r["sensor_ns"],self.began+NS*l["duration_s"])
                or later-self.command_ns>=NS*l["heartbeat_s"] or later-r["sent_ns"]>NS/30):
            raise ValueError("验算后使能、周期或命令已过期")
        self.command_ns=r["sent_ns"]
        self.permit_ns=min(r["permit_ns"],r["sensor_ns"])
        self.last_sample=self.sample_ns
        self.seq=r["seq"]
        self.last_right=issued
        self.selected[8:15]=issued[:7].tolist()
        self.selected[15]=float(issued[7])*self.grip
        return dict(issued=issued.tolist(),sample_ns=self.sample_ns,state=q.tolist(),
                    effort=finite(node.efforts,(16,)).tolist(),seq=self.seq)

    def request(self,node,cmd,r,now):
        if self.record is None:
            self.record=Commission()
        self.record.valid()
        if r.get("config")!=self.record.digest:
            raise ValueError("执行端与写端验收记录不同")
        result=dict(act_protocol=1,policy_protocol=2,saved_start_protocol=1,owner=self.owner)
        if cmd=="act_status":
            return result
        if cmd=="act_rest":
            if self.owner!="hold" or self.modes!=(2,2) or not self.driver_ok or not 0<=now-self.sample_ns<=NS/30:
                raise ValueError("等待双臂驱动确认保持及新鲜实测")
            self.at_rest(self.limits)
            return dict(**result,window_ms=500,sample_ns=self.sample_ns)
        if cmd in ("act_prepare","act_policy_prepare"):
            self.prepared=None
            if self.owner not in ("teleop","hold"):
                raise ValueError("写权限仍被占用")
            phase=r["phase"] if cmd=="act_policy_prepare" else None
            if cmd=="act_policy_prepare" and phase not in ("empty","loaded"):raise ValueError("策略阶段无效")
            limits=self.record.limits(r["revision"],phase) if phase else self.record.limits(r["revision"])
            start=finite(r["start"],(16,))
            goal=finite(r["goal"],(7,))
            if np.max(abs(goal-start[8:15]))>limits["total_rad"]:
                raise ValueError("预览总位移越限")
            nonce=secrets.token_hex(16)
            self.limits=limits
            self.healthy(node,now)
            self.at_rest(limits)
            saved_start=self.saved_start(node,limits)
            if phase:
                if np.max(abs(self.state(node)-start))>limits["pose_rad"]:raise ValueError("预览起姿不一致")
                self.policy_path(start,goal,start,limits)
            self.prepared=(nonce,r["revision"],start,goal,now+int((8 if phase else limits["target_age_s"])*NS),phase,saved_start)
            return dict(**result,nonce=nonce)
        if cmd=="act_discard":
            if self.prepared and r.get("nonce")==self.prepared[0]:self.prepared=None
            return result
        if cmd in ("act_claim","act_policy_claim"):
            proof,self.prepared=self.prepared,None
            if (proof is None or r.get("nonce")!=proof[0] or r["revision"]!=proof[1]
                    or not np.array_equal(r["start"],proof[2]) or not np.array_equal(r["goal"],proof[3])
                    or now>=proof[4] or (cmd=="act_policy_claim")!=(proof[5] is not None)
                    or r.get("phase")!=proof[5]):
                raise ValueError("写端预览已撤销、已使用或过期")
            phase=proof[5]
            self.limits=l=self.record.limits(r["revision"],phase) if phase else self.record.limits(r["revision"])
            if self.owner not in ("hold","teleop") or not self.last_lease_end<r["expires_ns"] or now>=r["expires_ns"]:
                raise ValueError("写权限占用或候选已过期")
            self.healthy(node,now)
            if self.modes!=((0,0) if self.owner=="teleop" else (2,2)):
                raise ValueError("双臂驱动尚未确认控制权")
            self.at_rest(l)
            if self.saved_start(node,l) != proof[6]:
                raise ValueError("采集起始位已重新保存，请重新预览")
            s=node.collection.status(node.positions,node.latest_action.axes)
            if (s["left_mode"]!="FOLLOW" or s["right_mode"]!="FOLLOW" or s["recording"]
                    or s["left_align_active"] or s["right_master_align_active"] or s["left_master_align_active"]
                    or not s["right_master_align_detail"]["servo_released"] or not s["left_master_align_detail"]["servo_released"]):
                raise ValueError("请先结束采集、姿态返回或主臂伺服")
            q=self.state(node)
            start=finite(r["start"],(16,))
            goal=finite(r["goal"],(7,))
            old=finite(node.applied_axes,(16,)).copy()
            old[[7,15]]/=self.grip
            token=r["lease"]
            if not isinstance(token,str) or len(token)!=32 or any(c not in "0123456789abcdef" for c in token):
                raise ValueError("无效点动会话")
            if (np.max(abs(q-start))>l["pose_rad"] or np.max(abs(q-old))>l["handover_rad"]
                    or np.max(abs(goal-start[8:15]))>l["total_rad"]):
                raise ValueError("交接姿态、旧指令或总位移超限")
            self.record.scene.sweep(q,goal,l)
            now=time.monotonic_ns()
            self.healthy(node,now)
            if now>=r["expires_ns"]:
                raise ValueError("交接超时")
            if phase and not (now<r["permit_ns"]<=now+NS*l["heartbeat_s"] and now<r["sensor_ns"]<=now+100_000_000):
                raise ValueError("初次使能确认已过期")
            self.phase=phase
            if phase:
                self.permit_ns=min(r["permit_ns"],r["sensor_ns"])
                self.last_sample=self.sample_ns
                self.tracking=np.zeros(8,dtype=int)
                self.last_right=q[8:].copy()
            self.claim_epoch=self.driver_epoch
            self.start,self.goal=start,goal
            self.selected=list(node.positions)
            self.last_q=q[8:15].copy()
            self.lease=token
            self.owner="model"
            self.seq=0
            self.command_ns=self.began=now
            self.exit_until=0
            node.clear_run_reference()
        elif cmd=="act_handback":
            if self.owner!="hold":
                raise ValueError("请先停止点动")
            self.healthy(node,now)
            self.at_rest(self.limits)
            if np.max(abs(finite(node.latest_action.axes,(16,))-node.positions))>self.limits["handover_rad"]:
                raise ValueError("主从位置差超限，禁止归还遥操")
            # The following explicit RUN must still pass the existing watchdog.
            node.watchdog_command("hold")
            node.clear_run_reference()
            if self.modes!=(2,2):raise ValueError("驱动尚未确认保持")
            self.owner="returning"
            self.exit_until=time.monotonic_ns()+100_000_000
        elif cmd=="act_stop" and self.owner!="model":
            return result
        elif self.owner!="model" or r.get("lease")!=self.lease:
            raise ValueError("权限已撤销")
        elif cmd=="act_stop":
            self.stop(node)
        else:
            self.healthy(node,now)
            if now-self.command_ns>=NS*self.limits["heartbeat_s"]:
                raise ValueError("写端租约过期")
            q=self.state(node)
            result.update(state=q.tolist(),sample_ns=self.sample_ns)
            if cmd=="act_policy_step" and self.phase:
                result.update(self.policy_step(node,r,now,q))
            elif cmd=="act_step" and self.phase is None:
                if self.modes!=(1,1):raise ValueError("双臂驱动未应答点动接管")
                l=self.limits
                target=finite(r["q"],(7,))
                dt=(now-self.command_ns)/NS
                advance=target-self.last_q
                if (r["seq"]!=self.seq+1 or not 0<=now-r["sent_ns"]<=NS/30
                        or np.any(advance*(self.goal-self.last_q)<0)
                        or np.any(abs(advance)>abs(self.goal-self.last_q)+1e-10)
                        or np.max(abs(advance))>min(.02,l["step_rad"],l["speed_rad_s"]*dt)+1e-10
                        or np.any(abs(target-self.start[8:15])>l["total_rad"])):
                    raise ValueError("写端拒绝乱序、超时或越界目标")
                self.last_q=target.copy()
                self.selected[8:15]=target.tolist()
                self.command_ns=r["sent_ns"]
                self.seq=r["seq"]
            elif cmd!="act_feedback":
                raise ValueError("未知点动请求")
        result["owner"]=self.owner
        return result

    def arbitrate(self,node,teleop,now):
        if self.owner=="model":
            try:
                self.healthy(node,now)
                l=self.limits
                q=self.state(node)
                if (np.max(abs(q[:7]-self.start[:7]))>l["pose_rad"]
                        or abs(q[7]-self.start[7])>l["grip_fraction"]):
                    self.stop(node,contact=True)
                    raise ValueError("左臂或左夹爪实测位移越限")
                if (now-self.command_ns>=NS*l["heartbeat_s"] or now-self.began>=NS*l["duration_s"]
                        or (self.phase is None and abs(q[15]-self.start[15])>l["grip_fraction"])
                        or (self.phase and (now>=self.permit_ns or not 0<=q[15]<=1))
                        or np.max(abs(q[8:15]-self.start[8:15]))>l["total_rad"]):
                    raise ValueError("写端期限或实测位移越限")
                tag="act-run/"+str(self.command_ns)+"/"+self.lease
                if self.phase:tag+="/"+str(self.permit_ns)
                return list(self.selected),tag
            except Exception:
                self.stop(node)
        if self.owner=="returning":
            if self.driver_ok and 0<=now-self.sample_ns<=NS/30 and self.modes==(0,0):
                self.owner="teleop"
                return list(self.stop_pose),""
            if now<self.exit_until:
                return list(self.stop_pose),"act-exit"
            self.owner="hold"
        if self.owner=="hold":
            if (self.phase and not self.contact_hold and self.driver_ok
                    and 0<=now-self.sample_ns<=NS*self.limits["feedback_age_s"]
                    and np.any(abs(np.asarray(node.efforts))>self.limits["effort_abs_max"])):
                self.contact_hold=True
                self.stop_pose[:7]=node.positions[:7]
                self.stop_pose[8:15]=node.positions[8:15]
            return list(self.stop_pose),"act-hold-contact" if self.contact_hold else "act-hold"
        return teleop,""
