"""Loaded inside the existing ROS follower. No publisher or CAN handle of its own."""
from collections import deque
import secrets
import time

import numpy as np
from .geometry import finite
from .site_config import (model_start, model_range, require_pair, transfer_allowance, effort_violation,
                          RIGHT_PULL_REVISION, drive_trace, rest_window, mixed_exceeds)
from .site_config import Commission, EMPTY_GUARD, check_pull95, empty_guard, empty_budget, limited_delta

NS = 1_000_000_000
EXPECTED_NAMES = {name for side in ("left","right") for name in
                  (*[f"openarm_{side}_joint{i}" for i in range(1,8)],f"openarm_{side}_finger_joint1")}


class JogAuthority:
    def __init__(self, grip_rad):
        self.grip = grip_rad
        self.phase = None
        self.restricted = False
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
        self._source_times = None
        self._source_values = None
        self._window_starts = deque(maxlen=self.samples.maxlen)
        self.telemetry=None
        self.history=deque(maxlen=256)
        self.fault_reason=None
        self.claim_epoch=()
        self.last_lease_end = 0
        self.rest_sessions = None
        self.command_ns = 0
        self.exit_until = 0

    def observed(self, node, msg):
        # The drive control loops supply the two independent acquisition times.
        # A repeated ROS publication must not advance a rest window or lease.
        try:
            fields=msg.header.frame_id.split("/")
            tag, left, right, lm, rm, le, re = fields[:7]
            trace=drive_trace(fields) if tag=="act-v6" else None
            if trace is None and len(fields)!=7:
                raise ValueError("反馈协议无效")
            if trace is None or self.telemetry is None:
                self.history.clear()
            if self.telemetry is not None and trace is not None and self._source_times is not None:
                for i,a in enumerate(trace):
                    if (int(fields[1+i])==self._source_times[i] and
                            (a["motor_q"],a["motor_dq"])!=(self.telemetry[i]["motor_q"],self.telemetry[i]["motor_dq"])):
                        raise ValueError("相同时间夹爪反馈冲突")
            self.telemetry=trace
            epochs=(int(le),int(re))
            source=(int(left), int(right))
            modes=(int(lm),int(rm))
            now=time.monotonic_ns()
            if (len(msg.name)!=16 or set(msg.name)!=EXPECTED_NAMES or tag not in ("act-v2","act-v6")
                    or min(epochs+source)<=0 or max(source)>now or now-min(source)>NS/30
                    or not all(len(v)==16 and np.isfinite(v).all()
                               for v in (msg.position,msg.velocity,msg.effort))):
                raise ValueError("无效驱动反馈")
            raw = dict(zip(msg.name,zip(msg.position,msg.velocity,msg.effort)))
            values = tuple(tuple(raw[k] for k in sorted(raw) if k.startswith("openarm_"+side+"_"))
                           for side in ("left","right"))
            if epochs!=self.driver_epoch or modes!=self.modes:
                self.history.clear()
                self.samples.clear()
                self._window_starts.clear()
                if epochs!=self.driver_epoch:
                    self._source_times = None
            if self._source_times is not None:
                for i,(old,new) in enumerate(zip(self._source_times,source)):
                    if new<old or (new==old and values[i]!=self._source_values[i]):
                        raise ValueError("驱动时间倒退或同一采样值冲突")
                    if new-old>NS/30:
                        self.history.clear()
                        self.samples.clear()
                        self._window_starts.clear()
            if trace is not None and modes==(0,0):
                # In FOLLOW, a new joint sample alone cannot bridge a lost
                # safety session. Require a whole fresh window after recovery.
                s=node.safety
                sessions=(s.get('leader_session_id'),s.get('watchdog_session_id'))
                if (s.get('state')!='RUNNING' or s.get('fault_bits')!=0
                        or not all(type(x) is int and x>0 for x in sessions)
                        or node.stop_intent or not 0<=now-node.safety_rx_ns<100_000_000
                        or node.latest_action is None or not 0<=now-node.last_action_rx_ns<100_000_000
                        or node.latest_action.session_id!=sessions[0]):
                    self.rest_sessions=None
                    raise ValueError('停稳观察中断，控制器或心跳无效')
                if sessions!=self.rest_sessions:self.history.clear()
                self.rest_sessions=sessions
            new_data = self._source_times!=source
            self.driver_epoch,self.modes=epochs,modes
            self._source_times,self._source_values=source,values
            stamp=min(source)
            if stamp<self.sample_ns:
                raise ValueError("驱动时间倒退")
            if self.owner=='model' and self.limits.get('_v6') and (trace is None or epochs!=self.claim_epoch):
                raise ValueError("驱动版本或会话中断")
            self.driver_ok=True
            if new_data:
                if stamp-self.sample_ns>NS/30:
                    self.samples.clear()
                    self._window_starts.clear()
                v=finite(node.velocities,(16,)).copy()
                for side,offset in (("left",0),("right",8)):
                    for j in range(7):
                        if raw[f"openarm_{side}_joint{j+1}"][1]!=v[offset+j]:
                            raise ValueError("速度反馈源不一致")
                if trace is not None:
                    for i,(side,idx) in enumerate((('left',7),('right',15))):
                        finger=raw['openarm_'+side+'_finger_joint1']
                        if (not 0<=finger[0]<=.044 or not 0<=trace[i]['motor_q']/self.grip<=1
                                or abs(finger[0]/.044-trace[i]['motor_q']/self.grip)>1e-9
                                or abs(finger[1]*self.grip/.044-trace[i]['motor_dq'])>1e-9):
                            raise ValueError("夹爪位置或速度单位不匹配")
                        v[idx]=trace[i]['motor_dq']
                    eff=finite(node.efforts,(16,)).copy()
                    feedback=self.state(node)
                    for side,offset in (('left',0),('right',8)):
                        for j in range(8):
                            name='openarm_'+side+('_joint'+str(j+1) if j<7 else '_finger_joint1')
                            pos,_,tau=raw[name]
                            if eff[offset+j]!=tau or abs(feedback[offset+j]-(pos if j<7 else pos/.044))>1e-10:
                                raise ValueError("驱动反馈来源不一致")
                    self.history.append((source,now,feedback,v,eff,trace))
                    self.sample_ns=stamp
                    self.samples.append((stamp,feedback,v))
                    self._window_starts.append(max(source))
                    if self.owner=='model' and self.limits.get('_v6'):
                        self.check_drive(node)
                        self.check_restricted(feedback)
                        self.record.scene.in_cell(feedback,self.limits)
                        excess=effort_violation(eff,self.limits)
                        if excess:
                            self.stop(node,contact=True)
                            raise ValueError("瞬时"+excess)
                    return
                # The node copies seven rates on each side. Never infer zero
                # finger speed merely because a slot was not populated.
                for side,i in (("left",7),("right",15)):
                    finger=raw["openarm_"+side+"_finger_joint1"][1]
                    if finger!=0 or v[i]!=0:
                        self.samples.clear()
                        self._window_starts.clear()
                        self.sample_ns=stamp
                        return
                self.sample_ns=stamp
                self.samples.append((stamp,self.state(node),v))
                self._window_starts.append(max(source))
        except (AttributeError,ValueError,TypeError,KeyError,OverflowError,IndexError) as exc:
            self.fault_reason=str(exc)
            self.driver_ok=False
            self.history.clear()
            if self.owner=="model":
                self.stop(node)
            self.samples.clear()
            self._window_starts.clear()

    def state(self,node):
        q = finite(node.positions,(16,)).copy()
        q[[7,15]] /= self.grip
        return q

    def saved_start(self, node, limits, preview=None, *, pin95=False):
        """Compare follower feedback with the collection console's two saved measurements."""
        collection = node.collection
        measured = self.state(node)
        if limits.get('_v6') or pin95:
            if self.grip!=-1.0472:
                raise ValueError('夹爪标定与第95条不同')
            require_pair(collection.saved_left,collection.saved)
            collection.verify_95_files()
            for a in (measured,preview):
                model_start(a[8:16],"写端")
                model_range(a)
        versions = []
        for side, label, saved, offset in (
                ("left", "左", collection.saved_left, 0), ("right", "右", collection.saved, 8)):
            if saved is None:
                raise ValueError(f"缺少{label}臂采集起始位")
            collection.validate_saved(saved, side)
            expected = finite(saved["actual"], (8,)).copy()
            expected[7] /= self.grip
            # The restricted policy supplies preview at both prepare and claim.
            # Keep the live bilateral saved-pose checks below as a separate gate.
            # The new joint report already checks the right seven axes against
            # the certified start cell and the original training window.
            boxed=(limits.get("_v6") and limits.get("_start95_box") is not None
                   and preview is not None and side=="right")
            if preview is not None and side == "right":
                check_pull95(expected, limits, "现场保存位")
                check_pull95(preview[8:16], limits, "预览起姿")
                check_pull95(measured[8:16], limits, "当前实测")
            if preview is not None:
                pose=preview[offset:offset+8]
                if (not 0 <= pose[7] <= 1 or not 0 <= measured[offset+7] <= 1
                        or not 0 <= expected[7] <= 1
                        or (not boxed and np.max(abs(pose[:7]-expected[:7]))>limits["pose_rad"])
                        or abs(pose[7]-expected[7])>limits["grip_fraction"]):
                    raise ValueError(f"{label}臂预览起姿或夹爪超出保存范围")
            error = abs(measured[offset:offset + 8] - expected)
            joint = int(np.argmax(error[:7]))
            if not boxed and error[joint] > limits["pose_rad"]:
                raise ValueError(f"{label}臂 J{joint + 1} 未到保存起始位，偏差 {error[joint]:.4f} rad")
            if error[7] > limits["grip_fraction"]:
                raise ValueError(f"{label}夹爪未到保存起始开度，开度偏差 {error[7]:.3f}")
            if any(k not in saved for k in ("robot","saved_unix_s","schema_version","target","leader")):
                raise ValueError(f"{label}臂未到保存位核验要求，保存记录字段不完整")
            versions.append((saved["saved_unix_s"], saved["robot"], saved["schema_version"],
                             tuple(finite(saved["actual"],(8,))),tuple(finite(saved["target"],(8,))),
                             tuple(finite(saved["leader"],(8,)))))
        return tuple(versions)

    def check_drive(self,node):
        c=self.limits['commissioning']
        if tuple(c['drive_epoch'])!=self.driver_epoch:
            raise ValueError('驱动重启或验收版本不同')
        if not self.telemetry or any(a['scale']!=c['stop_kp_scale'] for a in self.telemetry):
            raise ValueError("双侧v6驱动或停机刚度不匹配")
        if np.any(np.abs([j[3] for a in self.telemetry for j in a['axes']])>c['drive_torque_abs_nm']):
            self.stop(node,contact=True)
            raise ValueError("驱动器力矩超限")
        if self.owner=='teleop' and self.rest_sessions!=(
                node.safety.get('leader_session_id'),node.safety.get('watchdog_session_id')):
            raise ValueError('停稳观察期间主从会话已改变')
        if self.owner=='model':
            if self.seq>0 and any(not a['verified'] for a in self.telemetry):
                raise ValueError("连续协议丢失")
            q=self.state(node)
            model_range(q)
            if any(not a['assist'] for a in self.telemetry):
                raise ValueError("跟踪辅助失效")
            if not self.seq:
                for i,t in enumerate(self.telemetry):
                    if t['assist']!=self.before[i]['assist']:
                        raise ValueError('跟踪辅助切换')
                    for j,(x,y) in enumerate(zip(t['axes'],self.before[i]['axes'])):
                        if abs((x[1]+x[2])-(y[1]+y[2]))>c['switch_feedforward_nm'][7*i+j]:
                            raise ValueError('重力及辅助切换量超限')

    def drive_reference(self,raw,stamp,trace=None):
        for a,k in zip(self.telemetry if trace is None else trace,(0,8)):
            if (a['source']!=stamp or a['verified']!=(stamp>0) or not a['assist']
                    or not np.allclose([j[0] for j in a['axes']],raw[k:k+7],rtol=0,atol=1e-12)
                    or abs(a['grip']-raw[k+7]/self.grip)>1e-12):
                raise ValueError("插值、辅助或双侧驱动未确认当前指令")

    def start_rest(self,node,l):
        # One live tail, read in place. A pre-load or cached result cannot authorize motion.
        if l.get('_v6'):
            if self.owner!="teleop" or self.modes!=(0,0) or not self.driver_ok:
                raise ValueError("接管前缺少新鲜双侧遥操反馈")
            sessions=(node.safety.get("leader_session_id"),node.safety.get("watchdog_session_id"))
            if None in sessions or self.rest_sessions!=sessions:
                raise ValueError("停稳观察期间主从会话已改变")
        return self.at_rest(l)

    def at_rest(self,l):
        if l.get('_v6'):
            if tuple(l['commissioning']['drive_epoch'])!=self.driver_epoch:
                raise ValueError('停稳窗口驱动编号与现场验收不同')
            return rest_window(self.history,l,time.monotonic_ns(),self.last_lease_end)
        for name in ("rest_rad_s","rest_rad"):
            value=l.get(name)
            if (type(value) not in (int,float) or not np.isfinite(value)
                    or value<0 or (name=="rest_rad_s" and value==0)):
                raise ValueError("停稳阈值无效")
        if (not self.driver_ok or self.sample_ns-self.last_lease_end<500_000_000
                or len(self.samples)<2 or len(self.samples)!=len(self._window_starts)
                or self.samples[-1][0]!=self.sample_ns):
            raise ValueError("驱动反馈尚无连续 500 ms 停稳窗口")
        q0=self.samples[-1][1]
        for (stamp,q,v),start in zip(reversed(self.samples),reversed(self._window_starts)):
            if stamp<self.last_lease_end:
                break
            axis=int(np.argmax(abs(v)))
            if abs(v[axis])>l["rest_rad_s"]:
                side="左" if axis<8 else "右"
                raise ValueError(f"停稳速度超限 {side} J{1+axis%8} {abs(v[axis]):.6f} rad/s")
            if np.max(abs(q-q0))>l["rest_rad"]:
                raise ValueError("停稳窗口位移超限")
            if self.sample_ns-start>=500_000_000:
                return
        raise ValueError("双侧共同采样时间不足 500 ms")

    def check_link(self,node,now,l):
        if (not node.enable_left or not self.driver_ok or not 0<=now-self.sample_ns<=NS*l["feedback_age_s"]
                or node.safety.get("state")!="RUNNING" or node.safety.get("fault_bits")!=0
                or (self.owner=="model" and self.driver_epoch!=self.claim_epoch)
                or node.stop_intent or not 0<=now-node.safety_rx_ns<100_000_000
                or node.latest_action is None or not 0<=now-node.last_action_rx_ns<100_000_000):
            raise ValueError("双臂驱动、遥操链路或安全许可不新鲜")

    def healthy(self,node,now):
        l=self.limits
        self.check_link(node,now,l)
        excess=effort_violation(node.efforts,l)
        if excess:
            self.stop(node,contact=True)
            raise ValueError(excess)
        if l.get('_v6'):
            self.check_drive(node)
            self.record.scene.in_cell(self.state(node),l)
        self.record.valid()

    def stop(self,node,*,contact=False):
        if self.owner=="model":
            self.owner="hold"
            # If feedback was lost the independent driver latches its own hold.
            self.contact_hold=bool(self.phase and contact)
            self.stop_pose=list(self.selected)
            if self.driver_ok and (not self.phase or contact or self.limits.get("_v6")):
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

    def static_corridor(self,q,goal,l):
        # Geometry still covers every point between feedback and the setpoint.
        # The static offset is neither an issued increment nor measured travel.
        scene=self.record.scene
        scene.in_cell(q,l)
        end=q.copy()
        end[8:15]=goal
        scene.in_cell(end,l)
        if scene.workspace_review(q,goal,l)["outside_axes"]:
            raise ValueError("交接静差区间超出工作区或停止余量")

    def check_restricted(self,q):
        self.check_window(q,self.anchor,self.budget)
        if self.limits.get("_v6") and self.limits.get("static_release"):
            if np.any(abs(q-self.anchor)>self.switch_bound+self.issued_travel):
                raise ValueError("实测交接位移超出核定释放上界")
            self.policy_path(q,q[8:15],self.anchor,self.limits)

    @staticmethod
    def check_window(q,anchor,budget):
        if (np.abs(q[8:15]-anchor[8:15]).sum() > budget
                or np.max(np.abs(q[:7]-anchor[:7])) > np.deg2rad(.2)
                or np.max(np.abs(q[[7,15]]-anchor[[7,15]])) > .01):
            raise ValueError("限动空载实测位移超限")

    def transfer_session(self,node):
        ids=(node.latest_action.session_id,node.safety.get("watchdog_session_id"))
        if (any(type(v) is not int or v<=0 for v in ids)
                or node.safety.get("leader_session_id")!=ids[0]
                or node.applied_session!=ids[0] or len(self.driver_epoch)!=2):
            raise ValueError("交接会话与已发布目标不一致")
        return ids+self.driver_epoch

    def transfer_proof(self,node):
        # Slot 7/15 remain raw radians here. Compare the actual published values,
        # not a presentation rounded for the UI or a synthetic measured target.
        status=node.collection.status(node.positions,node.latest_action.axes)
        if (self.owner!="teleop" or node.collection.standard_home.busy is not False
                or node.collection.calibration.active is not False
                or status["left_mode"]!="FOLLOW" or status["right_mode"]!="FOLLOW"
                or status["return_phase"]!="idle" or status["transitioning_arms"]!=[]
                or status["right_servo_release_pending"] is not False
                or status["right_servo_release_required"] is not False
                or status["recording"] or status["left_align_active"]
                or status["left_master_align_active"] or status["right_master_align_active"]
                or status["right_master_align_detail"]["servo_released"] is not True
                or status["left_master_align_detail"]["servo_released"] is not True
                or self.modes!=((0,0) if self.owner=="teleop" else (2,2))):
            raise ValueError("限动交接需结束回位和保持过渡，确认主臂释放")
        return (self.transfer_session(node),self.owner,self.modes,
                tuple(finite(node.applied_axes,(16,))))

    transfer_gap=staticmethod(transfer_allowance)

    def transfer_check(self,node,q,old,start,goal,l):
        budget=empty_budget(self.record.scene.right)
        try:
            remaining=self.transfer_gap(q,old,l,budget)
        except ValueError as exc:
            # Explain an already rejected handoff, never spend this floor again.
            if l.get("static_release") is None:
                saved=finite(node.collection.saved["actual"],(8,))
                if l.get("_v6") and l.get("_start95_box") is not None:
                    lo,hi=finite(l["_start95_box"],(2,7))
                    floor=np.maximum(0.,np.maximum(lo-old[8:15],old[8:15]-hi)).sum()
                else:
                    floor=np.maximum(abs(old[8:15]-saved[:7])-l["pose_rad"],0.).sum()
                if floor>=budget:
                    raise ValueError(f"{exc}。诊断：固定指令在保存范围内最小静差 {np.degrees(floor):.3f}°") from exc
            raise
        self.check_window(start,q,budget)
        certified=l.get("static_release") is not None
        if certified and not l.get("_v6"):
            raise ValueError("未核定的静差模型")
        if l.get('_v6'):
            self.drive_reference(node.applied_axes,0)
            model_range(q,old[8:15])
            model_range(q,goal)
            if certified:
                # The certificate and current gap were validated by transfer_gap.
                # Check each reference and all signed gaps over that same tail.
                tail=[]
                for row in reversed(self.history):
                    self.drive_reference(node.applied_axes,0,row[5])
                    tail.append(row[2])
                    if self.sample_ns-max(row[0])>=500_000_000:break
                else:raise ValueError("交接静差缺少共同停稳窗口")
                gaps=old-finite(tail,(len(tail),16))
                proof=l["static_release"]
                if np.any(gaps<proof["gap_min"]) or np.any(gaps>proof["gap_max"]):
                    raise ValueError("停稳窗口静差超出核定范围")
            # Raw proposal was independently checked against model and total limits.
            # Only the inherited target and budget-clamped segment can be issued.
            goal=old[8:15]+limited_delta(goal-old[8:15],remaining)
        # Only a calibrated, verified unchanged command is a distinct origin.
        # Always check the full corridor against the physical workspace.
        if certified:
            self.static_corridor(q,old[8:15],l)
            self.static_corridor(q,goal,l)
            self.policy_path(q,q[8:15],start,l)
        else:
            self.policy_path(q,goal,start,l)
        if np.any(old[[7,15]]<0) or np.any(old[[7,15]]>1):
            raise ValueError("限动空载原夹爪目标越界")
        if (np.max(abs(old[:7]-start[:7]))>l["pose_rad"]
                or abs(old[7]-start[7])>l["grip_fraction"]
                or np.max(abs(old[8:15]-start[8:15]))>l["total_rad"]):
            raise ValueError("限动空载原目标超出保持范围")
        self.record.scene.left.points(old[:7])
        if not certified:
            self.policy_path(q,old[8:15],start,l)
        self.policy_path(old,goal,old if certified else start,l)
        return budget,remaining

    def policy_step(self,node,r,now,q):
        l=self.limits
        if self.restricted:
            if (self.modes!=(5,5) or self.sample_ns<=self.began
                    or self.transfer_session(node)!=self.claim_session
                    or not np.array_equal(node.applied_axes,self.selected)):
                self.stop(node)
                raise ValueError("双驱动尚未确认连续交接或已发布指令变化")
        if (self.modes!=((5,5) if self.restricted else (1,1)) or r["seq"]!=self.seq+1 or self.sample_ns<=self.last_sample
                or not 0<=now-r["sent_ns"]<=NS/30 or not now<r["permit_ns"]<=now+NS*l["heartbeat_s"]
                or now>=self.permit_ns or not now<r["sensor_ns"]<=now+100_000_000):
            raise ValueError("策略步失序、使能过期或驱动反馈未更新")
        if l.get('_v6'):
            try:self.drive_reference(self.selected,self.command_ns)
            except ValueError:
                self.stop(node)
                raise
        dt=(r["sent_ns"]-self.command_ns)/NS
        target=finite(r["q"],(8,))
        if (not 0<dt<=1/30+l["jitter_s"] or not 0<=target[7]<=1
                or np.any(abs(target[:7]-self.start[8:15])>l["total_rad"])):
            raise ValueError("策略周期、夹爪范围或总位移越限")
        # The writer computes the issued setpoint; upstream supplies an absolute desired target.
        step=min(.02,l["step_rad"],dt*l["speed_rad_s"])
        if l.get("_v6") and not self.restricted:
            raise ValueError("第95条空载夹爪必须锁定")
        grip_step=0. if self.restricted else min(.05,l["grip_step"],dt*l["grip_speed_s"])
        max_step=np.array([step]*7+[grip_step])
        issued=self.last_right+np.clip(target-self.last_right,-max_step,max_step)
        if self.restricted:
            self.check_restricted(q)
            # Reversals consume the same budget. There is no catch-up after a delay.
            allowed=min(self.remaining,self.budget*min(dt,1/30,(now-self.last_issue_ns)/NS))
            # The first acknowledged policy cycle is a zero-increment frame.
            # No elapsed time accumulates to allow catch-up on the next cycle.
            if self.seq==0:
                allowed=0.
            change=limited_delta(issued[:7]-self.last_right[:7],allowed)
            issued[:7]=self.last_right[:7]+change
            issued[7]=self.last_right[7]
        self.tracking=np.where(abs(q[8:]-self.last_right)>np.r_[l["tracking_rad"],l["grip_tracking"]],self.tracking+1,0)
        if np.any(self.tracking>=3):
            self.stop(node,contact=True)
            raise ValueError("连续三次关节或夹爪跟随误差超限")
        if l.get('_v6'):
            model_range(q,issued[:7])
            if np.any(abs(issued[:7]-q[8:15])>.20):
                raise ValueError("超出遥操0.20 rad跟踪上限")
        if self.restricted and l.get("static_release"):
            self.static_corridor(q,issued[:7],l)
        else:
            self.policy_path(q,issued[:7],self.start,l)
        prev=q.copy()
        prev[8:]=self.last_right
        origin=self.command_origin if self.restricted and l.get("static_release") else self.start
        self.policy_path(prev,issued[:7],origin,l)
        if l.get('_v6'):
            inherited=finite(self.selected,(16,)).copy()
            inherited[[7,15]]/=self.grip
            if not np.array_equal(inherited,prev):
                self.policy_path(inherited,issued[:7],origin,l)
        later=time.monotonic_ns()
        self.healthy(node,later)
        if (later>=min(self.permit_ns,r["permit_ns"],r["sensor_ns"],self.began+NS*l["duration_s"])
                or later-self.command_ns>=NS*l["heartbeat_s"] or later-r["sent_ns"]>NS/30):
            raise ValueError("验算后使能、周期或命令已过期")
        self.command_ns=r["sent_ns"]
        self.permit_ns=min(r["permit_ns"],r["sensor_ns"])
        if self.restricted:
            self.permit_ns=min(self.permit_ns,self.began+int(NS*l["duration_s"]))
        self.last_sample=self.sample_ns
        self.seq=r["seq"]
        if self.restricted:
            increment=float(abs(issued[:7]-self.last_right[:7]).sum())
            self.issued_travel[8:15]+=abs(issued[:7]-self.last_right[:7])
            self.remaining=max(0.,self.remaining-increment)
            self.last_issue_ns=later
        self.last_right=issued
        self.selected[8:15]=issued[:7].tolist()
        if not self.restricted:
            self.selected[15]=float(issued[7])*self.grip
        audit={}
        if l.get('_v6'):
            audit=dict(drive=self.telemetry,source_ns=self._source_times,static_gap=self.static_gap,
                       actual_delta=(q-self.anchor).tolist(),reserved_rad=self.reserved,
                       cumulative_command_rad=self.budget-self.reserved-self.remaining,
                       remaining_rad=self.remaining,command_ns=self.command_ns)
        return dict(**audit,issued=issued.tolist(),sample_ns=self.sample_ns,state=q.tolist(),
                    effort=finite(node.efforts,(16,)).tolist(),seq=self.seq)

    def request(self,node,cmd,r,now):
        if self.record is None:
            self.record=Commission()
        self.record.valid()
        if r.get("config")!=self.record.digest:
            raise ValueError("执行端与写端验收记录不同")
        result=dict(act_protocol=1,policy_protocol=2,saved_start_protocol=1,owner=self.owner,
                    empty_guard=EMPTY_GUARD,read_only_split=1)
        if cmd=="act_status":
            result["last_fault"]=self.fault_reason
            return result
        if cmd=="act_stationary":
            if (self.owner!="teleop" or self.modes!=(0,0) or not self.driver_ok
                    or r.get("empty_guard")!=EMPTY_GUARD):
                raise ValueError("缺少新鲜双侧停稳反馈")
            l=self.record.limits(RIGHT_PULL_REVISION,"empty")
            if not l.get('_v6'):
                raise ValueError('缺少v6停稳核定')
            self.check_link(node,now,l)
            return dict(**result,**self.start_rest(node,l))
        if cmd=="act_rest":
            if self.owner!="hold" or self.modes!=(2,2) or not self.driver_ok or not 0<=now-self.sample_ns<=NS/30:
                raise ValueError("等待双臂驱动确认保持及新鲜实测")
            if self.limits.get('_v6'):
                self.healthy(node,now)
                if any(a['verified'] is not True for a in self.telemetry):
                    raise ValueError("双驱动停止未经确认")
                return dict(**result,**self.at_rest(self.limits),drive=self.telemetry,reason=self.fault_reason)
            self.at_rest(self.limits)
            return dict(**result,window_ms=500,sample_ns=self.sample_ns)
        if cmd in ("act_prepare","act_policy_prepare"):
            self.prepared=None
            if self.owner not in ("teleop","hold"):
                raise ValueError("写权限仍被占用")
            phase=r["phase"] if cmd=="act_policy_prepare" else None
            if r.get("empty_guard") != empty_guard(r["revision"],phase):
                raise ValueError("空载限动协议不一致")
            if cmd=="act_policy_prepare" and phase not in ("empty","loaded"):raise ValueError("策略阶段无效")
            limits=self.record.limits(r["revision"],phase) if phase else self.record.limits(r["revision"])
            start=finite(r["start"],(16,))
            goal=finite(r["goal"],(7,))
            if np.max(abs(goal-start[8:15]))>limits["total_rad"]:
                raise ValueError("预览总位移越限")
            nonce=secrets.token_hex(16)
            self.limits=limits
            self.healthy(node,now)
            self.start_rest(node,limits)
            guard=empty_guard(r["revision"],phase)
            pin95=phase is None and r["revision"]==RIGHT_PULL_REVISION
            saved_start=self.saved_start(node,limits,start if guard or pin95 else None,pin95=pin95)
            if phase:
                if mixed_exceeds(self.state(node)-start,limits,"pose_rad"):raise ValueError("预览起姿不一致")
                self.policy_path(start,start[8:15] if limits.get('_v6') else goal,start,limits)
            binding=self.transfer_proof(node) if guard else None
            if guard:
                old=np.array(binding[3],float)
                old[[7,15]]/=self.grip
                q=self.state(node)
                budget,remaining=self.transfer_check(node,q,old,start,goal,limits)
                self.healthy(node,time.monotonic_ns())
                result.update(inherited=old.tolist(),remaining_rad=remaining,budget_rad=budget)
            self.prepared=(nonce,r["revision"],start.copy(),goal.copy(),
                           now+int((8 if phase else limits["target_age_s"])*NS),phase,
                           saved_start,binding,self.sample_ns,result.get("remaining_rad"))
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
            guard=empty_guard(r["revision"],phase)
            if r.get("empty_guard") != guard:
                raise ValueError("空载限动协议不一致")
            self.limits=l=self.record.limits(r["revision"],phase) if phase else self.record.limits(r["revision"])
            if self.owner not in ("hold","teleop") or not self.last_lease_end<r["expires_ns"] or now>=r["expires_ns"]:
                raise ValueError("写权限占用或候选已过期")
            self.healthy(node,now)
            if self.modes!=((0,0) if self.owner=="teleop" else (2,2)):
                raise ValueError("双臂驱动尚未确认控制权")
            self.start_rest(node,l)
            pin95=phase is None and r["revision"]==RIGHT_PULL_REVISION
            if self.saved_start(node,l,proof[2] if guard or pin95 else None,pin95=pin95) != proof[6]:
                raise ValueError("采集起始位已重新保存，请重新预览")
            if not guard:s=node.collection.status(node.positions,node.latest_action.axes)
            if not guard and (s["left_mode"]!="FOLLOW" or s["right_mode"]!="FOLLOW" or s["recording"]
                    or s["left_align_active"] or s["right_master_align_active"] or s["left_master_align_active"]
                    or not s["right_master_align_detail"]["servo_released"] or not s["left_master_align_detail"]["servo_released"]):
                raise ValueError("请先结束采集、姿态返回或主臂伺服")
            q=self.state(node)
            start=finite(r["start"],(16,))
            goal=finite(r["goal"],(7,))
            if guard and (self.transfer_proof(node)!=proof[7] or self.sample_ns<=proof[8]):
                raise ValueError("交接参考、驱动或会话变化，或未取得新反馈，需重新预览")
            raw_old=finite(node.applied_axes,(16,)).copy()
            old=raw_old.copy()
            old[[7,15]]/=self.grip
            token=r["lease"]
            if not isinstance(token,str) or len(token)!=32 or any(c not in "0123456789abcdef" for c in token):
                raise ValueError("无效点动会话")
            if guard:
                budget,remaining=self.transfer_check(node,q,old,start,goal,l)
            if (mixed_exceeds(q-start,l,"pose_rad") or (not guard and mixed_exceeds(q-old,l,"handover_rad"))
                    or np.max(abs(goal-start[8:15]))>l["total_rad"]):
                raise ValueError("交接姿态、旧指令或总位移超限")
            self.record.scene.sweep(q,q[8:15] if l.get("_v6") else goal,l)
            if guard:
                self.anchor=q.copy()
                self.command_origin=old.copy()
                self.issued_travel=np.zeros(16)
                if l.get("static_release"):
                    self.switch_bound=finite(l["static_release"]["release_bound"],(16,))
                self.budget=budget
                self.remaining=min(remaining,proof[9])  # never enlarge the reviewed allowance
                self.limits=l=dict(l,duration_s=min(1.,l["duration_s"]))
            now=time.monotonic_ns()
            self.healthy(node,now)
            if guard:
                if (self.transfer_proof(node)!=proof[7] or not np.array_equal(self.state(node),q)
                        or self.sample_ns!=self.samples[-1][0]):
                    raise ValueError("验算期间交接参考改变")
                self.claim_session=proof[7][0]
                if l.get('_v6'):
                    self.before=self.telemetry
                    self.reserved=budget-self.remaining
                    self.static_gap=(old-q).tolist()
                    result.update(static_gap=self.static_gap,reserved_rad=self.reserved,pre_drive=self.before,
                                  actual=q.tolist(),inherited=old.tolist(),source_ns=self._source_times)
            if now>=min(proof[4],r["expires_ns"]):
                raise ValueError("交接超时")
            if phase and not (now<r["permit_ns"]<=now+NS*l["heartbeat_s"] and now<r["sensor_ns"]<=now+100_000_000):
                raise ValueError("初次使能确认已过期")
            self.fault_reason=None
            self.phase=phase
            self.restricted=bool(guard)
            self.last_issue_ns=now
            if phase:
                self.permit_ns=min(r["permit_ns"],r["sensor_ns"])
                if self.restricted:
                    self.permit_ns=min(self.permit_ns,now+int(NS*l["duration_s"]))
                self.last_sample=self.sample_ns
                self.tracking=np.zeros(8,dtype=int)
                self.last_right=(old if guard else q)[8:].copy()
            self.claim_epoch=self.driver_epoch
            self.start,self.goal=start,goal
            self.selected=raw_old.tolist() if guard else list(node.positions)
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
            if self.limits.get('_v6') and (not self.telemetry or not all(a['verified'] for a in self.telemetry)):
                raise ValueError("停止未取得v6双侧确认")
            delta=finite(node.latest_action.axes,(16,))-node.positions
            if self.limits.get('_v6'):
                delta[[7,15]]/=self.grip
            if mixed_exceeds(delta,self.limits,'handover_rad'):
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
                if self.restricted:
                    if (self.transfer_session(node)!=self.claim_session or
                        (self.seq>0 and self.modes!=(5,5))):
                        raise ValueError("交接会话变化或连续控制应答丢失")
                    self.check_restricted(q)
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
                if self.restricted:tag+="/c6" if l.get("_v6") else "/c4"
                return list(self.selected),tag
            except Exception as exc:
                self.fault_reason=str(exc)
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
                    and effort_violation(node.efforts,self.limits)):
                self.contact_hold=True
                self.stop_pose[:7]=node.positions[:7]
                self.stop_pose[8:15]=node.positions[8:15]
            return list(self.stop_pose),"act-hold-contact" if self.contact_hold else "act-hold"
        return teleop,""
