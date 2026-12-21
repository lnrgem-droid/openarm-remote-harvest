"""Fixed recorded return inside the follower's existing exclusive command arbiter."""
import secrets
import time
import numpy as np
from .follower_jog import JogAuthority, NS
from .geometry import finite
from .site_config import RIGHT_PULL_REVISION as REV

EPISODE = 'e18edcae0f608ceaf0d966ef235069b286393a3873a803989c269b0ac7d2d9ed'
# collection_motion_at_start.saved of episode_0095. Last axis in motor radians.
COMMAND = (-1.2438010223544662, 0.007820248722056888, 0.061608300907911584,
           1.8026626993209725, 0.08983749141679986, 0.09060044251163468,
           1.0961699855039289, -0.1665140764476991)
MEASURED = (-1.236171511406118, 0.013160906385900617, 0.05970092317082454,
            1.7843518730449368, 0.07763027389944277, 0.07953765163652982,
            1.066414892805371, -0.2088578622110333)
MEDIAN = (-1.2251, 0.0132, 0.078, 1.7885, 0.0784, 0.0891, 1.0637)


def matches(q, limits):
    right = finite(q, (8,))
    return bool(np.max(abs(right[:7]-MEASURED[:7])) <= limits["pose_rad"]
                and abs(right[7]-MEASURED[7]/-1.0472) <= limits["grip_fraction"]
                and np.max(abs(right[:7]-MEDIAN)) <= .05 and .0279 <= right[7] <= .2115)


class ReturnAuthority(JogAuthority):
    ticket95 = None
    finished95 = None

    def request(self, node, cmd, r, now):
        if cmd == 'act_status':
            return dict(super().request(node,cmd,r,now), pose95_protocol=1)
        if not cmd.startswith('act_pose95_'):
            if cmd not in ('act_feedback','act_rest'):
                self.finished95=None
                self.ticket95 = None
            if self.owner == 'model' and self.phase == 'return95' and cmd not in ('act_stop','act_feedback'):
                self.stop(node)
                raise ValueError('第 95 条回位期间拒绝其他目标')
            return super().request(node,cmd,r,now)
        try:
            return self._return(node,cmd,r,now)
        except Exception:
            self.ticket95 = None
            if self.owner == 'model' and self.phase == 'return95':
                self.stop(node)
            raise

    def _ready(self,node,now):
        if self.owner not in ('teleop','hold') or self.prepared:
            raise ValueError('有其他预览或动作占用控制权')
        if self.modes != ((0,0) if self.owner=='teleop' else (2,2)) or self.contact_hold:
            raise ValueError('双臂未就绪或处于接触保护保持')
        if self.grip != -1.0472:
            raise ValueError('夹爪标定不同')
        l = self.record.limits(REV,'empty',for_return=True)
        proof = self.record.models[REV].get('return95',{})
        if (proof.get('episode_sha256') != EPISODE or not isinstance(proof.get('evidence'),str)
                or not proof['evidence'].strip()):
            raise ValueError('缺少第 95 条空载回位路径及停机验收记录')
        self.limits = l
        self.healthy(node,now)
        self.at_rest(l)
        s = node.collection.status(node.positions,node.latest_action.axes)
        if (s['left_mode']!='FOLLOW' or s['right_mode']!='FOLLOW' or s['recording']
                or s['transitioning_arms'] or s['left_align_active'] or s['right_master_align_active']
                or s['left_master_align_active'] or s['right_servo_release_pending']
                or not s['right_master_align_detail']['servo_released']
                or not s['left_master_align_detail']['servo_released'] or node.collection.standard_home.busy):
            raise ValueError('请先结束采集、回位、对齐及主臂伺服')
        q = self.state(node)
        applied = finite(node.applied_axes,(16,)).copy()
        applied[[7,15]] /= self.grip
        if np.max(abs(q-applied)) > l['handover_rad'] or np.any((q[[7,15]]<0)|(q[[7,15]]>1)):
            raise ValueError('交接静差或夹爪反馈异常')
        goal = np.array(COMMAND)
        goal[7] /= self.grip
        if max(np.max(abs(q[8:15]-g[:7])) for g in (goal,MEASURED)) > l['total_rad']:
            raise ValueError('当前位置距第 95 条过远，超过允许总行程')
        # Both recorded branches must pass the original swept-volume and TCP gates.
        failures = []
        for label, target in (("实测", np.array(MEASURED[:7])), ("指令", goal[:7])):
            try:
                path = self.policy_path(q,target,q,l)
            except ValueError as exc:
                failures.append((label, str(exc)))
        if failures:
            # Never issue a ticket on partial success. Explain concurrent TCP failures.
            issues = []
            for label, target in (("起点", q[8:15]), ("实测", MEASURED[:7]), ("指令", goal[:7])):
                report = self.record.scene.workspace_review(q, target, l)
                if report['empty_axes'] and label == "起点":
                    issues.append("扣除停车余量后工作区为空 " + report['empty_axes'])
                if report["outside_axes"]:
                    issues.append(label + "越界 " + report["outside_axes"])
            issues.extend(label + "路径 " + message for label, message in failures)
            raise ValueError("，".join(issues))
        # Respect both the normal saved-return speed and the stricter site bounds.
        speed = np.array([min(.2,l['speed_rad_s'],30*l['step_rad'])]*7+
                         [min(.25/abs(self.grip),l['grip_speed_s'],30*l['grip_step'])])
        duration = max(2.,1.875*float(np.max(abs(goal-q[8:])/speed)))
        if duration+.55 >= l['duration_s']:
            raise ValueError('回位与停稳时间超出已验收时限')
        self.healthy(node,time.monotonic_ns())
        return q,goal,duration,path

    def _return(self,node,cmd,r,now):
        if 'q' in r or 'goal' in r or r.get('episode') != EPISODE:
            raise ValueError('只接受固定的第 95 条目标')
        super().request(node,'act_status',r,now)
        reply = dict(act_protocol=1, pose95_protocol=1)
        if cmd=='act_pose95_verify':
            if not self.finished95 or self.finished95!=(r.get('lease'),self.driver_epoch):
                raise ValueError('无匹配回位记录')
            super().request(node,'act_rest',r,now)
            self.healthy(node,now)
            if self.contact_hold or not matches(self.state(node)[8:],self.limits):
                raise ValueError('保持后偏差超限')
            self.finished95=None
            return dict(reply,verified=True)
        if cmd=='act_pose95_preview':
            self.finished95=None
            self.ticket95=None
            q,goal,duration,path=self._ready(node,now)
            nonce=secrets.token_hex(16)
            self.ticket95=(nonce,now+8*NS,q,self.driver_epoch,self.owner)
            return dict(reply,nonce=nonce,seconds=duration,clearance=path['min_clearance_m'],
                        start=q[8:].tolist(),heartbeat=self.limits['heartbeat_s'])
        if cmd=='act_pose95_claim':
            ticket,self.ticket95=self.ticket95,None
            if (not ticket or ticket[0]!=r.get('nonce') or now>=ticket[1]
                    or self.driver_epoch!=ticket[3] or self.owner!=ticket[4]):
                raise ValueError('回位预览失效，请重新检查')
            q,goal,duration,_=self._ready(node,now)
            l=self.limits
            if np.max(abs(q-ticket[2]))>min(l['pose_rad'],l['rest_rad'],l['grip_fraction']):
                raise ValueError('预览后姿态变化')
            now=time.monotonic_ns()
            if not now < r['permit_ns'] <= now+NS*l['heartbeat_s'] or now>=ticket[1]:
                raise ValueError('按住确认已超时')
            self.start,self.destination,self.duration95=q,goal,duration
            self.last_right=q[8:].copy()
            self.last_sample=self.sample_ns
            self.tracking=np.zeros(8,dtype=int)
            self.phase='return95'
            self.claim_epoch=self.driver_epoch
            self.selected=list(node.positions)
            self.lease=secrets.token_hex(16)
            self.permit_ns=r['permit_ns']
            self.command_ns=self.began=now
            self.seq=self.exit_until=0
            self.owner='model'
            node.clear_run_reference()
            return dict(reply,lease=self.lease)
        if (cmd!='act_pose95_tick' or self.owner!='model' or self.phase!='return95'
                or r.get('lease')!=self.lease):
            raise ValueError('回位已撤销')
        self.healthy(node,now)
        q=self.state(node)
        l=self.limits
        u=min(1.,(now-self.began)/NS/self.duration95)
        goal=self.start[8:]+(self.destination-self.start[8:])*(u**3*(10-15*u+6*u*u))
        step=dict(r,q=goal.tolist(),sensor_ns=self.sample_ns+int(NS*l['feedback_age_s']))
        self.policy_step(node,step,now,q)
        done=False
        if u>=1 and np.max(abs(self.last_right-self.destination))<1e-8 and matches(q[8:],l):
            if self.sample_ns-self.began>=NS*(self.duration95+.5):
                try:
                    self.at_rest(l)
                except ValueError:
                    pass
                else:
                    self.finished95=(self.lease,self.driver_epoch)
                    done=True
                    self.stop(node)
        return dict(reply,done=done,elapsed=u)

    def arbitrate(self,node,teleop,now):
        if self.owner=='model' and self.phase=='return95':
            if self.modes!=(1,1) and (self.seq or now-self.began>NS/30):
                self.stop(node)
        return super().arbitrate(node,teleop,now)
