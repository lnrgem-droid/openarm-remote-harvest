"""Exercise the production motion gate and actual follower arbitration with inert motors."""
import json
from pathlib import Path
import tempfile
import threading
import time
from types import SimpleNamespace
import unittest
from unittest.mock import Mock,patch
import numpy as np

import test_empty_jog as bench
from policy_motion import PolicyMotion
from policy_trial import Trial
from registry import ROLES
from experiment import label,save,summary
from site_config import Commission, RIGHT_PULL_REVISION, EMPTY_GUARD, empty_budget, limited_delta


class Continuous(unittest.TestCase):
    def setUp(self):
        w=bench.Writer()
        w.setUp()
        self.addCleanup(w.doCleanups)
        self.b=w
        w.l.update(grip_step=.02,grip_speed_s=1.,grip_tracking=.2,grip_seam=.05,
                   jitter_s=.015,tcp_min_m=[-2]*3,tcp_max_m=[2]*3,tracking_rad=[.1]*7,
                   prediction_jump_rad=[.03]*7,live_report=dict(graph_sha256="graph",provider="GPU"))
        w.r.update(phase="loaded")
        self.temp=tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        ref=dict(state_min=[-1]*16,state_max=[1]*16,action_min=[-1]*16,action_max=[1]*16,
                 start_state_median=[0]*16,start_state_min=[0]*16,start_state_max=[1]*16)
        self.trial=SimpleNamespace(stop=threading.Event(),seconds=1,series="g",phase="loaded",path=Path(self.temp.name)/"trial",
                    model=SimpleNamespace(release=SimpleNamespace(id="bench",reference=ref),graph_digest="graph",provider="GPU",gpu_io="default"))
        self.trial.path.mkdir()
        self.site=Mock()
        self.site.call.side_effect=self.call
        self.site.revoke.side_effect=self.revoke
        self.site.locked.side_effect=lambda:w.writer.owner!="model"
        self.seq=0
        with patch("policy_motion.Commission",return_value=w.writer.record):
            self.m=PolicyMotion(self.trial,self.site,"实际位移达到试验标准","测试工况")
        self.goal=np.array([.004,0,0,0,0,0,0,.04])
        self.next(0)

    def call(self,op,request):
        self.assertEqual(op,"policy")
        name,args=request
        if name=="prepare":
            self.b.r.update(args)
            reply=self.b.op("policy_prepare")
            self.b.r["nonce"]=reply["nonce"]
            return reply
        elif name=="claim":return self.b.op("policy_claim",**args)
        elif name=="step":
            self.seq+=1
            return self.b.op("policy_step",**args,seq=self.seq)

    def revoke(self):
        self.b.op("stop")
        self.b.op("discard")

    def next(self,ms=10):
        self.b.now+=ms*1000000
        self.b.node.safety_rx_ns=self.b.node.last_action_rx_ns=self.b.now
        self.b.observe()

    def tick(self, sample_ms=0, plan_ms=0):
        stamp=time.time_ns()
        sample=dict(state=self.b.writer.state(self.b.node).tolist(),state_ns=[stamp-sample_ms*1000000]*16,camera_ns=dict.fromkeys("abc",stamp-sample_ms*1000000))
        return self.m.tick(sample,self.goal,(1,stamp-plan_ms*1000000,None),Mock())

    def arm(self):
        self.tick()
        self.assertEqual(self.b.writer.owner,"teleop")
        self.challenge=self.m.gesture("policy_press",self.m.token)
        self.tick()
        self.assertEqual(self.b.writer.owner,"teleop")
        self.next(1)
        self.challenge=self.m.gesture("policy_beat",self.m.token,self.challenge)
        self.tick()
        self.assertEqual(self.b.writer.owner,"model")

    def restricted(self):
        # The existing synthetic bench models a zero-centred robot. Real pose
        # values are exercised separately in test_start95 without this fixture.
        neutral=patch("site_config.PULL95_STATE", (0.,)*8)
        neutral.start()
        self.addCleanup(neutral.stop)
        self.b.r.update(phase="empty",revision=RIGHT_PULL_REVISION)
        self.trial.phase="empty"
        self.trial.model.release.id=RIGHT_PULL_REVISION
        self.trial.seconds=5
        self.b.l["duration_s"]=5
        with patch("policy_motion.Commission",return_value=self.b.writer.record):
            self.m=PolicyMotion(self.trial,self.site,"","")

    def test_empty_guard_limits_accumulated_travel_and_freezes_grippers(self):
        self.restricted()
        self.arm()
        w=self.b.writer
        self.assertEqual(self.m.duration,1.)
        self.assertEqual(w.limits["duration_s"],1.)
        self.assertEqual(self.m.preview["empty_guard"],EMPTY_GUARD)
        prev=np.zeros(7)
        travel=0.
        for i in range(49):
            self.next(20)
            self.challenge=self.m.gesture("policy_beat",self.m.token,self.challenge)
            self.goal[:7]=(.008 if i%2==0 else -.008)
            self.goal[7]=.6
            response=self.tick()
            axes,tag=w.arbitrate(self.b.node,[1.]*16,self.b.now)
            self.b.node.applied_axes=axes.copy()
            self.assertTrue(tag.startswith("act-run/"))
            self.assertLessEqual(w.permit_ns,w.began+1_000_000_000)
            self.assertEqual(axes[:8],[0]*8)
            self.assertEqual(axes[15],0)
            self.assertEqual(response["issued"][7],0)
            current=np.array(axes[8:15])
            step=np.abs(current-prev).sum()
            self.assertLessEqual(step,.02*w.budget+1e-12)
            travel+=step
            prev=current
            self.b.node.positions=axes
        self.assertGreater(travel,0)
        self.assertLessEqual(travel*w.record.scene.right.reach,.003)
        self.next(20)
        self.assertEqual(w.arbitrate(self.b.node,[1]*16,self.b.now)[1],"act-hold")

    def test_empty_guard_feedback_drift_stops(self):
        self.restricted()
        self.arm()
        self.next(10)
        self.b.node.positions[15]=-.011
        self.assertEqual(self.b.writer.arbitrate(self.b.node,[1]*16,self.b.now)[1],"act-hold")
        self.assertEqual(self.b.writer.owner,"hold")

    def test_empty_guard_no_legacy_or_unverified_claim(self):
        self.restricted()
        with self.assertRaisesRegex(ValueError,"限动协议"):
            self.b.op("policy_prepare")
        self.assertEqual(self.b.writer.owner,"teleop")
        self.b.node.safety.update(state="FAULT",fault_bits=1)
        with self.assertRaisesRegex(ValueError,"安全许可"):
            self.tick()
        self.assertEqual(self.b.writer.owner,"teleop")

    def test_empty_guard_budget_and_direction(self):
        budget=empty_budget(self.b.writer.record.scene.right)
        delta=np.array([.09,-.03,0.,0.,0.,0.,0.])
        np.testing.assert_allclose(limited_delta(delta,budget),delta*budget/.12)
        np.testing.assert_array_equal(limited_delta(delta,0.),[0.]*7)
        with self.assertRaises(ValueError):
            empty_budget(SimpleNamespace(reach=0.))

    def test_empty_guard_rejects_legacy_plant_before_prepare(self):
        from plant import FollowerPlant
        plant=FollowerPlant.__new__(FollowerPlant)
        plant.rpc=Mock(return_value={"policy_protocol":2})
        with self.assertRaisesRegex(ValueError,"不支持"):
            plant.policy("prepare",dict(revision=RIGHT_PULL_REVISION,phase="empty",empty_guard=EMPTY_GUARD))
        plant.rpc.assert_called_once_with("status")

    def test_empty_guard_rejects_a_jump_on_handover(self):
        self.restricted()
        self.b.node.applied_axes=[0.]*16
        self.b.node.applied_axes[11]=.006
        with self.assertRaisesRegex(ValueError,"限动空载"):
            self.arm()
        self.assertEqual(self.b.writer.owner,"teleop")

    def test_start_median_is_diagnostic_only(self):
        # Keep the actual and saved poses aligned. Shift only the training reference.
        self.m.ref["start_state_median"][8:15]=[-.05,0,.06522,0,.11063,0,0]
        notify=Mock()
        stamp=time.time_ns()
        sample=dict(state=[0.]*16,state_ns=[stamp]*16,camera_ns=dict.fromkeys("abc",stamp))
        self.m.tick(sample,self.goal,(1,stamp,None),notify)
        self.assertEqual(notify.call_args.args,("policy_ready",))
        np.testing.assert_allclose(notify.call_args.kwargs["start_offsets_deg"],
                                   np.degrees([.05,0,-.06522,0,-.11063,0,0]))
        self.assertFalse(self.m.claimed)
        self.assertEqual(self.b.writer.owner,"teleop")

    def test_start_gripper_range_still_enforced(self):
        self.m.ref["start_state_min"][15]=.1
        with self.assertRaisesRegex(ValueError,"夹爪"):
            self.tick()
        self.site.call.assert_not_called()

    def test_start_saved_pose_still_enforced(self):
        self.b.node.collection.saved["actual"][4]=.11
        with self.assertRaisesRegex(ValueError,"右臂 J5"):
            self.tick()
        self.assertEqual(self.b.writer.owner,"teleop")

    def test_full_right_side_and_release(self):
        self.arm()
        self.next(20)
        resp=self.tick()
        self.assertEqual(len(resp["issued"]),8)
        axes,tag=self.b.writer.arbitrate(self.b.node,[1]*16,self.b.now)
        self.assertEqual(axes[:8],[0]*8)
        self.assertGreater(axes[8],0)
        self.assertAlmostEqual(axes[15],-resp["issued"][-1])
        self.assertLess(axes[15],0)
        self.assertEqual(len(tag.split("/")),4)
        self.m.close()
        self.assertEqual(self.b.writer.stop_pose,axes)
        self.assertEqual(self.b.writer.owner,"hold")
        with self.assertRaises(ValueError):self.m.gesture("policy_beat",self.m.token,self.challenge)
        self.assertEqual(summary(self.trial.path.parent,"bench","g")["started"],1)
        save(self.trial.path/"end.json",dict(status="fault",issued_steps=1))
        with self.assertRaises(ValueError):label(self.trial.path,"成功","video")

    def test_stale_permit_stops_without_operator_or_evaluator(self):
        self.arm()
        self.next(71)
        self.assertEqual(self.b.writer.arbitrate(self.b.node,[1]*16,self.b.now)[1],"act-hold")
        with self.assertRaises(ValueError):self.tick()

    def test_replayed_gesture_and_phase_mismatch(self):
        self.arm()
        with self.assertRaises(ValueError):self.m.gesture("policy_beat",self.m.token,"expired")
        with self.assertRaises(ValueError):self.b.op("step",seq=1,q=[0]*7,sent_ns=self.b.now)
        self.m.close()

    def test_renewed_hold_can_open_then_close_and_stops_on_feedback_loss(self):
        self.arm()
        openings=[]
        for i in range(12):
            self.next(20)
            self.challenge=self.m.gesture("policy_beat",self.m.token,self.challenge)
            if i==6:self.goal[-1]=0.
            response=self.tick()
            openings.append(response["issued"][-1])
            self.b.node.positions=list(self.b.writer.selected)
        self.assertGreater(openings[5],openings[0])
        self.assertLess(openings[-1],openings[5])
        self.b.writer.driver_ok=False
        self.assertEqual(self.b.writer.arbitrate(self.b.node,[1]*16,self.b.now)[1],"act-hold")

    def test_valid_plan_survives_camera_delay_but_expires(self):
        self.arm()
        for age in (28,62,85):
            self.next(33)
            self.challenge=self.m.gesture("policy_beat",self.m.token,self.challenge)
            self.assertIn("issued",self.tick(sample_ms=age,plan_ms=150))
            self.assertGreater(self.b.writer.permit_ns-self.b.now,33_333_334)
        self.next(20)
        self.tick(sample_ms=60,plan_ms=660)
        self.assertLessEqual(self.b.writer.permit_ns-self.b.now,6_666_666)
        self.next(7)
        self.assertEqual(self.b.writer.arbitrate(self.b.node,[1]*16,self.b.now)[1],"act-hold")
        with self.assertRaisesRegex(ValueError,"动作块"):self.tick(plan_ms=667)

    def test_loaded_grasp_keeps_preload_at_stop_and_unloads_arm_on_overload(self):
        self.arm()
        self.next(20)
        self.goal[7]=1.04
        self.tick()
        self.assertEqual(self.goal[7],1.04)
        self.assertEqual(self.site.call.call_args.args[1][1]["q"][7],1.)
        last=self.b.writer.selected.copy()
        self.b.node.efforts[8]=2.
        axes,tag=self.b.writer.arbitrate(self.b.node,[1]*16,self.b.now)
        self.assertEqual(tag,"act-hold-contact")
        self.assertEqual(axes[8:15],self.b.node.positions[8:15])
        self.assertEqual(axes[15],last[15])
        self.assertNotEqual(axes[15],self.b.node.positions[15])

    def test_three_tracking_errors_request_contact_hold(self):
        self.arm()
        self.b.node.positions[8]=.011
        self.b.l["tracking_rad"]=[.001]*7
        for i in range(3):
            self.next(20)
            self.challenge=self.m.gesture("policy_beat",self.m.token,self.challenge)
            if i<2:self.tick()
            else:
                with self.assertRaisesRegex(ValueError,"连续三次"):self.tick()
        self.assertEqual(self.b.writer.arbitrate(self.b.node,[1]*16,self.b.now)[1],"act-hold-contact")

    def test_left_displacement_requests_contact_hold(self):
        self.arm()
        self.next(20)
        self.tick()
        self.b.node.positions[0]=.02
        pose,tag=self.b.writer.arbitrate(self.b.node,[1]*16,self.b.now)
        self.assertEqual(tag,"act-hold-contact")
        self.assertEqual(pose[0],.02)
        self.assertEqual(pose[15],self.b.writer.selected[15])

    def test_loaded_grip_threshold_checks_model_reference(self):
        self.trial.model.release.reference["tracking_error_max"]=[0.]*15+[.4069]
        with patch("policy_motion.Commission",return_value=self.b.writer.record):
            with self.assertRaisesRegex(ValueError,"0.4069"):
                PolicyMotion(self.trial,self.site,"标准","工况")
            self.b.l["grip_tracking"]=.45
            PolicyMotion(self.trial,self.site,"标准","工况")

    def test_missing_effort_revokes_writer(self):
        self.arm()
        msg=SimpleNamespace(header=SimpleNamespace(frame_id=f"act-v2/{self.b.now}/{self.b.now}/1/1/11/12"),
                            name=list(bench.EXPECTED_NAMES),position=[0]*16,velocity=[0]*16,effort=[])
        self.b.writer.observed(self.b.node,msg)
        self.assertEqual(self.b.writer.arbitrate(self.b.node,[1]*16,self.b.now)[1],"act-hold")

    def test_out_of_reference_and_obstacle(self):
        self.arm()
        self.next(15)
        self.goal[0]=1.06
        with self.assertRaisesRegex(ValueError,"参考"):self.tick()
        self.goal[0]=.004
        self.b.writer.record.scene.centres[:]=[[.4,0,0]]
        with self.assertRaisesRegex(ValueError,"净空"):self.tick()
        self.assertEqual(self.b.writer.seq,0)
        self.m.close()

    def test_phase_specific_commission(self):
        cfg=Commission.__new__(Commission)
        cfg.valid=lambda:None
        cfg.models={"bench":{"policy":{"empty":{}}}}
        with self.assertRaisesRegex(ValueError,"独立现场验收"):cfg.limits("bench","loaded")
        with self.assertRaisesRegex(ValueError,"影子审查"):cfg.limits("bench","empty")


class RecordedPolicy(unittest.TestCase):
    def test_recorded_loaded_trial_uses_operator_handshake_and_writer_ack(self):
        image=np.zeros((480,640,3),dtype=np.uint8)
        class Source:
            def __enter__(self):return self
            def __exit__(self,*args):pass
            def sample(self,*,policy):
                time.sleep(.015)
                stamp=time.time_ns()
                return dict(state=[0.]*16,state_ns=[stamp]*16,camera_ns=dict.fromkeys(ROLES,stamp),
                            images=dict.fromkeys(ROLES,image))
        model=Mock(name="fixture")
        model.name="fixture"
        model.release.id="fixture"
        model.graph_digest="graph"
        model.provider="GPU"
        model.gpu_io="default"
        model.release.reference=dict(state_min=[-1]*16,state_max=[1]*16,action_min=[-1]*16,
            action_max=[1]*16,start_state_median=[0]*16,start_state_min=[0]*16,start_state_max=[1]*16)
        model.predict.return_value=(np.zeros((100,16)),1.)
        config=Mock(scene=bench.scene())
        config.limits.return_value=dict(heartbeat_s=.1,live_report=dict(graph_sha256="graph",provider="GPU"),
            grip_seam=.1,prediction_jump_rad=[.05]*7,duration_s=1.,pose_rad=.01,step_rad=.01,tool_m=.1,
            stop_distance_m=.001,clearance_margin_m=.001)
        site=Mock()
        acknowledged=[]
        def call(op,args):
            name,params=args
            if name in ("prepare","claim"):return {}
            self.assertEqual(name,"step")
            acknowledged.append(params["q"])
            return dict(issued=params["q"],state=[0]*16,effort=[0]*16,sample_ns=time.monotonic_ns(),seq=len(acknowledged))
        site.call.side_effect=call
        site.locked.return_value=True
        with tempfile.TemporaryDirectory() as directory,patch("policy_trial.Live",Source),patch("policy_motion.Commission",return_value=config):
            trial=Trial(model,"loaded",.25,"batch",Path(directory))
            motion=trial.motion=PolicyMotion(trial,site,"criterion","bench")
            def operator():
                token=motion.token
                challenge=motion.gesture("policy_press",token)
                while not trial.stop.wait(.01):
                    try:challenge=motion.gesture("policy_beat",token,challenge)
                    except ValueError:
                        if not trial.stop.is_set():raise
            operator_thread=None
            def notify(event,**fields):
                nonlocal operator_thread
                if event=="policy_ready":
                    operator_thread=threading.Thread(target=operator)
                    operator_thread.start()
            end=trial.run(notify)
            if operator_thread:operator_thread.join()
            self.assertEqual(end["status"],"completed",end)
            self.assertGreater(end["issued_steps"],0)
            ticks=[json.loads(line) for line in (trial.path/"ticks.jsonl").read_text().splitlines()]
            self.assertEqual([row["issued"] for row in ticks if row["issued"] is not None],acknowledged)
            self.assertTrue((trial.path/"attempt.json").is_file())
            site.revoke.assert_called_once()

class ContinuityTests(unittest.TestCase):
    def setUp(self):
        runner=Continuous()
        runner.setUp()
        self.addCleanup(runner.doCleanups)
        self.r=runner
        runner.restricted()
        self.old=np.zeros(16)
        self.old[[0,7,8,15]]=[.0006,-.001,.0005,-.004]
        runner.b.node.applied_axes=self.old.tolist()
    def test_first_target_and_reserved_distance(self):
        r=self.r
        r.arm()
        w=r.b.writer
        first,tag=w.arbitrate(r.b.node,[1.]*16,r.b.now)
        self.assertTrue(tag.startswith("act-run/"))
        np.testing.assert_array_equal(first,self.old)
        self.assertAlmostEqual(w.remaining,w.budget-.0005)
        previous=np.array(first)
        total=.0005
        for i in range(45):
            r.next(20)
            r.challenge=r.m.gesture("policy_beat",r.m.token,r.challenge)
            r.goal[:7]=(.006 if i%2==0 else -.006)
            response=r.tick()
            cmd,tag=w.arbitrate(r.b.node,[1.]*16,r.b.now)
            self.assertTrue(tag.startswith("act-run/"))
            np.testing.assert_array_equal(cmd[:8],self.old[:8])
            self.assertEqual(cmd[15],self.old[15])
            self.assertEqual(response['issued'][7],.004)
            total+=abs(np.array(cmd[8:15])-previous[8:15]).sum()
            self.assertLessEqual(total,w.budget+1e-12)
            previous=np.array(cmd)
            r.b.node.positions=cmd
            r.b.node.applied_axes=cmd.copy()
    def test_rejects_out_of_range_old_grip(self):
        self.r.b.node.applied_axes[7]=.00001
        with self.assertRaisesRegex(ValueError,'夹爪目标越界'):self.r.arm()
        self.assertEqual(self.r.b.writer.owner,'teleop')
    def test_sum_still_enforced(self):
        self.r.b.node.applied_axes[8:15]=[.001]*7
        with self.assertRaisesRegex(ValueError,'限动空载'):self.r.arm()
        self.assertEqual(self.r.b.writer.owner,'teleop')
    def test_old_guard_version_rejected(self):
        self.r.b.r["empty_guard"]="right-pull-1s-3mm-v1"
        with self.assertRaisesRegex(ValueError,'协议'):self.r.b.op("policy_prepare")
    def test_no_workspace_at_equality(self):
        from site_config import check_tcp_workspace
        for pad in (.125,0.,float('nan')):
            with self.assertRaises(ValueError):
                check_tcp_workspace(dict(tcp_min_m=[0]*3,tcp_max_m=[1,.5,1],
                                         stop_distance_m=.125,clearance_margin_m=pad))

    def test_old_grip_stricter_scene_limit(self):
        self.r.b.node.applied_axes[7]=-.003
        with self.assertRaisesRegex(ValueError,'保持范围'):self.r.arm()
        self.assertEqual(self.r.b.writer.owner,'teleop')

class TransferV4(unittest.TestCase):
    """No live control. All requests exercise the registered arbitration path."""
    def setUp(self):
        r=Continuous()
        r.setUp()
        self.addCleanup(r.doCleanups)
        self.r=r
        r.restricted()
        self.b=b=r.b
        self.w=b.writer
        b.node.applied_axes=[0.]*16
        b.node.applied_axes[11]=.00035
        b.node.applied_axes[14]=-.00025
        b.node.applied_axes[15]=-.0006

    def test_incompatible_target_never_prepared(self):
        self.b.node.applied_axes[11]=np.radians(5.3331)
        self.b.node.applied_axes[14]=np.radians(2.3605)
        with self.assertRaisesRegex(ValueError,'J4.*J7.*保存范围'):self.r.tick()
        self.assertIsNone(self.w.prepared)
        self.assertIsNone(self.w.lease)

    def test_same_timestamp_mutated_saved_target(self):
        self.r.tick()
        ack=self.r.m.gesture("policy_press",self.r.m.token)
        self.b.node.collection.saved["target"][3]+=.00001
        self.r.next(1)
        self.r.m.gesture("policy_beat",self.r.m.token,ack)
        with self.assertRaisesRegex(ValueError,"重新保存"):self.r.tick()
        self.assertIsNone(self.w.lease)

    def test_invalid_preview_even_if_feedback_in_range(self):
        self.b.node.collection.saved["actual"][3]=-.0009
        self.b.r.update(empty_guard=EMPTY_GUARD)
        start=np.zeros(16)
        start[11]=.0009
        with self.assertRaisesRegex(ValueError,"预览起姿"):self.b.op("policy_prepare",start=start.tolist())

    def test_home_in_progress(self):
        self.b.node.collection.standard_home.busy=True
        with self.assertRaisesRegex(ValueError,"回位"):self.r.tick()

    def test_v3_ack_rejected(self):
        self.r.arm()
        self.r.next()
        self.w.modes=(3,3)
        with self.assertRaisesRegex(ValueError,'双驱动'):self.r.tick()
        self.assertEqual(self.w.owner,'hold')

    def test_preview_preserves_gripper_and_reserves_error(self):
        stamp=time.time_ns()
        sink=Mock()
        sample=dict(state=[0.]*16,state_ns=[stamp]*16,camera_ns=dict.fromkeys("abc",stamp))
        self.r.m.tick(sample,self.r.goal,(1,stamp,None),sink)
        info=sink.call_args.kwargs
        self.assertAlmostEqual(info["budget_rad"]-info["remaining_rad"],.0006)
        self.assertEqual(info["goal"][7],.0006)
        self.assertEqual(info["first_target"][3],.00035)
        self.assertEqual(info["first_target"][6],-.00025)
        self.assertIsNone(self.w.lease)

    def test_residual_shrink_cannot_increase_reviewed_allowance(self):
        self.r.tick()
        ack=self.r.m.gesture("policy_press",self.r.m.token)
        cap=self.w.prepared[9]
        self.b.node.positions[11]=.0001
        self.r.next(1)
        self.r.m.gesture("policy_beat",self.r.m.token,ack)
        self.r.tick()
        self.assertEqual(self.w.remaining,cap)

    def test_no_jump_until_both_confirm(self):
        r=self.r
        origin=self.b.node.applied_axes.copy()
        r.arm()
        initial,tag=self.w.arbitrate(self.b.node,[1]*16,self.b.now)
        self.assertEqual(initial,origin)
        self.assertTrue(tag.endswith('/c4'))
        remaining=self.w.remaining
        r.next(20)
        response=r.tick()
        self.assertEqual(self.w.selected,origin)
        self.assertEqual(self.w.remaining,remaining)
        self.assertEqual(response['issued'][7],.0006)
        r.next(20)
        r.tick()
        self.assertNotEqual(self.w.selected,origin)
        self.assertLess(self.w.remaining,remaining)
        self.assertEqual(self.w.selected[15],origin[15])

    def test_mode1_not_confirmation(self):
        self.r.arm()
        self.r.next()
        self.w.modes=(1,1)
        with self.assertRaisesRegex(ValueError,'双驱动'):self.r.tick()
        self.assertEqual(self.w.owner,'hold')

    def test_asymmetric_ack(self):
        self.r.arm()
        self.r.next()
        self.w.modes=(5,2)
        with self.assertRaisesRegex(ValueError,'双驱动'):self.r.tick()
        self.assertEqual(self.w.stop_pose,self.b.node.applied_axes)

    def test_session_changes_during_execution(self):
        self.r.arm()
        self.b.node.safety['watchdog_session_id']+=1
        self.assertEqual(self.w.arbitrate(self.b.node,[1]*16,self.b.now)[1],'act-hold')

    def test_old_applied_target_invalidates_proof(self):
        r=self.r
        r.tick()
        a=r.m.gesture('policy_press',r.m.token)
        self.b.node.applied_axes[11]+=.00001
        r.next(1)
        r.m.gesture('policy_beat',r.m.token,a)
        with self.assertRaisesRegex(ValueError,'交接参考'):r.tick()
        self.assertIsNone(self.w.prepared)
        self.assertEqual(self.w.owner,'teleop')
        self.assertIsNone(self.w.lease)

    def test_hold_not_silently_released(self):
        self.b.node.collection.status.return_value.update(right_mode='HOLD',return_phase='hold')
        with self.assertRaisesRegex(ValueError,'回位'):self.r.tick()
        self.assertEqual(self.w.owner,'teleop')

    def test_delayed_target_commit(self):
        self.r.arm()
        self.b.node.applied_axes[14]+=.0001
        self.r.next()
        with self.assertRaisesRegex(ValueError,'已发布'):self.r.tick()
        self.assertEqual(self.w.owner,'hold')

    def test_reject_unverified_reference(self):
        self.b.node.applied_session=9
        with self.assertRaisesRegex(ValueError,'会话'):self.r.tick()
        self.assertIsNone(self.w.prepared)

    def test_limit_equality_no_remaining(self):
        q=np.zeros(16)
        cmd=q.copy()
        cmd[11]=.001
        with self.assertRaisesRegex(ValueError,'预算'):
            self.w.transfer_gap(q,cmd,self.b.l,.001)

    def test_large_right_residual(self):
        self.b.node.applied_axes[11]=np.radians(5.3331)
        self.b.node.applied_axes[14]=np.radians(2.3605)
        with self.assertRaisesRegex(ValueError,'J4.*J7'):self.r.arm()
        self.assertEqual(self.w.owner,'teleop')
        self.assertIsNone(self.w.lease)

    def test_v2_rejected(self):
        self.b.r['empty_guard']='right-pull-1s-3mm-v2'
        with self.assertRaisesRegex(ValueError,'协议'):self.b.op('policy_prepare')
