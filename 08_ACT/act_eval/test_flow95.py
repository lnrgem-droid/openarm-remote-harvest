"""Offline worker messages, single-capture timing and real writer logic with inert drives."""
import io
import subprocess
import sys
import json
from pathlib import Path
import tempfile
import threading
import time
from types import SimpleNamespace as NS
import unittest
from unittest.mock import Mock, patch

import numpy as np
import profile_live
from registry import ROLES
import site_config as sc
import site_setup
import test_joint_v6 as fix
import worker
from policy_motion import PolicyMotion
from policy_stream import Timeline

TOOLS=(fix.ROOT if (fix.ROOT/"tools").is_dir() else fix.ROOT.parent)/"tools"
REV=fix.REV
Q=fix.Q


def packet():
    t=time.time_ns()
    return dict(state=Q.tolist(),state_ns=[t]*16,camera_ns=dict.fromkeys(ROLES,t),
                oldest_ns=t,observed_ms=0.,images={r:np.zeros((480,640,3),np.uint8) for r in ROLES})


class ReadOnly(unittest.TestCase):
    def run_worker(self,requests):
        m=NS(policy=Mock(),device="test",name="sim",release=NS(id=REV),
             predict=Mock(return_value=(np.tile(Q,(100,1)),1.)))
        log=io.StringIO()
        trial=Mock(motion=None,takeover_attempted=False,model=m,timing_boot=None)
        trial.run.return_value=dict(issued_steps=0,phase="shadow")
        with tempfile.TemporaryDirectory() as tmp,patch.object(worker,"LIBRARY",Path(tmp)/"library"), \
             patch.object(worker,"OUT",log),patch.object(worker,"catalog",return_value=[]), \
             patch.object(worker.sys,"stdin",io.StringIO("".join(json.dumps(r)+"\n" for r in requests))), \
             patch.object(worker,"OneShot",side_effect=AssertionError("owner")) as guard, \
             patch.object(worker,"Commission",side_effect=AssertionError("site")) as config, \
             patch.object(worker,"PolicyMotion") as motion,patch.object(worker,"Trial",return_value=trial), \
             patch.object(worker,"checked",side_effect=lambda k,mode:m if k==REV else 1/0) as load, \
             patch.object(worker,"Live") as live,patch.object(worker,"replay_rows",return_value=dict(rows=2)), \
             patch.object(profile_live,"profile",return_value={}),patch("experiment.score_shadow",return_value=dict(revision=REV)):
            live.return_value.__enter__.return_value.sample.side_effect=packet
            worker.serve()
            guard.assert_not_called()
            config.assert_not_called()
            motion.assert_not_called()
        events=list(map(json.loads,log.getvalue().splitlines()))
        self.assertFalse(any(e["type"] in ("target","candidate","policy_ready","policy_running","policy_challenge")
                             or "token" in e or "nonce" in e or "challenge" in e for e in events))
        return events,m,load

    def test_no_owner_or_writes_on_read_only_session_and_disconnect(self):
        ops=["check","select","replay","preview","timing","shadow_score","shadow"]
        events,m,load=self.run_worker([dict(op=k,id=REV,path="/fixture",episode="/fixture") for k in ops])
        self.assertEqual([e["op"] for e in events if e["type"]=="done"],ops,events)
        self.assertEqual(load.call_count,2)  # explicit self-test and select, replay reuses the active model
        self.assertEqual(m.predict.call_count,4)
        self.assertEqual(list(m.predict.call_args.args[1]),list(ROLES))
        self.assertEqual(m.predict.call_args.args[0],Q.tolist())
        self.assertEqual(events[-1]["trial"]["issued_steps"],0)

    def test_failed_switch_invalidates_and_cannot_issue(self):
        events,_,_=self.run_worker([dict(op="select",id=REV),dict(op="select",id="invalid"),
               dict(op="preview"),dict(op="press",token="stale"),dict(op="stage"),dict(op="policy")])
        errors=[e for e in events if e["type"]=="error"]
        self.assertEqual(len(errors),5)
        self.assertTrue(all(e["active"] is None for e in errors))

    def test_unconfirmed_motion_never_opens_writer(self):
        events,_,_=self.run_worker([dict(op="select",id=REV),dict(op="stage",empty_confirmed=False),
            dict(op="policy",phase="empty",confirmed=True,empty_guard="old")])
        self.assertEqual([e["op"] for e in events if e["type"]=="error"],["stage","policy"])


class Settings(unittest.TestCase):
    def setUp(self):
        self.d=fix.config()
        self.l=fix.limits(self.d)

    def verify(self):
        self.l["commissioning"]["settings_sha256"]=sc.binding(self.l,self.d)
        return sc.SiteParameters(self.d).limits(REV,"empty")

    def test_no_gripper_motion_fields_or_return_approval(self):
        for key in ("grip_step","grip_speed_s","grip_seam"):del self.l[key]
        for key in ("return_path","preflight"):self.l["commissioning"]["proofs"].pop(key,None)
        self.assertTrue(self.verify()["_v6"])
        del self.l["commissioning"]["proofs"]["estop_fall"]
        with self.assertRaises(ValueError):self.verify()

    def test_median_boundaries_and_right_opening(self):
        for i in range(7):
            for sign in (-1,1):
                x=Q[8:].copy()
                x[i]=sc.START_STATE_MEDIAN[i+8]+sign*.05
                sc.model_start(x,"test")
                x[i]+=sign*1e-8
                with self.assertRaises(ValueError):sc.model_start(x,"test")
        for x in (.0279,.2115):sc.model_start(np.r_[Q[8:15],x],"test")

    def test_old_box_invalid_even_with_small_margins(self):
        self.l.update(tcp_min_m=[.08771317,-.15153227,.45037536],tcp_max_m=[.20809201,-.14407094,.50975745])
        with self.assertRaisesRegex(ValueError,"历史"):self.verify()

    def timing(self,n=31):
        rows=[dict(seq=dict.fromkeys(ROLES,i),camera_device_us=dict.fromkeys(ROLES,1+i*1_000_000//30),
                   state_age_ms=5.,camera_joint_gap_ms=6.,begin_ns=1+i*1_000_000_000//30,
                   predict_ms=2.,output_age_ms=9.) for i in range(n)]
        m=NS(release=NS(id=REV),graph_digest=sc.RIGHT_PULL_GRAPH,golden_max_error=.001,provider="fixture",gpu_io="default")
        trial=NS(model=m,timing_boot=sc._current_boot(),timing_rows=rows,path="sim",
                 rejected_joint_samples=0,rejected_pair_samples=0)
        return profile_live.shadow_timing(trial,dict(issued_steps=0,status="completed",stale_ticks=0))

    def test_shadow_reuses_all_frames_no_cherry_picking(self):
        r=self.l["live_report"]=self.timing()
        self.assertTrue(self.verify()["_v6"])
        self.assertFalse(r["motion_authorized"])
        for k,v in (("boot_id","stale"),("rejected_input_samples",1),("requested",300),
                    ("input_route","diagnostic"),("source","live_boost_diagnostic")):
            with patch.dict(r,{k:v}),self.assertRaises(ValueError):self.verify()
        for k in ("predict_ms","jitter_ms","output_age_ms","state_age_ms","camera_joint_gap_ms"):
            with patch.dict(r["metrics"][k],max=110.),self.assertRaises(ValueError):self.verify()
        self.l["live_report"]=self.timing(30)
        with self.assertRaises(ValueError):self.verify()

    def test_latest_failure_cannot_reuse_older_success(self):
        t=self.timing()
        with tempfile.TemporaryDirectory() as tmp:
            log=Path(tmp)/"log.jsonl"
            def write(report):
                with log.open("a") as out:print(json.dumps(dict(type="done",op="shadow",timing=report)),file=out)
            def latest():return site_setup.latest_report(Path(tmp),REV,sc._current_boot(),t,empty95=True)
            write(t)
            self.assertEqual(latest(),t)
            write(dict(t,continuous_v6=False,measured_unix_s=t["measured_unix_s"]+1))
            with self.assertRaises(ValueError):latest()

    def test_no_wizard_prompts_without_graph_or_timing(self):
        with tempfile.TemporaryDirectory() as tmp,patch("builtins.input",side_effect=AssertionError("manual")), \
                patch.object(site_setup,"hardware",return_value={"left":{},"right":{}}):
            source=Path(tmp)/"file"
            source.write_bytes(b"fixture")
            draft=site_setup.collect95(Path(tmp),dict(urdf_path=str(source),joint_limits_path=str(source)))
            result=json.loads(draft.read_text())
            self.assertFalse(result["motion_authorized"])
            self.assertIn("时序",result["issues"])
            self.assertFalse((draft.parent/"site.candidate.json").exists())

    def test_one_capture_import_preserves_unmeasured_fields(self):
        with patch.object(sys,"path",[str(TOOLS),*sys.path]):
            from test_preflight61 import snapshot
        actual=json.loads((fix.ROOT/"cell95.json").read_text())["chains"]
        params=dict(act_stop_kp_scale=.5,gripper_max_rad=-1.0472)
        facts=site_setup.read95_draft(actual,self.timing())
        facts.update(boot_id=sc._current_boot(),parameters=params,device_files=dict(urdf_path=fix.H,joint_limits_path=fix.H))
        controller=dict(snapshot(),fault_bits=0,state="RUNNING",feedback_fresh_for_control=True,modes=["FOLLOW"]*2,
                        leader_session_id=1,watchdog_session_id=2,applied_axes=fix.raw(Q))
        trace="/".join(["act-v6","1","1","0","0","11","12",fix.trace(fix.raw(Q)[:8]),fix.trace(fix.raw(Q)[8:])])
        capture=dict(boot_id=facts["boot_id"],channels=fix.NAMES,controller_before=controller,controller_after=controller,
                     parameters=dict(params,urdf_path_sha256=fix.H,joint_limits_path_sha256=fix.H),
                     saved_starts={side:dict(actual=fix.raw(Q)[k:k+8],object_sha256=sc.SAVED_HASHES[k//8]) for side,k in (("left",0),("right",8))},
                     ros=[dict(modes=[0,0],drive_epoch=[11,12],velocity_unit="motor_rad_s",drive_frame=trace,drive_sample_ns=[1,1],
                               effort=[.01]*16)])
        with tempfile.TemporaryDirectory() as tmp:
            path=Path(tmp)
            (path/"facts").write_text(json.dumps(facts))
            def generate(name):
                (path/"capture").write_text(json.dumps(capture))
                return subprocess.run([sys.executable,"-B",str(TOOLS/"drafts.py"),
                    "--facts","facts","--capture","capture","--output",name],cwd=path,capture_output=True,text=True)
            result=generate("good")
            self.assertEqual(result.returncode,0,result.stderr)
            l=fix.limits(json.loads((path/"good/site.draft.json").read_text()))
            self.assertEqual(l["live_report"],facts["live_report"])
            self.assertIsNone(l["tcp_min_m"])
            self.assertIsNone(l["effort_abs_max"])
            self.assertFalse(l["commissioning"]["approved"])
            self.assertEqual(l["commissioning"]["drive_epoch"],[11,12])
            self.assertEqual(l["commissioning"]["gripper_empty"]["empty_min_nm"],[None,None])
            with patch.dict(capture["saved_starts"]["right"],object_sha256=fix.H):
                self.assertNotEqual(generate("tampered").returncode,0)
            with patch.dict(capture,rest_checks=[dict(controller,state="FAULT",fault_bits=1)]):
                self.assertNotEqual(generate("interrupted").returncode,0)
            controller.update(state="FAULT",fault_bits=145)
            self.assertNotEqual(generate("fault").returncode,0)
            self.assertFalse((path/"fault/site.draft.json").exists())

    def test_frozen_grip_seam_is_diagnostic_right_arm_still_checked(self):
        line=Timeline()
        q=np.tile(Q,(100,1))
        line.replace(1,q,1)
        q[:,15]=.94
        seam=line.replace(2,q,2,np.ones(7)*.01)
        self.assertGreater(seam[7],.7)
        q[:,11]+=.02
        with self.assertRaisesRegex(ValueError,"接缝"):line.replace(3,q,3,np.ones(7)*.01)


class Handover(unittest.TestCase):
    def setUp(self):
        b=self.b=fix.Writer6()
        b.setUp()
        self.addCleanup(b.doCleanups)
        self.d=fix.config()
        self.l=l=fix.limits(self.d)
        for key in ("grip_step","grip_speed_s","grip_seam"):del l[key]
        saved=b.n.collection
        b.n.applied_axes=saved.saved_left["target"]+saved.saved["target"]
        old=self.old=np.array(b.n.applied_axes)
        old[[7,15]]/=-1.0472
        l.update(pose_rad=.023270008,handover_rad=.034332799,grip_fraction=.040799524,
                 handover_grip_fraction=.040799524,tool_m=.003)
        cell=l["geometry_cell"]
        cell.update(low=(np.minimum(Q,old)-.001).tolist(),high=(np.maximum(Q,old)+.001).tolist())
        l["commissioning"]["cell_sha256"]=sc.canonical_hash(cell)
        l["static_release"]=dict(gap_min=(old-Q-.00005).tolist(),gap_max=(old-Q+.00005).tolist(),
            release_bound=[.0001]*16,episode_sha256=sc.PULL95_SHA256,trace_sha256=fix.H,condition_sha256=fix.H,approved=True)
        self.load()
        for _ in range(52):b.frame()

    def load(self):
        self.l["commissioning"]["settings_sha256"]=sc.binding(self.l,self.d)
        self.b.w.record=sc.SiteParameters(self.d)
        self.b.w.record.digest="synthetic"

    def test_real_policy_challenge_to_inert_writer(self):
        b=self.b
        ref=json.loads((fix.ROOT/"tests95/model.json").read_text())
        model=NS(release=NS(id=REV,reference=ref),graph_digest=sc.RIGHT_PULL_GRAPH,provider="fixture",gpu_io="default")
        trial=NS(phase="empty",model=model,seconds=1,stop=threading.Event(),record=Mock())
        def dispatch(op,request):
            self.assertEqual(op,"policy")
            kind,args=request
            if kind=="prepare":
                b.r.update(args)
                ack=b.op("policy_prepare")
                b.r["nonce"]=ack["nonce"]
                return ack
            if kind=="step":return b.op("policy_step",seq=b.w.seq+1,q=args["q"])
            return b.op("policy_claim")
        site=Mock()
        site.call.side_effect=dispatch
        site.revoke.side_effect=lambda:b.op("stop")
        site.locked.side_effect=lambda:b.w.owner!="model"
        with patch("policy_motion.Commission",return_value=b.w.record):
            motion=PolicyMotion(trial,site,"","")
        def tick(grip):
            s=packet()
            t=s["oldest_ns"]
            return motion.tick(s,np.r_[self.old[8:15]+.0002,grip],(1,t,None,t),Mock())
        tick(.03)
        self.assertEqual(b.w.owner,"teleop")
        self.assertIsNone(b.w.lease)
        challenge=motion.gesture("policy_press",motion.token)
        motion.gesture("policy_beat",motion.token,challenge)
        b.frame()
        tick(.99)
        self.assertEqual(b.w.owner,"model")
        self.assertAlmostEqual(b.w.reserved,.0007)
        b.frame((5,5),b.w.command_ns,30)
        first=tick(.9)
        np.testing.assert_array_equal(first["issued"],self.old[8:])
        self.assertEqual(first["cumulative_command_rad"],0)
        b.frame((5,5),b.w.command_ns,30)
        step=tick(.01)
        self.assertGreater(step["cumulative_command_rad"],0.)
        self.assertAlmostEqual(step["remaining_rad"]+step["reserved_rad"]+step["cumulative_command_rad"],b.w.budget)
        self.assertEqual(b.w.selected[:8],b.n.applied_axes[:8])
        self.assertEqual(b.w.selected[15],b.n.applied_axes[15])
        motion.close()
        self.assertEqual(b.w.owner,"hold")

    def test_switch_excursion_exceeding_measured_bound_stops(self):
        self.b.claim()
        q=Q.copy()
        q[11]+=.00011
        self.b.n.positions=fix.raw(q)
        self.assertEqual(self.b.w.arbitrate(self.b.n,[],self.b.now)[1],"act-hold")

    def test_reject_without_bound_or_with_wrong_condition(self):
        proof=self.l.pop("static_release")
        self.load()
        with self.assertRaisesRegex(ValueError,"预算"):self.b.op("policy_prepare")
        self.l["static_release"]=dict(proof,condition_sha256=sc.canonical_hash("other"))
        self.load()
        with self.assertRaises(ValueError):self.b.op("policy_prepare")
        self.assertIsNone(self.b.w.prepared)
        self.assertIsNone(self.b.w.lease)

    def test_wrong_pose_or_changed_session_never_claims(self):
        self.b.r["nonce"]=self.b.op("policy_prepare")["nonce"]
        self.b.frame()
        self.b.n.collection.saved=json.loads((fix.ROOT/"tests95/saved_0096.json").read_text())
        with self.assertRaises(ValueError):self.b.op("policy_claim")
        self.assertIsNone(self.b.w.lease)
        self.b.n.safety["watchdog_session_id"]+=1
        with self.assertRaisesRegex(ValueError,"会话"):self.b.op("policy_prepare")

    def test_stop_confirmation_requires_a_fresh_post_stop_tail(self):
        b=self.b
        b.claim()
        b.op("stop")
        for _ in range(50):b.frame((2,2),b.w.command_ns)
        with self.assertRaises(ValueError):b.op("rest")
        b.frame((2,2),b.w.command_ns)
        self.assertEqual(b.op("rest")["window_ms"],500)
        self.assertEqual(b.w.owner,"hold")

    def test_stale_goal_and_consent_cannot_start(self):
        b=self.b
        b.r["nonce"]=b.op("policy_prepare")["nonce"]
        b.frame()
        req=dict(b.r,permit_ns=b.now,sensor_ns=b.now+50_000_000,expires_ns=b.now+50_000_000)
        with self.assertRaisesRegex(ValueError,"使能"):
            b.w.request(b.n,"act_policy_claim",req,b.now)
        self.assertIsNone(b.w.lease)
        self.assertIsNone(b.w.prepared)

    def test_fault_and_watchdog_hold(self):
        self.b.claim()
        self.b.n.safety.update(state="FAULT",fault_bits=145)
        self.assertEqual(self.b.w.arbitrate(self.b.n,[],self.b.now)[1],"act-hold")
        self.assertIsNone(self.b.w.lease)
