"""Regression tests of merged production paths using only inert fixtures."""
from pathlib import Path
from types import SimpleNamespace as NS
from unittest.mock import Mock, patch
import json
import tempfile
import unittest

from autoread.probe import saved_starts
from plant import FollowerPlant
from registry import ROLES
import profile_live as timing
import site_config as sc
import test_joint_v6 as fix

class TimeCoverage(unittest.TestCase):
    def report(self,count=None,period=33333,skip=False):
        clock=NS(i=-1)
        class Stream:
            rejected_input_samples=0
            def __enter__(self):return self
            def __exit__(self,*args):pass
            def sample(self,policy):
                clock.i+=1
                i=clock.i
                t=1_000_000_000+i*period*1000
                seq=dict.fromkeys(ROLES,i)
                if skip and i>=3:seq["chest"]+=1
                return dict(seq=seq,camera_device_us=dict.fromkeys(ROLES,1+i*period),
                            state=fix.Q,images={},camera_ns=dict.fromkeys(ROLES,t),
                            state_ns=[t]*16,oldest_ns=t,observed_ms=0.)
        def now():return 1_000_000_000+clock.i*period*1000
        model=NS(graph_digest=sc.RIGHT_PULL_GRAPH,golden_max_error=.0001,provider="fixture",
                 gpu_io="default",release=NS(id=fix.REV),predict=lambda *a:(None,1.))
        with patch.object(timing,"Live",Stream),patch.object(timing,"GpuPredictor",type(model)), \
             patch.object(timing,"time",NS(time=lambda:1.,time_ns=now,monotonic_ns=now,monotonic=lambda:now()/1e9)):
            return timing.profile(fix.REV,Path("unused"),count=count,active=model)

    def test_nominal_31_frames_can_be_short(self):
        r=self.report(31)
        self.assertFalse(r["continuous_v6"])
        self.assertEqual(r["sample_span_ns"],999990000)
        with self.assertRaises(ValueError):sc.check_live_timing(r,fix.limits(fix.config()))

    def test_default_extends_only_while_needed(self):
        for dt,frames in [(33333,32),(33334,31)]:
            r=self.report(period=dt)
            self.assertEqual(r["frames"],frames)
            self.assertEqual(r["camera_device_intervals"],frames-1)
            self.assertFalse(r["motion_authorized"])
            sc.check_live_timing(r,fix.limits(fix.config()))

    def test_short_camera_or_host_span_cannot_borrow_other_clocks(self):
        r=self.report(period=33334)
        for k in ROLES:
            with patch.dict(r["camera_span_us"],{k:999999}),self.assertRaises(ValueError):
                sc.check_live_timing(r,fix.limits(fix.config()))
        with patch.dict(r,sample_span_ns=999999999),self.assertRaises(ValueError):
            sc.check_live_timing(r,fix.limits(fix.config()))

    def test_whole_long_take_is_checked(self):
        r=self.report(300,skip=True)
        self.assertEqual(r["camera_sequence_gaps"]["chest"],1)
        self.assertFalse(r["continuous_v6"])
        with self.assertRaises(ValueError):sc.check_live_timing(r,fix.limits(fix.config()))

    def test_shadow_fault_and_stale_tick_never_qualify(self):
        m=NS(release=NS(id=fix.REV),graph_digest=sc.RIGHT_PULL_GRAPH,golden_max_error=.0001,provider="fixture",gpu_io="default")
        rows=[dict(seq=dict.fromkeys(ROLES,i),camera_device_us=dict.fromkeys(ROLES,1+i*33334),
                   state_age_ms=5.,camera_joint_gap_ms=7.,begin_ns=1+i*33334000,predict_ms=2.,output_age_ms=9.) for i in range(31)]
        trial=NS(model=m,timing_boot="synthetic",timing_rows=rows,path="fixture",rejected_joint_samples=0,rejected_pair_samples=0)
        for key,value in (("status","fault"),("issued_steps",1),("stale_ticks",1),("max_tick_gap_ms",100)):
            result=dict(issued_steps=0,status="completed",reason="sim",stale_ticks=0)
            result[key]=value
            self.assertFalse(timing.shadow_timing(trial,result)["continuous_v6"])

class Identity(unittest.TestCase):
    def test_probe_binds_target_even_when_actual_is_unchanged(self):
        doc=json.loads((fix.ROOT/"tests95/episode_0095.json").read_bytes())["collection_motion_at_start"]
        with tempfile.TemporaryDirectory() as tmp:
            d=Path(tmp)
            for side,key in (("left","saved_left"),("right","saved")):
                (d/(side+"-start-pose.json")).write_text(json.dumps(doc[key],indent=4))
            before=saved_starts(d)
            self.assertEqual(tuple(before[k]["object_sha256"] for k in ("left","right")),sc.SAVED_HASHES)
            doc["saved"]["target"][6]+=.001
            (d/"right-start-pose.json").write_text(json.dumps(doc["saved"]))
            after=saved_starts(d)
            self.assertEqual(before["right"]["actual"],after["right"]["actual"])
            self.assertNotEqual(before["right"]["object_sha256"],after["right"]["object_sha256"])

    def test_old_writer_with_matching_guard_still_fails_before_prepare(self):
        p=FollowerPlant.__new__(FollowerPlant)
        p.rpc=Mock(return_value=dict(empty_guard=sc.EMPTY_GUARD,policy_protocol=2))
        with self.assertRaises(ValueError):
            p.policy("prepare",dict(revision=fix.REV,phase="empty",empty_guard=sc.EMPTY_GUARD))
        p.rpc.assert_called_once_with("status")

    def test_late_watchdog_change_at_claim_revokes_preview(self):
        b=fix.Writer6()
        b.setUp()
        self.addCleanup(b.doCleanups)
        b.r["nonce"]=b.op("policy_prepare")["nonce"]
        b.frame()
        b.n.safety["watchdog_session_id"]+=1
        with self.assertRaisesRegex(ValueError,"停稳观察期间"):b.op("policy_claim")
        self.assertIsNone(b.w.prepared)
        self.assertIsNone(b.w.lease)

    def test_repeated_reversals_and_one_second_stop(self):
        b=fix.Writer6()
        b.setUp()
        self.addCleanup(b.doCleanups)
        b.claim()
        first=b.w.began
        last=b.w.last_right.copy()
        length=0.
        for i in range(1,34):
            b.frame((5,5),b.w.command_ns,30)
            goal=fix.Q[8:].copy()
            goal[3]+=.001*(-1)**i
            r=b.op("policy_step",seq=i,q=goal.tolist())
            length+=sum(abs(last[:7]-r["issued"][:7]))
            last=b.w.last_right.copy()
            self.assertAlmostEqual(r["cumulative_command_rad"],length)
            self.assertLessEqual(length+r["reserved_rad"],b.w.budget+1e-14)
            b.n.applied_axes=b.w.selected.copy()
        self.assertGreater(length,0)
        b.frame((5,5),b.w.command_ns,10)
        self.assertEqual(b.now-first,1_000_000_000)
        self.assertEqual(b.w.arbitrate(b.n,[],b.now)[1],"act-hold")
        self.assertIsNone(b.w.lease)

class OfflineReview(unittest.TestCase):
    def test_draft_does_not_prefill_site_limits(self):
        from empty95_draft import draft95
        doc=draft95()
        limits=fix.limits(doc)
        self.assertEqual(limits["duration_s"],1.)
        for key in sc.SCALARS:
            if key!="duration_s":
                self.assertIsNone(limits.get(key),key)
        self.assertFalse(doc["empty_trial_report"]["approved"])
