"""Regression checks for real release imports, switch interlocks and the independent guard."""
import copy
import hashlib
import io
import json
from pathlib import Path
import tempfile
import unittest
from types import SimpleNamespace
from unittest.mock import Mock, patch
import zipfile

import numpy as np

from registry import CONTRACT, NAMES, ROLES, install, open_release
from interlock import Session, _PREVIEW_VELOCITY_LSB, stationary_window
from execution import Supervisor
from jog import OneShot


def package(name, contract=CONTRACT, corrupt=False):
    def dump(x):return json.dumps(x).encode()
    keys=["observation.state", *(f"observation.images.{r}" for r in ROLES)]
    conf={"type":"act","n_obs_steps":1,"chunk_size":100,"input_features":{
        k:{"type":"STATE","shape":[16]} if i==0 else {"type":"VISUAL","shape":[3,480,640]}
        for i,k in enumerate(keys)},"output_features":{"action":{"type":"ACTION","shape":[16]}}}
    base=f"models/{name}/"
    assets={base+"config.json":dump(conf),base+"model.safetensors":b"fixture",
            base+"policy_preprocessor.json":dump({"steps":[]}),base+"policy_postprocessor.json":dump({"steps":[]}),
            f"selftest/{name}_golden.npz":b"fixture",f"reference/{name}_interface.json":dump(contract)}
    for kind,names in (("pre",["rename_observations_processor","to_batch_processor","device_processor","normalizer_processor"]),
                       ("post",["unnormalizer_processor","device_processor"])):
        steps=[dict(registry_name=n,config={}) for n in names]
        steps[-1 if kind=="pre" else 0]["state_file"]=kind+".safetensors"
        assets[base+kind+".safetensors"]=b"fixture stats"
        assets[base+"policy_"+kind+"processor.json"]=dump(dict(steps=steps))
    ref=dict(checkpoint=name,names=NAMES,fps=30,units="joints in radians, grippers 0..1, same convention as the openarm_rgbd_staging_v1 recording")
    for k in ("start_state_min","start_state_max","start_state_median","action_min","action_max","state_min",
              "state_max","action_step_delta_p99","action_step_delta_p999","action_step_delta_max",
              "tracking_error_p99","tracking_error_p999","tracking_error_max"):ref[k]=[0]*16
    assets[f"reference/{name}_ranges.json"]=dump(ref)
    files={k:dict(bytes=len(v),sha256=hashlib.sha256(v).hexdigest()) for k,v in assets.items()}
    assets["MANIFEST_"+name+".json"]=dump(dict(update=name,files=files))
    if corrupt:assets[base+"model.safetensors"]=b"changed"
    buf=io.BytesIO()
    with zipfile.ZipFile(buf,"w") as z:
        for k,v in assets.items():z.writestr("release/"+k,v)
    buf.seek(0)
    return buf


class Registry(unittest.TestCase):
    def test_install_independent_immutable_releases(self):
        with tempfile.TemporaryDirectory() as d:
            root=Path(d)
            a=install(package("a"),root)
            self.assertEqual(a,install(package("a"),root))
            b=install(package("b"),root)
            self.assertNotEqual(a["id"],b["id"])
            self.assertEqual(open_release(b["id"],root).reference["checkpoint"],"b")
            for bad in (package("c",corrupt=True),package("d",dict(CONTRACT,action="delta"))):
                with self.assertRaises(ValueError):install(bad,root)
            self.assertEqual(len(list(root.iterdir())),2)

    def test_standstill_requires_fresh_advancing_sources(self):
        def packets(duplicate=False, velocity=0):
            for i in range(25):
                t=1_000_000_000+i*30_000_000
                a=dict(position=[0]*8,velocity=[velocity]*8,joint_stamp_ns=[1_000_000_000 if duplicate else t]*8)
                yield t,dict(left_arm=a,right_arm=a)
        self.assertGreaterEqual(stationary_window(packets())["window_ms"],500)
        for rows in (packets(True),packets(velocity=.001)):
            with self.assertRaises(ValueError):stationary_window(rows)

    def test_preview_rest_ignores_quantized_zero_only_with_stable_positions(self):
        steps = _PREVIEW_VELOCITY_LSB

        def samples(*, moving=False, sustained=False, stale=False, duplicate=False):
            for i in range(30):
                t = 1_000_000_000+i*20_000_000
                p = [0.0]*16
                if moving:
                    p[0] = i*.0001
                v = [-step/2 for step in steps]
                if sustained or i%7==0:
                    v[8] = -steps[8]*1.5
                stamps = [t-110_000_000 if stale else t-i%2*20_000_000 if duplicate else t]*16
                yield t, {side:dict(position=p[j:j+8], velocity=v[j:j+8], joint_stamp_ns=stamps[j:j+8])
                          for side,j in (("left_arm",0),("right_arm",8))}

        self.assertGreaterEqual(stationary_window(samples(),preview_velocity_lsb=steps)["window_ms"],500)
        with self.assertRaises(ValueError):
            stationary_window(samples())
        for scenario in ("moving","sustained","stale","duplicate"):
            with self.subTest(scenario=scenario), self.assertRaises(ValueError):
                stationary_window(samples(**{scenario:True}),preview_velocity_lsb=steps)

    def test_saved_start_bridge_preview_window(self):
        # Independently derived from the running decoder and both ROS gain arrays.
        def packets(case, j34_max):
            center = [v/4095 for v in (45,45,j34_max,j34_max,50,50,50,0)]
            for i in range(30):
                now = (1000 + 20*i)*1_000_000
                arms = {}
                for side in ("left_arm", "right_arm"):
                    v = [x if i%2 else -x for x in center]
                    p = [0.0]*8
                    stamps = [now]*8
                    if case == "profile change" and i < 15:
                        v = [step/2 for step in _PREVIEW_VELOCITY_LSB[:8]]
                    if side == "right_arm":
                        if i%9 == 0:
                            v[0] *= 3
                        if case == "moving":
                            p[4] += i*.0001
                        if case == "one axis off grid":
                            v[2] *= .99
                        if case == "next velocity code":
                            v[5] *= 3
                        if case == "moving gripper":
                            v[7] = .001
                        if case == "stale":
                            stamps[6] -= 101_000_000
                        if case == "duplicate":
                            stamps[6] -= (i%2)*20_000_000
                    arms[side] = dict(position=p, velocity=v, joint_stamp_ns=stamps)
                yield now, arms

        for j34_max in (20, 25):
            self.assertGreaterEqual(stationary_window(packets("rest", j34_max),
                                    preview_velocity_lsb=_PREVIEW_VELOCITY_LSB)["window_ms"], 500)
            with self.assertRaises(ValueError):
                stationary_window(packets("rest", j34_max))
            for case in ("profile change", "moving", "one axis off grid", "next velocity code",
                         "moving gripper", "stale", "duplicate"):
                with self.subTest(case=case, j34_max=j34_max), self.assertRaises(ValueError):
                    stationary_window(packets(case, j34_max), preview_velocity_lsb=_PREVIEW_VELOCITY_LSB)

    def test_calibrated_preview_right_j1_adjacent_position_codes(self):
        step = 25 / 65535
        center = [v / 4095 for v in (45,45,20,20,50,50,50,0)]

        def packets(position, axis=0):
            for i in range(40):
                now = 1_000_000_000 + i * 20_000_000
                arms = {side: dict(position=[0.]*8, velocity=center, joint_stamp_ns=[now]*8)
                        for side in ("left_arm", "right_arm")}
                arms["right_arm"]["position"][axis] = position(i)
                yield now, arms

        adjacent = lambda i: -1.25 + (i % 2) * step
        self.assertGreaterEqual(stationary_window(packets(adjacent),
                                preview_velocity_lsb=_PREVIEW_VELOCITY_LSB)["window_ms"],500)
        for position,axis in ((lambda i: i * step,0), (lambda i: (i % 2) * 2 * step,0),
                              (adjacent,1)):
            with self.assertRaises(ValueError):
                stationary_window(packets(position,axis),preview_velocity_lsb=_PREVIEW_VELOCITY_LSB)
        with self.assertRaises(ValueError):
            stationary_window(packets(adjacent))

    def test_failed_switch_cannot_revive_previous_target(self):
        session=Session()
        a=Mock()
        session.select(lambda:a)
        old=session.generation
        self.assertIs(a,session.active)
        with self.assertRaisesRegex(ValueError,"golden"):session.select(Mock(side_effect=ValueError("golden")))
        self.assertIsNone(session.active)
        self.assertNotEqual(old,session.generation)
        self.assertGreaterEqual(a.policy.reset.call_count,2)
        # A failed policy reset cannot reactivate the previous generation either.
        a.policy.reset.side_effect=ValueError("reset")
        with self.assertRaisesRegex(ValueError,"reset"):session.select(lambda:a)
        self.assertIsNone(session.active)
        self.assertIsNone(session.previous_prediction)

    def test_live_guard_without_commissioned_backend(self):
        g=Supervisor()
        self.assertTrue(g.locked())
        with self.assertRaisesRegex(ValueError,"验收"):g.stage({})
        with self.assertRaises(ValueError):g.press({})
        with self.assertRaises(ValueError):g.renew("old",0)
        self.assertIsNone(g.run)


class ProtectedTracking(unittest.TestCase):
    def setUp(self):
        self.now=10.
        wall_ns=1_700_000_000_000_000_000
        clock=patch("execution.time")
        clock.start().time_ns.return_value=wall_ns
        self.addCleanup(clock.stop)
        self.p=Mock()
        self.p.output_revoked.return_value=True
        self.p.verified_limits.return_value=dict(total_rad=.015,tool_m=.002,speed_rad_s=.06,step_rad=.002,
            duration_s=.5,settle_rad=.0001,pose_rad=.0001,heartbeat_s=.09,target_age_s=.3,
            feedback_age_s=.025,jitter_s=.01,tracking_rad=[.005]*7,prediction_jump_rad=[.01]*7)
        self.p.verify_preview.return_value=dict(links_xyz_m=np.zeros((3,8,3)),min_clearance_m=.10,required_margin_m=.02)
        self.q=np.zeros(16)
        self.p.checked_feedback.side_effect=lambda _:dict(state=self.q.copy(),sequence=self.now,oldest_monotonic=self.now)
        self.g=Supervisor(self.p,lambda:self.now)
        ref=dict(start_state_median=[0]*16,start_state_min=[0]*16,start_state_max=[0]*16,
                 action_min=[-1]*16,action_max=[1]*16,state_min=[-1]*16,state_max=[1]*16)
        chunk=np.zeros((100,16));chunk[0,8]=.01
        self.req=dict(start=self.q,goal=chunk[0,8:15],chunk=chunk,revision="id",reference=ref,
                      sample=dict(oldest_ns=wall_ns,overlap_delta_rad=[0]*7))

    def start(self):
        deadline=self.g.stage(self.req)["deadline"]
        self.g.press(dict(revision="id",start=self.q,goal=self.req["goal"],expires=deadline,token="once"))

    def test_jog_start_median_does_not_block_either_stage(self):
        ref=self.req["reference"]
        ref["start_state_median"][8:15]=[-.05,0,.06522,0,.11063,0,0]
        site=Mock(blockers=[])
        site.preview_path.return_value=dict(deadline=11.,nonce="preview")
        session=SimpleNamespace(active=SimpleNamespace(release=SimpleNamespace(
            reference=ref,id="id")),generation="gen")
        guard=OneShot(site,lambda:self.now)
        sample=dict(state=self.q)
        self.assertEqual(guard.stage(session,sample,self.req["chunk"]).token,"preview")
        self.assertIn("nonce",self.g.stage(self.req))
        self.q[15]=.1
        with self.assertRaisesRegex(ValueError,"夹爪"):
            guard.stage(session,sample,self.req["chunk"])
        with self.assertRaisesRegex(ValueError,"夹爪"):
            self.g.stage(self.req)
        self.p.write_right7.assert_not_called()

    def test_fixed_target_and_timeout(self):
        self.start()
        self.now+=.033; self.g.tick()
        q=self.p.write_right7.call_args.args[0]
        self.assertEqual(q.shape,(7,))
        self.assertGreater(q[0],0);self.assertLess(q[0],.002)
        self.now+=.07
        with self.assertRaisesRegex(ValueError,"时限"):self.g.tick()
        self.g.cancel("timeout")
        with self.assertRaises(ValueError):self.g.press({})
        self.p.write_right7.assert_called_once()
        self.p.revoke_and_hold.assert_called_once()

    def test_large_goal_collision_and_changed_pose(self):
        bad=copy.deepcopy(self.req);bad["goal"][0]=bad["chunk"][0,8]=.1
        with self.assertRaisesRegex(ValueError,"过大"):self.g.stage(bad)
        self.p.verify_preview.side_effect=ValueError("路径碰撞")
        with self.assertRaisesRegex(ValueError,"碰撞"):self.g.stage(self.req)
        self.p.verify_preview.side_effect=None
        expires=self.g.stage(self.req)["deadline"];before=self.q.copy();self.q[4]=.002
        with self.assertRaisesRegex(ValueError,"姿态"):self.g.press(dict(revision="id",start=before,
                    goal=self.req["goal"],expires=expires,token="x"))
        self.p.write_right7.assert_not_called()
