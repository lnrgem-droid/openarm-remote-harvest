"""Offline tests with simulated drives only. Run from act_eval, no Jetson required."""
import importlib.util
import json
from pathlib import Path
import sys
import unittest
from unittest.mock import Mock,patch
from types import SimpleNamespace
import numpy as np
import test_empty_jog as bench
from bench_ros.follower_jog import EXPECTED_NAMES

spec=importlib.util.spec_from_file_location('bench_ros.return95',Path(__file__).with_name('return95.py'))
mod=importlib.util.module_from_spec(spec)
spec.loader.exec_module(mod)


class ReturnTest(unittest.TestCase):
    def setUp(self):
        self.now=5_000_000_000
        mock_time=patch('bench_ros.follower_jog.time.monotonic_ns',side_effect=lambda:self.now)
        mock_time.start()
        self.addCleanup(mock_time.stop)
        self.w=w=mod.ReturnAuthority(-1.0472)
        self.l=dict(pose_rad=.024,rest_rad=.002,rest_rad_s=.01,grip_fraction=.04,handover_rad=.05,
                total_rad=.4,feedback_age_s=.03,effort_abs_max=[1]*16,heartbeat_s=.08,
                step_rad=.01,tool_m=.45,stop_distance_m=.001,clearance_margin_m=.001,
                duration_s=5,speed_rad_s=.4,tracking_rad=[.09]*7,grip_tracking=.15,grip_step=.02,
                grip_speed_s=.6,jitter_s=.03,tcp_min_m=[-2]*3,tcp_max_m=[2]*3)
        w.record=Mock(digest='test',scene=bench.scene())
        w.record.limits.return_value=self.l
        w.record.models={mod.REV:dict(return95=dict(evidence='SIMULATED',episode_sha256=mod.EPISODE))}
        self.node=n=Mock()
        n.positions=[0.]*8+[-1.174753948,-.005531395,.012779431,1.77519646,-.032616159,.048638132,1.107614252,-.14134]
        n.applied_axes=n.positions.copy()
        n.efforts=[0.]*16
        n.velocities=[0.]*16
        n.safety=dict(state='RUNNING',fault_bits=0)
        n.enable_left=True
        n.stop_intent=None
        n.collection.standard_home.busy=False
        n.collection.saved={'version':96}
        n.collection.status.return_value=dict(left_mode='FOLLOW',right_mode='FOLLOW',recording=False,
            transitioning_arms=[],left_align_active=False,right_master_align_active=False,
            left_master_align_active=False,right_servo_release_pending=False,
            right_master_align_detail=dict(servo_released=True),left_master_align_detail=dict(servo_released=True))
        for _ in range(53):self.advance()
        self.args=dict(config='test',episode=mod.EPISODE)

    def advance(self,ms=10):
        self.now+=ms*1_000_000
        w=self.w
        n=self.node
        n.safety_rx_ns=n.last_action_rx_ns=self.now
        mode={'teleop':0,'model':1,'hold':2}[w.owner]
        w.observed(n,SimpleNamespace(name=list(EXPECTED_NAMES),position=n.positions,velocity=n.velocities,
            effort=n.efforts,header=SimpleNamespace(frame_id=f'act-v2/{self.now}/{self.now}/{mode}/{mode}/11/12')))

    def ask(self,cmd,**params):
        return self.w.request(self.node,'act_'+cmd,{**self.args,**params},self.now)

    def claim(self):
        self.preview=self.ask('pose95_preview')
        self.assertEqual(self.w.owner,'teleop')
        self.args.update(nonce=self.preview['nonce'])
        self.args['lease']=self.ask('pose95_claim',permit_ns=self.now+65_000_000)['lease']

    def tick(self):
        self.advance(15)
        return self.ask('pose95_tick',seq=self.w.seq+1,sent_ns=self.now,permit_ns=self.now+65_000_000)

    def test_round_trip(self):
        self.claim()
        for i in range(265):
            prev=self.w.selected.copy()
            result=self.tick()
            out,tag=self.w.arbitrate(self.node,[1.]*16,self.now)
            self.assertEqual(out[:8],[0.]*8)
            self.assertLessEqual(max(abs(np.subtract(out[8:15],prev[8:15]))),.01)
            if result['done']:break
            self.assertTrue(tag.startswith('act-run/'))
            # Simulate a gradual equilibrium offset like the recorded one.
            offset=np.subtract(mod.MEASURED,mod.COMMAND)
            self.node.positions=out[:8]+list(np.add(out[8:],result['elapsed']*offset))
        self.assertTrue(result['done'])
        self.assertEqual(self.w.owner,'hold')
        self.assertEqual(self.node.collection.saved,{'version':96})
        np.testing.assert_allclose(self.w.selected[8:],mod.COMMAND)
        with self.assertRaises(ValueError):self.ask('pose95_verify')
        for i in range(52):self.advance()
        self.assertTrue(self.ask('pose95_verify')['verified'])

    def test_not_approved(self):
        self.w.record.models[mod.REV].clear()
        with self.assertRaisesRegex(ValueError,'验收'):self.ask('pose95_preview')
        self.assertEqual(self.w.owner,'teleop')

    def test_blocked_path(self):
        self.w.record.scene.centres[:]=[0,0,0]
        with self.assertRaisesRegex(ValueError,'净空'):self.ask('pose95_preview')
        self.assertEqual(self.w.owner,'teleop')

    def test_empty_workspace_blocks_preview_and_reports_both(self):
        self.l['tcp_min_m'][1] = -.001
        self.l['tcp_max_m'][1] = .001
        with self.assertRaisesRegex(ValueError, '工作区为空 Y.*实测路径.*指令路径'):
            self.ask('pose95_preview')
        self.assertIsNone(self.w.ticket95)
        self.assertEqual(self.w.owner, 'teleop')

    def test_one_failed_branch_blocks_claim(self):
        nonce = self.ask('pose95_preview')['nonce']
        original = self.w.policy_path
        def gate(q, target, start, limits):
            if np.array_equal(target, mod.MEASURED[:7]):
                raise ValueError("净空不足")
            return original(q, target, start, limits)
        with patch.object(self.w, 'policy_path', side_effect=gate):
            with self.assertRaisesRegex(ValueError, '实测路径 净空不足'):
                self.ask('pose95_claim',nonce=nonce,permit_ns=self.now+65_000_000)
        self.assertIsNone(self.w.ticket95)
        self.assertEqual(self.w.owner, 'teleop')

    def test_obstacle_indices_on_both_sides(self):
        for y, side in [(-1., '左'), (0., '右')]:
            self.w.record.scene.centres[:]=[0,y,0]
            with self.assertRaisesRegex(ValueError, side+'臂第1段与障碍球'+r'\[0\]'):
                self.ask('pose95_preview')

    def test_held_or_recording(self):
        self.node.collection.status.return_value['recording']=True
        with self.assertRaisesRegex(ValueError,'采集'):self.ask('pose95_preview')

    def test_expired(self):
        nonce=self.ask('pose95_preview')['nonce']
        self.advance(8100)
        with self.assertRaisesRegex(ValueError,'预览失效'):self.ask('pose95_claim',nonce=nonce)

    def test_stop_and_replay(self):
        self.claim()
        self.tick()
        self.ask('stop')
        self.assertEqual(self.w.owner,'hold')
        with self.assertRaises(ValueError):self.tick()
        with self.assertRaises(ValueError):self.ask('pose95_claim')

    def test_no_other_target(self):
        self.claim()
        with self.assertRaises(ValueError):self.ask('pose95_tick',q=[0]*8)
        self.assertEqual(self.w.owner,'hold')

    def test_no_interleaving(self):
        self.claim()
        with self.assertRaises(ValueError):self.ask('policy_step',q=[0]*8)
        self.assertEqual(self.w.owner,'hold')

    def test_missing_heartbeat(self):
        self.claim()
        self.tick()
        for _ in range(7):self.advance()
        self.assertEqual(self.w.arbitrate(self.node,[1.]*16,self.now)[1],'act-hold')

    def test_stale_telemetry(self):
        self.claim()
        self.tick()
        self.now+=31_000_000
        self.assertEqual(self.w.arbitrate(self.node,[1.]*16,self.now)[1],'act-hold')

    def test_effort_exceeded(self):
        self.claim()
        self.node.efforts[10]=2.
        with self.assertRaisesRegex(ValueError,'力矩'):self.tick()
        self.assertTrue(self.w.contact_hold)

    def test_act_still_checks_saved_start(self):
        self.node.collection.saved_left=dict(saved_unix_s=1,actual=[0.]*8)
        self.node.collection.saved=dict(saved_unix_s=1,actual=[0.]*8)
        with self.assertRaisesRegex(ValueError,'未到保存'):self.w.saved_start(self.node,self.l)
        self.assertEqual(self.w.owner,'teleop')

    def test_no_false_arrival(self):
        self.claim()
        for _ in range(200):
            result=self.tick()
            self.node.positions=self.w.selected.copy()
            self.assertFalse(result['done'])
        self.ask('stop')
        with self.assertRaises(ValueError):self.ask('pose95_verify')

if __name__=='__main__':unittest.main()
