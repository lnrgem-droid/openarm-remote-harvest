"""Production geometry, writer arbitration and live prediction checks with inert inputs."""
import importlib.util
from pathlib import Path
import sys
import types
import unittest
from unittest.mock import Mock, patch

import numpy as np
import geometry
import site_config
from prediction_watch import compare

# The overlay installs these three modules together in the ROS Python package.
pkg=types.ModuleType("bench_ros")
pkg.__path__=[str(Path(__file__).parent/"integration")]
sys.modules.update({"bench_ros":pkg,"bench_ros.geometry":geometry,"bench_ros.site_config":site_config})
from bench_ros.follower_jog import JogAuthority, EXPECTED_NAMES


def chain(y):
    return dict(base_xyz_m=[0,y,0],base_rotation=np.eye(3),joint_xyz_m=[[.1,0,0]]*7,
                joint_rpy_rad=[[0,0,0]]*7,joint_axis=[[0,0,1]]*7,tip_xyz_m=[.1,0,0],
                lower_rad=[-2]*7,upper_rad=[2]*7,cover_radius_m=[.005]*8)


def scene():
    return geometry.Scene(dict(frame="bench",left=chain(-1),right=chain(0),
                         obstacle_spheres=[dict(xyz_m=[0,1,0],radius_m=.01)]))


class Writer(unittest.TestCase):
    def setUp(self):
        self.now=5_000_000_000
        self.clock=patch("bench_ros.follower_jog.time.monotonic_ns",side_effect=lambda:self.now)
        self.clock.start();self.addCleanup(self.clock.stop)
        self.writer=w=JogAuthority(-1.0)
        self.node=n=Mock()
        n.enable_left=True;n.latest_action.axes=[0]*16
        n.stop_intent=None;n.safety=dict(state="RUNNING",fault_bits=0)
        n.latest_action.session_id=n.applied_session=101
        n.safety.update(leader_session_id=101,watchdog_session_id=202)
        n.safety_rx_ns=n.last_action_rx_ns=self.now
        n.positions=[0.]*16;n.efforts=n.velocities=n.applied_axes=[0.]*16
        n.collection.saved_left=dict(saved_unix_s=1, actual=[0.]*8)
        n.collection.saved=dict(saved_unix_s=2, actual=[0.]*8)
        for side,save in zip(("left","right"),(n.collection.saved_left,n.collection.saved)):
            save.update(schema_version=2,robot="OpenArm-v10-"+side,leader=[0.]*8,target=[0.]*8)
        n.collection.standard_home.busy=n.collection.calibration.active=False
        n.collection.status.return_value=dict(left_mode="FOLLOW",right_mode="FOLLOW",recording=False,
            return_phase="idle",transitioning_arms=[],right_servo_release_required=False,
            right_servo_release_pending=False,
            left_align_active=False,right_master_align_active=False,left_master_align_active=False,
            right_master_align_detail=dict(servo_released=True),left_master_align_detail=dict(servo_released=True))
        self.l=dict(pose_rad=.001,rest_rad=.001,rest_rad_s=.001,grip_fraction=.002,handover_rad=.01,
                    total_rad=.02,feedback_age_s=.03,effort_abs_max=[1]*16,heartbeat_s=.07,
                    target_age_s=.5,step_rad=.002,tool_m=.02,stop_distance_m=.001,clearance_margin_m=.001,
                    duration_s=1,speed_rad_s=.1)
        w.record=Mock(digest="config",scene=scene())
        w.record.limits.return_value=self.l
        for age in range(520_000_000,-1,-10_000_000):
            self.now=5_000_000_000-age
            self.observe()
        self.r=dict(config="config",revision="bench",lease="a"*32,start=[0]*16,
                    goal=[.01,0,0,0,0,0,0],expires_ns=self.now+100_000_000)

        self.r["nonce"]=self.op("prepare")["nonce"]

    def observe(self):
        mode=(5 if self.writer.restricted else 1) if self.writer.owner=="model" else 0
        msg=types.SimpleNamespace(name=list(EXPECTED_NAMES),position=self.node.positions,velocity=self.node.velocities,effort=self.node.efforts,header=types.SimpleNamespace(frame_id=f"act-v2/{self.now}/{self.now}/{mode}/{mode}/11/12"))
        self.writer.observed(self.node,msg)

    def test_saved_pose_is_bilateral_and_bound_to_preview(self):
        self.node.collection.saved_left["actual"][4]=.02
        with self.assertRaisesRegex(ValueError,"左臂 J5"):
            self.op("claim")
        self.node.collection.saved_left["actual"][4]=0
        self.node.collection.saved["actual"][7]=-.1
        with self.assertRaisesRegex(ValueError,"右夹爪"):
            self.op("prepare")
        self.node.collection.saved["actual"][7]=0
        self.r["nonce"]=self.op("prepare")["nonce"]
        self.node.collection.saved["saved_unix_s"]+=1
        with self.assertRaisesRegex(ValueError,"重新保存"):
            self.op("claim")
        self.assertEqual(self.writer.owner,"teleop")

    def op(self,cmd,**kw):
        return self.writer.request(self.node,"act_"+cmd,{**self.r,**kw},self.now)

    def test_single_writer_freezes_all_other_axes_and_drops_old_lease(self):
        self.op("claim")
        self.now+=20_000_000;self.observe()
        self.op("step",seq=1,sent_ns=self.now,q=[.001,0,0,0,0,0,0])
        selected,tag=self.writer.arbitrate(self.node,[.5]*16,self.now)
        self.assertEqual(selected,[0]*8+[.001]+[0]*7)
        self.assertTrue(tag.startswith("act-run/"))
        self.op("stop")
        self.assertEqual(self.writer.arbitrate(self.node,[1]*16,self.now),([0.]*16,"act-hold"))
        with self.assertRaisesRegex(ValueError,"撤销"):self.op("feedback")
        self.node.latest_action.axes=[1]*16
        with self.assertRaisesRegex(ValueError,"停稳窗口|位置差"):self.op("handback")
        self.assertEqual(self.writer.owner,"hold")

    def test_repeated_lease_out_of_order_and_lost_gateway(self):
        self.op("claim")
        self.now+=20_000_000;self.observe()
        with self.assertRaisesRegex(ValueError,"乱序"):
            self.op("step",seq=2,sent_ns=self.now,q=[0]*7)
        self.now+=60_000_000;self.observe()
        _,tag=self.writer.arbitrate(self.node,[1]*16,self.now)
        self.assertEqual(tag,"act-hold")
        self.assertEqual(self.writer.owner,"hold")

    def test_drive_restart_revokes_both_arms(self):
        self.op("claim")
        self.writer.driver_epoch=(11,13)
        selected,tag=self.writer.arbitrate(self.node,[1]*16,self.now)
        self.assertEqual((selected,tag),([0.]*16,"act-hold"))

    def test_hardware_and_configuration_gates(self):
        self.writer.driver_ok=False
        with self.assertRaisesRegex(ValueError,"双臂驱动"):self.op("claim")
        self.assertEqual(self.writer.owner,"teleop")
        self.observe()
        with self.assertRaisesRegex(ValueError,"已使用"):self.op("claim")
        with self.assertRaisesRegex(ValueError,"位移"):self.op("prepare",goal=[1]*7)
        self.r["nonce"]=self.op("prepare")["nonce"]
        self.node.collection.status.return_value["recording"]=True
        with self.assertRaisesRegex(ValueError,"采集"):self.op("claim")

    def test_obstacle_blocks_and_path_is_in_mm(self):
        s=scene()
        g=s.sweep(np.zeros(16),self.r["goal"],self.l)
        self.assertGreater(g["delta_mm"][1],6)
        s.centres[:]=[[.4,0,0]]
        with self.assertRaisesRegex(ValueError,"净空"):s.sweep(np.zeros(16),self.r["goal"],self.l)

    def test_wrist_cover_reports_self_overlap_without_obstacles_nearby(self):
        s=scene()
        s.right.radii[[5,7]]=[.074,.085]
        with self.assertRaisesRegex(ValueError,"右臂起点自身第6、8段球形包络"):
            s.sweep(np.zeros(16),np.zeros(7),self.l)

    def test_overlap_uses_entire_horizon_and_only_right_joints(self):
        old=np.zeros((100,16))
        new=old.copy();new[20,4]=2;new[50,10]=.13
        s=dict(state_ns=[1_033_333_333]*16)
        compare((1_000_000_000,old),s,new)
        self.assertEqual(s["overlap_delta_rad"],[0,0,.13,0,0,0,0])


if __name__=="__main__":unittest.main()
