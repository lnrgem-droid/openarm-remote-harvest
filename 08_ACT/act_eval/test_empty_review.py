import unittest
import numpy as np
from autoread import empty_review as checks
from autoread import read


class EmptyReview(unittest.TestCase):
    def test_previous_clean_window_is_not_current(self):
        rows=[dict(velocity=[0.]*16, drive_sample_ns=[t,t+1000])
              for t in range(1, 601_000_000, 10_000_000)]
        rows[-3]["velocity"][8]=-.032967
        h=checks.speed_history(rows,.01485)
        self.assertGreater(h["longest_within_ms"],500)
        self.assertAlmostEqual(h["trailing_within_ms"],9.999)
        rows[-1]["velocity"][8]=.032967
        self.assertEqual(checks.speed_history(rows,.01485)["trailing_within_ms"],0)

    def test_left_gripper_separate_report_preserves_health_checks(self):
        self.rows[1]["effort"][7]=.25
        r=checks.assess(self.rows,checks.NAMES,self.reference["urdf_sha256"])
        self.assertFalse(r["left_gripper_monitor"]["policy_controlled"])
        self.assertEqual(r["left_gripper_monitor"]["opening_span_pp"],0)
        self.assertEqual(r["effort_frames_over"],1)
        self.assertEqual(r["effort"][7]["over_count"],1)
        self.assertTrue(any("左夹爪保持力矩" in line for line in checks.lines(r)))
        self.assertFalse(r["motion_authorized"])

    def test_speed_history_splits_spikes_discontinuities_and_restarts(self):
        rows = [dict(velocity=[0.]*16, drive_sample_ns=[t,t+1000])
                for t in range(1, 601_000_000, 10_000_000)]
        rows[30]["velocity"][8] = -.032967
        history = checks.speed_history(rows,.01485)
        self.assertAlmostEqual(history["longest_within_ms"],289.999)
        self.assertEqual(history["counts"],{"openarm_right_joint1":1})
        rows[0]["drive_sample_ns"][1] = rows[1]["drive_sample_ns"][1]
        self.assertEqual(checks.speed_history(rows,.01485)["counts"],history["counts"])
        rows[0]["drive_sample_ns"][1] = 1001
        del rows[26:35]
        self.assertAlmostEqual(checks.speed_history(rows,.01485)["longest_within_ms"],249.999)
        rows[-1]["drive_epoch"] = [1,1]
        self.assertIsNone(checks.speed_history(rows,.01485))

    def setUp(self):
        self.snapshot,self.reference=checks.snapshot()
        self.rows=[dict(position=self.snapshot["archived"],effort=[0.]*16) for i in range(4)]

    def test_all_channels_and_single_peak(self):
        self.rows[1]['effort'][3]=-5.
        r=checks.assess(self.rows,checks.NAMES,self.reference["urdf_sha256"])
        self.assertFalse(r["motion_authorized"])
        self.assertEqual(r["effort_frames_over"],1)
        self.assertEqual(r["effort"][3]["observed_peak"],5.)
        self.assertEqual(r["effort"][3]["name"],"openarm_left_joint4")
        self.assertEqual(r["workspace"]["empty_axes"],"Y")
        self.assertAlmostEqual(r["workspace"]["available_mm"][1],-32.53867)
        self.assertIn("sphere_rejection",r)
        wrist=next(p for p in r["fixed_overlaps"]["right"] if p["segments"]==[6,8])
        self.assertAlmostEqual(wrist["center_distance_mm"],37.5)
        self.assertAlmostEqual(wrist["radii_sum_mm"],159.)
        self.assertAlmostEqual(wrist["gap_mm"],-121.5)
        self.assertTrue(r["urdf_matched"])

    def test_static_wrist_not_return_path(self):
        r=checks.assess(self.rows,checks.NAMES)
        self.assertFalse(r["urdf_matched"])
        b=r["wrist_mm"]
        self.assertAlmostEqual(b["right"]["upper_mm"],3.95565,places=4)
        self.assertAlmostEqual(b["left"]["upper_mm"],3.71959,places=4)
        self.assertFalse(r["motion_authorized"])

    def test_geometry_mismatch(self):
        r=checks.assess(self.rows,checks.NAMES,"other")
        self.assertNotIn("workspace",r)
        self.assertIn("geometry_error",r)
        self.assertFalse(r["motion_authorized"])

    def test_saved_start_uses_actual_and_separate_gripper_units(self):
        saved = {side: dict(actual=[0.]*7+[-.5], sha256=side) for side in ("left", "right")}
        q = np.zeros(16)
        q[7] = q[15] = .5
        q[6] = -.034
        q[15] += .05
        result = checks.compare_starts(q, saved, -1., self.reference["draft_reference"])
        self.assertEqual(result["left"]["outside"], ["J7"])
        self.assertEqual(result["right"]["outside"], ["夹爪"])
        self.assertAlmostEqual(result["right"]["grip_delta_pp"], 5.)
        self.assertEqual(saved["left"]["actual"][7], -.5)

    def test_final_window_uses_drive_stamps_and_includes_spikes(self):
        rows = [dict(position=[0.]*16, velocity=[0.]*16, drive_sample_ns=[t, t+5])
                for t in range(1, 600_000_002, 10_000_000)]
        rows[1]["velocity"][2] = .04
        rows[-3]["velocity"][8] = .033
        result = checks.recent_rest(rows, .01485)
        self.assertEqual(result["speed_exceeded"], ["openarm_right_joint1"])
        self.assertEqual(result["position_changes"], [])
        self.assertEqual(result["samples"], 51)
        self.assertEqual(result["speed_detail"]["openarm_right_joint1"]["over_count"], 1)
        self.assertEqual(result["speed_detail"]["openarm_right_joint1"]["position_span"], 0)
        self.assertEqual(result["speed_detail"]["openarm_right_joint1"]["last_over_ms_ago"], 20.)
        rows[-3]["drive_sample_ns"][1]=rows[-4]["drive_sample_ns"][1]
        self.assertEqual(checks.recent_rest(rows,.01485)["speed_exceeded"],["openarm_right_joint1"])
        rows[-3]["drive_sample_ns"]=rows[-4]["drive_sample_ns"][:]
        self.assertIn("reason",checks.recent_rest(rows,.01485))
        rows[-3]["drive_sample_ns"]=[580000001,580000006]
        del rows[20:25]
        self.assertIn("reason", checks.recent_rest(rows, .01485))

    def test_handover_drift_and_stale_return(self):
        home = dict(side="left", phase="completed", busy=False, handover_target_rad=[0.]*8,
                    handover_follower_rad=[.03]+[0.]*7, handover_leader_rad=[0.]*8)
        snap = dict(leader_session_id=3, watchdog_session_id=4, modes=["FOLLOW"]*2,
                    state="RUNNING", fault_bits=0, aligned=True, feedback_fresh_for_control=True,
                    left_target_rad=[0.]*7, leader_axes=[0.]*16, left_saved_actual=[0.]*8,
                    left_saved_target=[0.]*8, home=home)
        data = dict(controller_before=dict(snap), controller_after=snap,
                    ros=[dict(position=[.03]+[0.]*5+[-.04]+[0.]*9)],
                    saved_starts=dict(left=dict(actual=[0.]*8)))
        result = checks.left_handover(data,self.reference)
        self.assertEqual(result["already_outside"], ["J1"])
        self.assertEqual(result["outside_after"], ["J7"])
        data["parameters"]={"gripper_max_rad":-1.}
        snap.update(snapshot_monotonic_ns=50_000_000,applied_axes=[0.]*7+[-.25]+[0.]*8)
        data["ros"][0].update(drive_sample_ns=[1,2],effort=[0.]*16)
        data["ros"][0]["position"][7]=.022
        result=checks.left_handover(data,self.reference)
        self.assertEqual(result["gripper"]["command_pct"],25.)
        self.assertEqual(result["gripper"]["actual_pct"],50.)
        snap["snapshot_monotonic_ns"]=200_000_000
        self.assertNotIn("gripper",checks.left_handover(data,self.reference))
        snap["leader_session_id"]=7
        self.assertIsNone(checks.left_handover(data,self.reference))
        self.assertIn("会话变化",read.controller_lines(data)[0])
        snap.update(leader_session_id=3,state="FAULT",fault_bits=1,reason="leader action receive timeout")
        self.assertIsNone(checks.left_handover(data,self.reference))
        self.assertIn("主臂动作包超时",read.controller_lines(data)[0])
        self.assertIn("未知",read.controller_lines({})[0])

    def test_malformed(self):
        with self.assertRaises(ValueError):
            checks.assess(self.rows,checks.NAMES[::-1])
        self.rows[0]['effort'][4]=np.nan
        with self.assertRaises(ValueError):
            checks.assess(self.rows,checks.NAMES)
