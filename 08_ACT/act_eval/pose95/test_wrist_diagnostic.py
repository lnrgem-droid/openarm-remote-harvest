"""No ROS, no motion: verify interval coverage and keep the live gates independent."""
import json
from unittest import TestCase
from unittest.mock import patch

import numpy as np
from pose95 import preflight as p, wrist_diagnostic as w


class WristGrid(TestCase):
    def setUp(self):
        self.f = json.loads((p.HERE/'review_fixture.json').read_bytes())
        self.q = np.array(self.f['archived'])

    def test_archived_ranges_and_offline_margin(self):
        review = w.evaluate(self.q,self.f,p.DIGEST)
        self.assertFalse(review["motion_authorized"])
        self.assertFalse(review["below_requirement_everywhere"])
        self.assertEqual(review["required_mm"],20)
        self.assertEqual(self.f["limits"]["stop_distance_m"],.02)
        self.assertEqual(self.f["limits"]["clearance_margin_m"],0)
        self.assertLess(review["right_rectangle"]["upper_mm"],4.34)
        self.assertLess(review["left_fixed"]["upper_mm"],3.72)
        self.assertAlmostEqual(review["right_sample_mm"]["measured"],4.244596657)
        self.assertGreater(review["right_rectangle"]["lower_mm"],3.84)
        self.assertLess(review["full_domain"]["upper_mm"],27.16)
        self.assertFalse(review["full_domain"]["positive_surface_gap"])
        self.assertEqual(review['limit_corners_without_positive_gap'],2)
        for key in ['left_fixed','right_rectangle']:
            self.assertTrue(review[key]['positive_surface_gap'])
            self.assertEqual(review[key]['margin_status'],'below')
        with self.assertRaisesRegex(ValueError,'净空'):
            p.Scene(self.f['scene']).sweep(self.q,self.f['measured'], self.f['limits'])

    def test_feedback_outside_saved_rectangle_is_not_reused(self):
        self.q[13:15]=[-.785398,1.570796]
        report = w.evaluate(self.q,self.f,p.DIGEST)
        self.assertFalse(report['right_rectangle']['positive_surface_gap'])
        self.assertNotIn('right_sample_mm',report)
        self.assertIn("不能确认网格分离",p.describe(self.q))
        self.assertFalse(report['motion_authorized'])

    def test_invalid_angles(self):
        for invalid in [[0,2],[np.nan,0],[1,0]]:
            self.q[13:15]=invalid
            with self.assertRaises(ValueError):
                w.evaluate(self.q,self.f,p.DIGEST)

    def test_bad_grid_does_not_suppress_original_rejection(self):
        with patch.object(w,'GRID_HASH','unknown'):
            result=p.describe()
        self.assertIn('网格未核实',result)
        self.assertIn('球形包络净空下界',result)
        with self.assertRaises(ValueError):
            w.evaluate(self.q,self.f,'changed')

    def test_cell_boundary_and_unobserved_middle(self):
        lo,hi=np.array([0,0]),np.array([1,1])
        distances=np.array([[10.,10.],[10.,0.]])
        for points in [[[.5,.5]],[[.25,.8],[.8,.25]],[[1,1]]]:
            report=w.cell_range(distances,lo,hi,points,1)
            self.assertEqual(report['lower_mm'],0)
        self.assertGreater(w.cell_range(distances,lo,hi,[[0,0]],1)['lower_mm'],9.49)
        self.assertFalse(w.cell_range(distances,lo,hi,[[0,0]],22)['positive_surface_gap'])

    def test_balls_overlap_at_any_angle(self):
        scene=p.Scene(self.f['scene'])
        for q in [self.q[8:15],self.f['command'],self.f['measured'],scene.right.lower,scene.right.upper]:
            xyz,r=scene.right.cover(scene.right.points(np.array(q)))
            self.assertAlmostEqual(np.linalg.norm(xyz[29]-xyz[35])*1000,37.5)
            self.assertAlmostEqual((r[29]+r[35])*1000,197.28752971471053)
