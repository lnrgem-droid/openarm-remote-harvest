"""Offline tests. No SSH or ROS connection."""
import json
import unittest
from unittest.mock import patch

import numpy as np

from pose95 import preflight
from offline.return95_review import segment_bounds, travel_weights, transform


class Review(unittest.TestCase):
    def test_snapshot(self):
        result = preflight.describe()
        self.assertIn('离线历史姿态', result)
        self.assertIn('无可用空间的轴为 Y', result)
        self.assertNotIn('无可用空间的轴为 YZ', result)
        self.assertIn('额外余量为零', result)
        self.assertIn('净空未通过 · 要求大于 20.00 mm', result)
        self.assertEqual(result.count('须大于 20.0 mm'),3)
        self.assertEqual(result.count('第6、8段'), 3)
        self.assertEqual(result.count('越界 XYZ'), 3)

    def test_missing_state_and_invalid_grip(self):
        for bad in [[0]*8, [float('nan')]*16, [0]*15+[.05]]:
            with self.assertRaises(ValueError):
                preflight.describe(bad)

    def test_changed_fixture(self):
        with patch.object(preflight, 'DIGEST', 'unknown'):
            with self.assertRaisesRegex(ValueError, '摘要'):
                preflight.describe()

    def test_static_and_endpoint(self):
        source = json.loads((preflight.HERE/'review_fixture.json').read_bytes())
        q = np.array(source['archived'])
        current = preflight.describe(q)
        self.assertIn('反馈快照', current)
        np.testing.assert_array_equal(q, source['archived'])
        scene = preflight.Scene(source['scene'])
        review = scene.workspace_review(q, q[8:15], source['limits'])
        self.assertEqual(review['interpolation_mm'], 0)
        np.testing.assert_allclose(review['available_mm'], [80.37884,-32.53867,19.38209])
        self.assertEqual(review['start_mm'], review['end_mm'])
        with self.assertRaises(ValueError):
            scene.workspace_review(q, q[8:15], dict(source['limits'], step_rad=0))

    def test_interior_crossing_not_cleared_by_two_samples(self):
        q = np.zeros((2,16))
        q[1,15] = .02
        weights = np.zeros((2,16))
        weights[1,15] = 1000
        low, half = segment_bounds(q, weights, [(0,1)], np.array([[9.],[9.]]))
        self.assertLess(low[0,0], 0)
        self.assertEqual(half[0,1], 10)

    def test_mimic_fingers_keep_relative_motion(self):
        q = np.zeros((2,16))
        q[1,8], q[1,15] = 1., .01
        joints = {1:(0,'revolute',transform(),None,8),
                  2:(1,'prismatic',transform(),None,15),3:(1,'prismatic',transform(),None,15)}
        weights = travel_weights([np.array([[0,0,100.]])]*4, joints, q)
        self.assertEqual(weights[3,8], 110.)
        low, half = segment_bounds(q, weights, [(2,3)], np.array([[30.],[30.]]))
        self.assertAlmostEqual(low[0,0], 20., places=4)
        self.assertEqual(half[0,3], 60.)
