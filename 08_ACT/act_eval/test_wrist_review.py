import unittest
import numpy as np
from offline.wrist_review import linear_bounds, check_box, verified


class WristReview(unittest.TestCase):
    def test_separate_tracks(self):
        q = np.array([[[0.,0.],[.01,-.02]], [[1.,1.],[1.,1.]]])
        bound = linear_bounds(q, [[5,4],[6,7]], 100)
        np.testing.assert_allclose(bound, [[2.5],[6]])

    def test_no_optimism_over_gap(self):
        self.assertLess(linear_bounds([[0,0],[0,.1]], [3,4], 100)[0], 0)
        self.assertAlmostEqual(check_box(4.25, 100, [.05,.05]), 14.25)

    def test_rejects_invalid_inputs(self):
        with self.assertRaises(ValueError):
            check_box(4, 99, [.05,-.05])
        with self.assertRaises(ValueError):
            linear_bounds([[0,0],[np.nan,1]], [1,1], 100)
        with self.assertRaises(ValueError):
            verified(__file__, '0'*64)
