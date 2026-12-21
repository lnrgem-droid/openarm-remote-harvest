"""Read only archived data and exercise the application with inert feedback."""
from pathlib import Path
import json,hashlib,unittest
from unittest.mock import Mock
import numpy as np
import test_empty_jog as bench
from site_config import PULL95_SHA256,PULL95_STATE,check_pull95,empty_guard,RIGHT_PULL_REVISION,EMPTY_GUARD
DATA=Path(__file__).parent/'tests95'
def read(name):
    return json.loads((DATA/name).read_bytes())

class Start95(unittest.TestCase):
    def setUp(self):
        pair=read("episode_0095.json")["collection_motion_at_start"]
        self.saved=pair['saved']
        self.left=read("left.json")
        self.old=read("saved_0096.json")
        self.limits=dict(pose_rad=.023270008,grip_fraction=.040799524)
        self.assertEqual(pair["saved_left"],self.left)
        self.w=bench.JogAuthority(-1.0472)
        self.n=Mock()
        self.n.collection.saved_left=self.left
        self.n.collection.saved=self.saved
        self.n.positions=self.left['actual']+self.saved['actual']
        self.q=self.w.state(self.n)

    def test_canonical_95(self):
        self.assertEqual(hashlib.sha256((DATA/"episode_0095.json").read_bytes()).hexdigest(),PULL95_SHA256)
        np.testing.assert_array_equal(self.q[8:],PULL95_STATE)
        self.assertAlmostEqual(self.q[15],.19944410065988669)
        self.w.saved_start(self.n,self.limits,self.q)
        m=read("model.json")
        self.assertLessEqual(max(abs(self.q[8:15]-m['start_state_median'][8:15])),.05)
        self.assertTrue(m['start_state_min'][15]<=self.q[15]<=m['start_state_max'][15])

    def test_no_silent_fallback_to_96(self):
        self.n.collection.saved=self.old
        self.n.positions[8:]=self.old["actual"]
        q=self.w.state(self.n)
        with self.assertRaisesRegex(ValueError,'现场保存位.*第 95 条'):self.w.saved_start(self.n,self.limits,q)
        with self.assertRaisesRegex(ValueError,'第 95 条'):check_pull95(q[8:],self.limits,'模型输入')

    def test_96_feedback_and_preview_rejected(self):
        self.n.positions[8:]=self.old['actual']
        with self.assertRaisesRegex(ValueError,'当前实测.*第 95 条'):self.w.saved_start(self.n,self.limits,self.q)
        q=self.w.state(self.n)
        self.n.positions[8:]=self.saved['actual']
        with self.assertRaisesRegex(ValueError,'预览起姿.*第 95 条'):self.w.saved_start(self.n,self.limits,q)

    def test_left_still_required(self):
        self.n.positions[3]-=.1
        with self.assertRaisesRegex(ValueError,'左臂'):self.w.saved_start(self.n,self.limits,self.q)

    def test_command_not_measurement(self):
        self.n.positions[8:]=self.saved['target']
        with self.assertRaisesRegex(ValueError,'第 95 条'):self.w.saved_start(self.n,self.limits,self.q)

    def test_grip_and_invalid(self):
        q=self.q[8:].copy()
        for x in [.0785,float('nan'),float('inf'),-.01,1.5]:
            q[7]=x
            with self.assertRaises(ValueError):check_pull95(q,self.limits,'实测')

    def test_only_restricted_pull(self):
        self.assertEqual(empty_guard(RIGHT_PULL_REVISION,'empty'),EMPTY_GUARD)
        self.assertNotEqual(EMPTY_GUARD,'right-pull-1s-3mm-v4')
        self.assertIsNone(empty_guard(RIGHT_PULL_REVISION,'loaded'))
        self.assertIsNone(empty_guard('other','empty'))
        self.n.collection.saved=self.old
        self.n.positions[8:]=self.old['actual']
        self.w.saved_start(self.n,self.limits)
