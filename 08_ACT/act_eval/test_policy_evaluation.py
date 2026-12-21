"""Read-only shadow pipeline and trial scoring regression checks."""
import json
from pathlib import Path
import tempfile
import time
from types import SimpleNamespace
import unittest
from unittest.mock import patch

import numpy as np

from experiment import begin,label,summary,score_shadow
from horizon import HorizonScore
from policy_stream import Timeline, input_timing, MAX_PLAN_AGE_NS
from policy_trial import Trial
from registry import ROLES


class Evaluation(unittest.TestCase):
    def test_time_index_blend_and_stale(self):
        t=2_000_000_000
        step=33_333_334
        zeros=np.zeros((100,16))
        series=Timeline()
        series.replace(t,zeros,t)
        series.replace(t+10*step,zeros+1,t+11*step)
        n,target=series.target(t+11*step)
        self.assertEqual(n,1)
        np.testing.assert_allclose(target,.2)
        np.testing.assert_allclose(series.target(t+15*step)[1],1)
        with self.assertRaises(ValueError):series.target(t+10*step+MAX_PLAN_AGE_NS)
        with self.assertRaises(ValueError):series.replace(t+19*step,zeros,t+20*step,.1)

    def test_gripper_seam_uses_physical_range_without_mutating_model_output(self):
        first=np.zeros((100,16))
        first[:,15]=1.05
        second=first.copy()
        second[:,15]=1.04
        series=Timeline()
        series.replace(1,first,1)
        self.assertEqual(series.replace(2,second,2,np.full(8,.01)),[0.]*8)
        self.assertEqual(series.target(2)[1][7],1.)
        self.assertEqual(second[0,15],1.04)
        second[:,15]=.25
        self.assertAlmostEqual(series.replace(3,second,3,np.full(8,.01))[7],.75)
        second[:,15]=1.3
        with self.assertRaisesRegex(ValueError,"夹爪"):series.replace(4,second,4,np.full(8,.01))

    def test_source_clocks(self):
        row=dict(state_ns=[100]*16,camera_ns=dict(zip(ROLES,[30,40,50])))
        self.assertEqual(input_timing(row,110),(10,70))
        with self.assertRaises(ValueError):input_timing(row,99)

    def test_future_command_and_missing_frame(self):
        scorer=HorizonScore(42)
        actions=np.zeros((100,16))
        actions[:,15]=np.arange(100)/100
        for i in range(101):
            scorer.add(dict(index=i,joint_ns=1000000000+i*33333333,scored=True,
                            human=actions[min(i,99)].tolist()),actions if i==0 else None)
        result=scorer.result()
        self.assertEqual((result['pairs'],result['complete_chunks'],result['gripper_mae']),(100,1,0))
        self.assertEqual(result['grasp']['lead_steps'],42)
        scorer=HorizonScore()
        for i in range(5):
            scorer.add(dict(index=i,joint_ns=1+i*33333333,scored=i!=2,human=actions[i]),actions if i==0 else None)
        self.assertEqual(scorer.result()['pairs'],2)

    def test_locked_shadow_and_videos(self):
        import cv2
        class Source:
            def __enter__(self):return self
            def __exit__(self,*args):pass
            def sample(self,*,policy):
                assert policy
                time.sleep(.031)
                now=time.time_ns()
                return dict(state=[0.]*16,state_ns=[now]*16,camera_ns=dict.fromkeys(ROLES,now),
                            human=[0.]*16,action_ns=[now]*2,
                            images={r:np.zeros((480,640,3),np.uint8) for r in ROLES})
        with tempfile.TemporaryDirectory() as directory,patch('policy_trial.Live',Source):
            model=SimpleNamespace(name='fixture',release=SimpleNamespace(id='fixture'),
                                  predict=lambda *args:(np.zeros((100,16)),1.))
            trial=Trial(model,'shadow',1,'fixture',Path(directory))
            result=trial.run(lambda *args,**kwargs:None)
            self.assertEqual(result['status'],'completed',result)
            self.assertGreater(result['predictions'],1)
            for role in ROLES:
                vid=cv2.VideoCapture(str(trial.path/(role+'.avi')))
                try:self.assertEqual(int(vid.get(cv2.CAP_PROP_FRAME_COUNT)),result['frames'])
                finally:vid.release()
            ticks=[json.loads(line) for line in (trial.path/'ticks.jsonl').read_text().splitlines()]
            self.assertTrue(all(t['issued'] is None for t in ticks))
            scored=score_shadow(trial.path,5)
            self.assertGreater(scored['horizon']['pairs'],0)
            self.assertEqual(scored['max_tick_gap_ms'],max(t['tick_gap_ms'] or 0 for t in ticks))
            np.testing.assert_allclose(scored['seam_p99_times_1_5'],1.5*np.asarray(scored['seam_p99']))
            self.assertEqual(summary(Path(directory),'fixture','fixture')['started'],0)

    def test_denominator_includes_stops_and_pending(self):
        with tempfile.TemporaryDirectory() as d:
            root=Path(d)
            for result in ('成功','保护停止'):
                p=begin(root,'revision','series','criterion','condition')
                label(p,result,'video and distances')
                with self.assertRaises(ValueError):label(p,result,'again')
            self.assertEqual(summary(root,'revision','series')['success_rate'],.5)
            begin(root,'revision','series','criterion','condition')
            self.assertIsNone(summary(root,'revision','series')['success_rate'])
