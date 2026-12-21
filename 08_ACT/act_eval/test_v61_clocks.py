import unittest
from observations import FrameContinuity
from registry import ROLES
from site_config import check_live_timing
from test_joint_v6 import config,limits

class DeviceClock(unittest.TestCase):
    def sample(self,i,dt):
        t=dict.fromkeys(ROLES,1000000+33333*i)
        t['chest']=4000000+dt
        return dict(seq=dict.fromkeys(ROLES,100+i),camera_device_us=t)
    def test_hidden_gap_and_reset(self):
        for delta in [50000,66746,200374,0,-1]:
            x=FrameContinuity()
            x.update(self.sample(0,0))
            with self.assertRaisesRegex(ValueError,"chest"):x.update(self.sample(1,delta))
    def test_diagnostics_preserve_error(self):
        x=FrameContinuity()
        for i in range(300):
            x.update(self.sample(i,33333*i+(33333 if i>12 else 0)),enforce=False)
        self.assertEqual(x.intervals,299)
        self.assertEqual(x.discontinuities['chest'],1)
        self.assertEqual(x.maximum['chest'],66666)
        l=limits(config())
        with self.assertRaises(ValueError):check_live_timing(dict(l['live_report'],**x.summary()),l)
    def test_missing_clock(self):
        with self.assertRaises(ValueError):FrameContinuity().update({})
        l=limits(config())
        for name in FrameContinuity().summary():
            t=l['live_report'].copy()
            del t[name]
            with self.assertRaises(ValueError):check_live_timing(t,l)
    def test_full_sequence(self):
        x=FrameContinuity()
        for i in range(300):x.update(self.sample(i,33334*i))
        l=limits(config())
        check_live_timing(dict(l['live_report'],**x.summary()),l)
