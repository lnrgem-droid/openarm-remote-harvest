import json
from pathlib import Path
import unittest
from rc_chassis_control.rc_calibrate import Frame
from rc_chassis_control.rc_normalize import build_maps
try:
    from rc_chassis_control.control import Controller
except ImportError:
    Controller=None
class ControlTests(unittest.TestCase):
    def setUp(self):
        self.assertIsNotNone(Controller,'need Controller')
        doc=json.loads((Path(__file__).parents[1]/'config/calibration.json').read_text())
        maps,_=build_maps(doc,20,20,20,80)
        self.c=Controller(maps,throttle_channel=3,steering_channel=4)
        self.now=0.
    def frame(self,throttle=1000,steering=1023,mode=1000,speed=200,flags=0,swb=200):
        values=[1000]*18
        for ch,value in [(3,throttle),(4,steering),(5,mode),(8,speed),(9,swb)]:
            values[ch-1]=value
        return Frame(tuple(values),flags,self.now)
    def step(self,n=1,stopped=True,**kw):
        for _ in range(n):
            self.now+=.02
            result=self.c.update(self.frame(**kw),self.now,.02,stopped=stopped)
        return result
    def arm(self,**kw):
        self.step(40,**kw)
    def test_startup_requires_center(self):
        cmd=self.step(100,throttle=1800)
        self.assertEqual(cmd.vx,0)
        self.assertFalse(self.c.armed)
        self.arm()
        self.assertTrue(self.c.armed)
    def test_four_wheel_drive_and_sign(self):
        self.arm()
        cmd=self.step(100,throttle=1800,steering=220)
        self.assertEqual(cmd.gear,6)
        self.assertAlmostEqual(cmd.vx,.1)
        self.assertAlmostEqual(cmd.wz,10)
        self.assertEqual(cmd.vy,0)
    def test_lateral_vector_speed_is_limited(self):
        self.arm(mode=1800)
        cmd=self.step(100,mode=1800,throttle=1800,steering=220)
        self.assertEqual(cmd.gear,8)
        self.assertGreater(cmd.vy,0)
        self.assertEqual(cmd.wz,0)
        self.assertLessEqual((cmd.vx**2+cmd.vy**2)**.5,.100001)
    def test_loss_and_error_stop_immediately_and_require_rearming(self):
        self.arm()
        self.step(100,throttle=1800)
        self.assertEqual(self.step(throttle=1800,flags=4).vx,0)
        self.assertFalse(self.c.armed)
        self.assertEqual(self.step(20,throttle=1800).vx,0)
        self.arm()
        self.assertTrue(self.c.armed)
        self.assertEqual(self.step(throttle=1800,flags=8).vx,0)
    def test_stale_frame_stops(self):
        self.arm()
        self.step(100,throttle=1800)
        frame=self.frame(throttle=1800)
        cmd=self.c.update(frame,self.now+1,.02)
        self.assertEqual(cmd.vx,0)
        self.assertFalse(self.c.armed)
    def test_mode_change_waits_for_actual_stop(self):
        self.arm()
        self.step(100,throttle=1800)
        cmd=self.step(100,mode=1800,stopped=False)
        self.assertEqual(cmd.gear,6)
        self.assertEqual(cmd.vx,0)
        cmd=self.step(30,mode=1800)
        self.assertEqual(cmd.gear,8)
    def test_park_request_does_not_park_while_moving(self):
        self.arm()
        self.step(100,throttle=1800)
        cmd=self.step(100,mode=200,stopped=False)
        self.assertEqual(cmd.gear,6)
        cmd=self.step(30,mode=200)
        self.assertEqual(cmd.gear,1)
        self.assertEqual(cmd.vx,0)
    def test_swg_speed_profiles_and_acceleration(self):
        self.arm()
        before=self.c.command.vx
        cmd=self.step(throttle=1800,speed=1800)
        self.assertLessEqual(cmd.vx-before,.2*.02+.000001)
        cmd=self.step(150,throttle=1800,speed=1800)
        self.assertAlmostEqual(cmd.vx,.3)
    def test_swb_is_ignored(self):
        self.arm()
        a=self.step(100,throttle=1800,swb=200)
        b=self.step(100,throttle=1800,swb=1800)
        self.assertEqual(a,b)
    def test_invalid_switch_or_feedback_permission_stops(self):
        self.arm()
        self.step(100,throttle=1800)
        self.assertEqual(self.step(throttle=1800,mode=600).vx,0)
        self.arm()
        cmd=self.c.update(self.frame(throttle=1800),self.now,.02,permit=False)
        self.assertEqual(cmd.vx,0)
        self.assertFalse(self.c.armed)
if __name__=='__main__':
    unittest.main()

