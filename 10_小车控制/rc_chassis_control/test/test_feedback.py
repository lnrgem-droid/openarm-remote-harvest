import time
import unittest
from types import SimpleNamespace
from yhs_can_interfaces.msg import ChassisInfoFb
from rc_chassis_control.node import RcChassisControl
class FeedbackTests(unittest.TestCase):
    def setUp(self):
        fb=ChassisInfoFb()
        fb.ctrl_fb.ctrl_fb_gear=6
        for kind in ('drive','steering'):
            for wheel in ('lf','lr','rf','rr'):
                setattr(fb.motor_fb,'motor_cmd_'+kind+'_enable_'+wheel,True)
        self.s=SimpleNamespace(feedback=fb,feedback_time=1.,
            p={'feedback_timeout':.5,'stopped_linear_threshold':.02,'stopped_angular_threshold':2.})
    def check(self,now=1.):
        return RcChassisControl.feedback_condition(self.s,now)
    def test_healthy_and_moving_feedback(self):
        self.assertEqual(self.check(),(True,True,6,'OK'))
        self.s.feedback.ctrl_fb.ctrl_fb_x_linear=.1
        self.assertEqual(self.check(),(True,False,6,'OK'))
    def test_stale_feedback_is_blocked(self):
        self.assertEqual(self.check(2.)[-1],'WAIT_FEEDBACK')
        self.assertFalse(self.check(2.)[0])
    def test_hardware_remote_and_estop_are_blocked(self):
        for name in ('io_fb_joypad_ctrl','io_fb_estop','io_fb_charge_state'):
            setattr(self.s.feedback.io_fb,name,True)
            self.assertEqual(self.check()[-1],'CHASSIS_BLOCKED')
            setattr(self.s.feedback.io_fb,name,False)
    def test_motor_disabled_or_fault_is_blocked(self):
        self.s.feedback.motor_fb.motor_cmd_drive_enable_lf=False
        self.assertEqual(self.check()[-1],'MOTOR_DISABLED')
        self.s.feedback.motor_fb.motor_cmd_drive_enable_lf=True
        self.s.feedback.error_fb.error_fb_level=1
        self.assertEqual(self.check()[-1],'CHASSIS_ERROR')
