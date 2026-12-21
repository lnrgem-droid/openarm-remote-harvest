import copy,json,unittest
from pathlib import Path
from rc_chassis_control.control import Controller
from rc_chassis_control.rc_calibrate import Frame
from rc_chassis_control.rc_normalize import build_maps

class AxisMappingTests(unittest.TestCase):
 def setUp(self):
  self.doc=json.loads((Path(__file__).parents[1]/'config/calibration.json').read_text())
  for ch,rest,pos,neg in [(2,989,200,1782),(1,997,200,1800)]:
   self.doc['channels'][str(ch)]={'ready':True,'samples':{k:{'median':v} for k,v in [('rest',rest),('positive',pos),('negative',neg)]}}
  self.maps,_=build_maps(self.doc,20,20,20,80)
  self.c=Controller(self.maps)
  self.now=0.
 def step(self,n=1,throttle=989,steering=997,old_throttle=1190,**kw):
  for _ in range(n):
   self.now+=.02
   v=[1000]*18
   v[0],v[1],v[2],v[3],v[4],v[7]=steering,throttle,old_throttle,1023,1000,200
   cmd=self.c.update(Frame(tuple(v),0,self.now),self.now,.02,**kw)
  return cmd
 def test_new_axes_centered_arm_even_when_old_throttle_is_not(self):
  self.step(60)
  self.assertTrue(self.c.armed)
 def test_new_throttle_and_steering_signs(self):
  self.step(60)
  cmd=self.step(150,throttle=200,steering=200)
  self.assertAlmostEqual(cmd.vx,.1)
  self.assertAlmostEqual(cmd.wz,10.)
  cmd=self.step(150,throttle=1782,steering=1800)
  self.assertAlmostEqual(cmd.vx,-.1)
  self.assertAlmostEqual(cmd.wz,-10.)
 def test_offcenter_new_throttle_cannot_arm(self):
  cmd=self.step(60,throttle=1200,old_throttle=1000)
  self.assertFalse(self.c.armed)
  self.assertEqual(cmd.vx,0.)
 def test_missing_new_axis_calibration_fails_closed(self):
  maps=copy.deepcopy(self.maps)
  del maps[1]
  with self.assertRaises(ValueError):
   Controller(maps)
 def test_role_deadzones_follow_selected_channels(self):
  maps,_=build_maps(self.doc,20,40,10,80,throttle_channel=2,steering_channel=1)
  self.assertEqual(maps[2].evaluate(1019)[0],0.)
  self.assertNotEqual(maps[1].evaluate(1027)[0],0.)
 def test_wait_diagnostics_show_which_axis_is_offcenter(self):
  self.step(60,throttle=1200)
  self.assertFalse(self.c.neutral_conditions['throttle_centered'])
  self.assertTrue(self.c.neutral_conditions['steering_centered'])
  self.assertEqual(self.c.inputs['throttle_raw'],1200)
 def test_wrong_feedback_gear_still_blocks_arming(self):
  self.step(60,feedback_gear=8)
  self.assertFalse(self.c.armed)
  self.assertFalse(self.c.neutral_conditions['gear_matches'])
