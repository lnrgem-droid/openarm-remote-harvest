"""Synthetic and fault-injection cases. No robot or network."""
import unittest
from unittest.mock import patch
import numpy as np
import site_config as sc
import test_joint_v6 as fix
from autoread import probe

class Config(unittest.TestCase):
    def setUp(self):
        self.d=fix.config()
        self.l=fix.limits(self.d)
        self.g=self.l['commissioning']['gripper_empty']
    def valid(self):
        self.l['commissioning']['settings_sha256']=sc.binding(self.l,self.d)
        return sc.SiteParameters(self.d).limits(fix.REV,'empty')
    def test_missing_challenge(self):
        for k in list(self.g):
            v=self.g.pop(k)
            with self.assertRaises(ValueError):self.valid()
            self.g[k]=v
    def test_signed_uncertainty(self):
        for k,value in [('uncertainty_nm',0.),('uncertainty_nm',True),('empty_min_nm',.101),
                        ('empty_max_nm',float('nan')),('lower_challenge_max_nm',-.119),
                        ('upper_challenge_min_nm',.119),('empty_max_nm',.998)]:
            x=self.g[k][1];self.g[k][1]=value
            with self.assertRaises(ValueError):self.valid()
            self.g[k][1]=x
    def test_independent_cap(self):
        self.l['effort_abs_max'][7]=.105
        with self.assertRaises(ValueError):self.valid()
    def test_different_scene_trace(self):
        for k in ['condition_sha256','trace_sha256']:
            self.g[k]=sc.canonical_hash('other scene')
            with self.assertRaises(ValueError):self.valid()
            self.g[k]=fix.H
    def test_separate_sides_and_falling_torque(self):
        # Invented units for the fixture, unrelated to site measurements.
        self.g.update(empty_min_nm=[.41,-.7],empty_max_nm=[.47,-.62],
            lower_challenge_max_nm=[.32,-.77],upper_challenge_min_nm=[.53,-.51])
        l=self.valid()
        e=np.zeros(16);e[[7,15]]=[.44,-.64]
        self.assertIsNone(sc.effort_violation(e,l))
        for j,x in [(7,.39),(7,.49),(7,0.),(15,-.6),(15,-.75),(15,.67),(4,1.2),(7,np.nan)]:
            y=e.copy();y[j]=x
            self.assertTrue(sc.effort_violation(y,l))
    def test_whole_tail_and_last_packet(self):
        rows=fix.hist()
        for k in (0,29,-1):
            rows[k][4][15]=-.111
            with self.assertRaisesRegex(ValueError,'右'):sc.rest_window(rows,self.l,rows[-1][1])
            rows[k][4][15]=0.
    def test_missing_grip_velocity(self):
        rows=fix.hist();rows[2][3][15]=0.
        with self.assertRaises(ValueError):sc.rest_window(rows,self.l,rows[-1][1])
    def test_j1_bound_preserves_abs_peak(self):
        rows=fix.hist();rows[4][3][8]=-3*fix.V[8]
        self.l['j1_calibration']=dict(approved=True,independent_trace_sha256=fix.H,
            stationary_verified=True,slow_motion_rejected=True,condition_sha256=fix.H,max_fraction=.05,max_interval_ms=15.)
        l=self.valid()
        r=sc.rest_window(rows,l,rows[-1][1])
        self.assertEqual(r['right_j1_isolated_count'],1)
        self.assertAlmostEqual(r['peak_speed_rad_s'],135/4095)
        for j in [2,6,7,8,15]:
            prev=rows[12][3][j]
            rows[12][3][j]=3*prev
            with self.assertRaises(ValueError):sc.rest_window(rows,l,rows[-1][1])
            rows[12][3][j]=prev
        self.l['j1_calibration']['max_fraction']=.5
        with self.assertRaises(ValueError):self.valid()
    def test_j1_blank_proof(self):
        self.l['j1_calibration']={}
        with self.assertRaises(ValueError):self.valid()
    def test_observer_fails_closed(self):
        d=dict(state='RUNNING',fault_bits=0,aligned=True,modes=['FOLLOW','FOLLOW'],
          feedback_fresh_for_control=True,home=dict(busy=False),right_return_phase='idle',
          recording=None,leader_session_id=12,watchdog_session_id=22)
        self.assertTrue(probe.rest_capture_ready(d,d))
        for k,v in [('state','FAULT'),('fault_bits',145),('watchdog_session_id',23),
            ('recording',{}),('feedback_fresh_for_control',False),('modes',['FOLLOW','HOLD'])]:
            self.assertFalse(probe.rest_capture_ready(dict(d,**{k:v}),d))
    def test_no_subscription_in_fault(self):
        with patch.object(probe.os,'nice'),patch.object(probe,'controller_snapshot',return_value=dict(state='FAULT',fault_bits=145)):
            with self.assertRaisesRegex(ValueError,'未启动'):probe.main()

if __name__=='__main__':unittest.main()
