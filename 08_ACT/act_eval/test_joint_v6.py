"""All data except the pinned pose is synthetic. No files are installed or signed."""
from pathlib import Path
from types import SimpleNamespace as NS
from unittest.mock import Mock,patch
import copy,json,unittest,time
import numpy as np
import geometry as gm
import site_config as sc
from test_empty_jog import JogAuthority
from bench_ros import follower_jog as fj
from policy_motion import PolicyMotion

ROOT=Path(__file__).parent
REV=sc.RIGHT_PULL_REVISION
H=sc.canonical_hash("SYNTHETIC ONLY")
Q=np.r_[sc.LEFT95_STATE,sc.PULL95_STATE]
V=np.array([45,45,20,20,50,50,50,50]*2)/4095
NAMES=[f'openarm_{s}_{j}' for s in ('left','right') for j in
       [*(f'joint{k}' for k in range(1,8)),'finger_joint1']]
def config():
    chains=json.loads((ROOT/'cell95.json').read_bytes())['chains']
    scene=dict(**chains,frame="openarm_body_link0",obstacle_spheres=[dict(xyz_m=[2,1,2],radius_m=.1)])
    metrics={k:dict(max=5.,p95=4.) for k in ("state_age_ms","camera_joint_gap_ms","predict_ms","jitter_ms","output_age_ms")}
    live=dict(source='live',frames=300,requested=300,boot_id=sc._current_boot(),revision=REV,
              policy_inputs_passed=True,metrics=metrics,graph_sha256=sc.RIGHT_PULL_GRAPH,golden_max_error=.0001,
              camera_device_intervals=299,sample_span_ns=9_966_666_666,
              camera_span_us=dict(left_wrist=9966666,right_wrist=9966666,chest=9966666),
              camera_device_max_gap_us=dict(left_wrist=33374,right_wrist=33374,chest=33374),
              camera_device_discontinuities=dict(left_wrist=0,right_wrist=0,chest=0),
              continuous_v6=True,rejected_input_samples=0,provider="fixture",input_route="camera_dispatch_joint_bridge",
              camera_sequence_gaps=dict(left_wrist=0,right_wrist=0,chest=0))
    cell=dict(condition_sha256=H,scene_sha256=sc.canonical_hash(scene),approved=True,
              frame=scene['frame'],whole_box_and_stopping_verified=True,obstacle_count=1,
              low=(Q-.001).tolist(),high=(Q+.001).tolist(),
              pairs={k:dict(interface=mount,mechanical_review=mount,source_sha256=H,minimum_m=.001,relative_stop_m=.0001,
                        uncertainty_m=.0001,extra_m=.0001) for k,mount in gm.coverage_keys()})
    c=dict(drive_epoch=[11,12],condition_sha256=H,scene_sha256=cell['scene_sha256'],approved=True,version=sc.EMPTY_GUARD,
           episode_sha256=sc.PULL95_SHA256,cell_sha256=sc.canonical_hash(cell),stop_kp_scale=.5,
           proofs={k:H for k in sc.PROOFS},drive_torque_abs_nm=[1.]*14,
           switch_feedforward_nm=[.05]*14,grip_rest_span=[.0001]*2)
    l=dict.fromkeys(sc.SCALARS,.01)
    l.update(rest_rad_s=.01485,rest_rad=.0002,grip_fraction=.01,handover_rad=.02,handover_grip_fraction=.01,step_rad=.01,
             speed_rad_s=.08,total_rad=.1,tool_m=.02,heartbeat_s=.08,feedback_age_s=.03,
             duration_s=1.,grip_step=.02,grip_speed_s=.1,grip_seam=.03,grip_tracking=.1,
             tcp_min_m=[0,-.3,.35],tcp_max_m=[.2,-.1,.6],tracking_rad=[.1]*7,
             prediction_jump_rad=[.01]*7,effort_abs_max=[1.]*16,live_report=live,
             evidence={k:({"approved":True} if k in sc.JOINT_POLICY else "SIM") for k in sc.POLICY_EVIDENCE},
             stop_distance_m=.0001,clearance_margin_m=.0001,geometry_cell=cell)
    # Synthetic measured ranges for v6.2. Never written to a review document.
    c['gripper_empty']=dict(condition_sha256=H,trace_sha256=H,empty_min_nm=[-.1]*2,
        empty_max_nm=[.1]*2,uncertainty_nm=[.01]*2,lower_challenge_max_nm=[-.2]*2,
        upper_challenge_min_nm=[.2]*2)
    l['commissioning']=c
    d=dict(witnesses=['SIM_A','SIM_B'],valid_until_unix_s=time.time()+60,
                evidence={k:({"approved":True} if k in sc.JOINT_GLOBAL else "SIM") for k in sc.EVIDENCE},
                empty_trial_report=dict(revision=REV,record_id='SIM',approved=True),
                models={REV:dict(policy=dict(empty=l))},scene=scene)
    c['settings_sha256']=sc.binding(l,d)
    return d
def limits(d):return d['models'][REV]['policy']['empty']
def raw(q):
    a=q.copy()
    a[[7,15]]*=-1.0472
    return a.tolist()
def trace(axes,source=0,scale=.5,actual=None):
    a=np.array(axes)
    measured=a[7] if actual is None else actual
    return ','.join(map(str,[source,int(source>0),1,scale,measured,V[7],a[7]/-1.0472,
                               *(n for x in a[:7] for n in (x,.01,.01,.03))]))
def hist():
    tr=sc.drive_trace(['act-v6']+['0']*6+[trace(raw(Q)[:8]),trace(raw(Q)[8:])])
    return [((t,t),t,Q.copy(),V.copy(),np.zeros(16),tr) for t in range(1_000_000_000,1_500_000_001,10_000_000)]

class Rules(unittest.TestCase):
    def setUp(self):
        self.d=config()
        self.l=limits(self.d)
    def test_pinned_release(self):
        m=json.loads((ROOT/'tests95/model.json').read_bytes())
        for k in ['state_min','state_max','action_min','action_max','start_state_min','start_state_max','start_state_median']:
            self.assertEqual(list(getattr(sc,k.upper())),m[k])
    def test_grip_beyond_training_inside_draft(self):
        x=Q[8:].copy();x[7]=.2115001
        sc.check_pull95(x,dict(pose_rad=.023,grip_fraction=.04),'fixture')
        with self.assertRaises(ValueError):sc.model_start(x,'fixture')
    def test_median(self):
        a=np.array(sc.START_STATE_MEDIAN[8:])
        a[0]+=.050001
        with self.assertRaises(ValueError):sc.model_start(a,'fixture')
        sc.model_start(Q[8:],'fixture')
    def test_full_signature(self):
        pair=json.loads((ROOT/'tests95/episode_0095.json').read_bytes())['collection_motion_at_start']
        sc.require_pair(pair['saved_left'],pair['saved'])
        for side in ('saved','saved_left'):
            for k in ('target','actual','leader'):
                tmp=copy.deepcopy(pair)
                tmp[side][k][3]+=.000001
                with self.assertRaises(ValueError):sc.require_pair(tmp['saved_left'],tmp['saved'])
    def test_timing_rejects_gaps_old_boot_and_stall(self):
        t=self.l['live_report']
        for key,v in [('boot_id','other'),('continuous_v6',False),('rejected_input_samples',1),('frames',299),('graph_sha256',H)]:
            with patch.dict(t,{key:v}),self.assertRaises(ValueError):sc.SiteParameters(self.d).limits(REV,'empty')
        with patch.dict(t['camera_sequence_gaps'],{'chest':1}),self.assertRaises(ValueError):
            sc.check_live_timing(t,self.l)
        t['metrics']['predict_ms']['max']=100
        with self.assertRaises(ValueError):sc.check_live_timing(t,self.l)
    def test_settings_tamper(self):
        self.l['effort_abs_max'][7]+=1
        with self.assertRaisesRegex(ValueError,"更换"):sc.SiteParameters(self.d).limits(REV,'empty')
    def test_tracking_cap(self):
        self.l['tracking_rad'][3]=.1800001
        with self.assertRaisesRegex(ValueError,'0.18'):sc.SiteParameters(self.d).limits(REV,'empty')
    def test_coverage(self):
        c=self.l['geometry_cell']
        self.assertEqual(len(c['pairs']),465)
        for k in ['left_camera|right_cable','left_link5|left_link7','body|right_hand','right_four_bar|all_external']:
            row=c['pairs'].pop(k)
            with self.assertRaises(ValueError):gm.cell_clearance(c,self.l,{})
            c['pairs'][k]=row
        k='left_link5|left_link7'
        with self.assertRaises(ValueError):gm.cell_clearance(c,self.l,{k:.0002})
        c['pairs'][k].update(interface=True,mechanical_review=True)
        with self.assertRaises(ValueError):gm.cell_clearance(c,self.l,{})
    def test_no_coarse_only_or_outside_certificate(self):
        r=sc.SiteParameters(self.d)
        with self.assertRaisesRegex(ValueError,"球形"):r.scene.sweep(Q,Q[8:15],self.l)
        l=r.limits(REV,'empty')
        p=r.scene.sweep(Q,Q[8:15],l)
        self.assertLess(p['min_clearance_m'],0)
        self.assertGreater(p['certified_residual_m'],0)
        with self.assertRaisesRegex(ValueError,"域"):r.scene.sweep(Q,Q[8:15]+.002,l)
    def test_rest_tail_exact_boundary(self):
        rows=hist()
        self.assertEqual(sc.rest_window(rows,self.l,rows[-1][1])['window_ms'],500)
        with self.assertRaises(ValueError):sc.rest_window(rows[1:],self.l,rows[-1][1])
    def test_stale_overload_conflict_and_invalid(self):
        for i,j,x in [(3,8,-3*V[8]),(3,7,0),(4,7,1.00001),(2,0,float('nan')),(3,15,float('inf'))]:
            rows=hist();rows[3][i][j]=x
            with self.assertRaises(ValueError):sc.rest_window(rows,self.l,rows[-1][1])
        for i in (0,1):
            rows=hist()
            t=list(rows[3][0]);t[i]=rows[2][0][i]
            rows[3]=(tuple(t),*rows[3][1:])
            rows[3][4][i*8]=.1
            with self.assertRaises(ValueError):sc.rest_window(rows,self.l,rows[-1][1])
        with self.assertRaises(ValueError):sc.rest_window(hist(),self.l,1_531_000_000)
    def test_drift_and_spread(self):
        rows=hist()
        for j,r in enumerate(rows):r[2][8]+=j*1e-6
        with self.assertRaisesRegex(ValueError,"漂移"):sc.rest_window(rows,self.l,rows[-1][1])
        rows=hist()
        rows[3][2][0]+=.00015
        rows[5][2][0]-=.00015
        with self.assertRaisesRegex(ValueError,"极差"):sc.rest_window(rows,self.l,rows[-1][1])
    def test_j1_requires_independent_bound_and_no_runs(self):
        rows=hist()
        rows[2][3][8]=-3*V[8]
        def check():return sc.rest_window(rows,self.l,rows[-1][1])
        with self.assertRaises(ValueError):check()
        self.l['j1_calibration']=dict(approved=True,independent_trace_sha256=H,
            stationary_verified=True,slow_motion_rejected=True,condition_sha256=H,max_fraction=.05,max_interval_ms=12)
        self.assertGreater(check()['peak_speed_rad_s'],.03)
        for i in (1,3,50):
            rows[i][3][8]=-3*V[8]
            with self.assertRaises(ValueError):check()
            rows[i][3][8]=V[8]
        rows[2][3][8]=3*V[8]
        with self.assertRaises(ValueError):check()
    def test_preview_bridge_velocity_is_m_per_s(self):
        import interlock
        def packets(factor):
            for i in range(29):
                t=1_000_000_000+i*20_000_000
                x=V[:8].copy();x[7]*=factor*.044/-1.0472
                a=dict(joint_stamp_ns=[t]*8,position=[0]*8,velocity=x.tolist())
                yield t,dict(left_arm=a,right_arm=a)
        self.assertGreaterEqual(interlock.stationary_window(packets(1),
            preview_velocity_lsb=interlock._PREVIEW_VELOCITY_LSB)['window_ms'],500)
        with self.assertRaises(ValueError):
            interlock.stationary_window(packets(3),preview_velocity_lsb=interlock._PREVIEW_VELOCITY_LSB)
        with self.assertRaises(ValueError):interlock.stationary_window(packets(1))
    def test_mixed_units(self):
        a=np.zeros(16);a[15]=.011
        self.assertTrue(sc.mixed_exceeds(a,dict(self.l,_v6=True),'handover_rad'))
        a[15]=0;a[11]=.011
        self.assertFalse(sc.mixed_exceeds(a,dict(self.l,_v6=True),'handover_rad'))
    def test_release_not_free(self):
        b=.0037
        old=Q.copy();old[11]+=.006
        with self.assertRaises(ValueError):JogAuthority.transfer_gap(Q,old,self.l,b)
        self.l['static_release']=r=dict(gap_min=[-.01]*16,gap_max=[.01]*16,release_bound=[.0002]*16,
            episode_sha256=sc.PULL95_SHA256,trace_sha256=H,condition_sha256=H,approved=True)
        self.assertAlmostEqual(JogAuthority.transfer_gap(Q,old,self.l,b),b-.0014)
        r['release_bound'][12]=.003
        with self.assertRaises(ValueError):JogAuthority.transfer_gap(Q,old,self.l,b)
        r['release_bound'][12]=0
        with self.assertRaises(ValueError):JogAuthority.transfer_gap(Q,old,self.l,b)

class Writer6(unittest.TestCase):
    def setUp(self):
        self.now=2_000_000_000
        clock=patch.object(fj.time,'monotonic_ns',side_effect=lambda:self.now)
        clock.start();self.addCleanup(clock.stop)
        self.w=w=JogAuthority(-1.0472)
        w.record=sc.SiteParameters(config())
        w.record.digest='synthetic'
        pair=json.loads((ROOT/'tests95/episode_0095.json').read_bytes())['collection_motion_at_start']
        self.n=n=Mock()
        n.collection.saved=pair['saved'];n.collection.saved_left=pair['saved_left']
        n.positions=raw(Q)
        n.applied_axes=raw(Q)
        n.applied_axes[11]+=.00005
        n.velocities=V.tolist();n.efforts=[0.]*16
        n.latest_action.axes=raw(Q);n.enable_left=True;n.stop_intent=None
        n.safety=dict(state='RUNNING',fault_bits=0,leader_session_id=1,watchdog_session_id=2)
        n.latest_action.session_id=n.applied_session=1
        n.collection.standard_home.busy=n.collection.calibration.active=False
        n.collection.status.return_value=dict(left_mode='FOLLOW',right_mode='FOLLOW',return_phase='idle',
            recording=False,transitioning_arms=[],right_servo_release_required=False,right_servo_release_pending=False,
            left_align_active=False,right_master_align_active=False,left_master_align_active=False,
            left_master_align_detail=dict(servo_released=True),right_master_align_detail=dict(servo_released=True))
        self.r=dict(config='synthetic',revision=REV,phase='empty',empty_guard=sc.EMPTY_GUARD,
                    start=Q.tolist(),goal=(Q[8:15]+.008).tolist(),lease='1'*32)
        for _ in range(53):self.frame()
    def frame(self,mode=(0,0),src=0,delta=10,alter=None):
        self.now+=delta*1_000_000
        n=self.n;n.safety_rx_ns=n.last_action_rx_ns=self.now
        q=Q.copy();q[[7,15]]*=.044
        v=V.copy();v[[7,15]]*=.044/-1.0472
        blocks=[trace(n.applied_axes[k:k+8],src,actual=n.positions[k+7]) for k in (0,8)]
        if alter:alter(blocks)
        tag='/'.join(map(str,['act-v6',self.now,self.now,*mode,11,12,*blocks]))
        msg=NS(header=NS(frame_id=tag),position=q.tolist(),name=NAMES,velocity=v.tolist(),effort=n.efforts)
        self.w.observed(n,msg)
    def op(self,cmd,**kv):
        t=self.now+70_000_000
        return self.w.request(self.n,'act_'+cmd,dict(**self.r,expires_ns=t,permit_ns=t,sensor_ns=t,sent_ns=self.now,**kv),self.now)
    def claim(self):
        self.assertGreaterEqual(self.op('stationary')['window_ms'],500)
        self.r['nonce']=self.op('policy_prepare')['nonce']
        self.frame()
        self.op('policy_claim')
        a,tag=self.w.arbitrate(self.n,[],self.now)
        self.assertEqual(a,self.n.applied_axes)
        self.assertTrue(tag.endswith('/c6'))
    def step(self,i):return self.op('policy_step',seq=i,q=(Q[8:]+.008).tolist())
    def test_grant_confirm_move_stop(self):
        self.claim()
        self.frame((5,5),self.w.command_ns,30)
        x=self.step(1)
        self.assertEqual(x['cumulative_command_rad'],0.)
        self.frame((5,5),self.w.command_ns,30)
        y=self.step(2)
        self.assertGreater(y['cumulative_command_rad'],0.)
        self.assertLessEqual(y['cumulative_command_rad']+y['reserved_rad'],self.w.budget)
        self.op('stop')
        self.assertEqual(self.w.owner,'hold')
        self.assertEqual(self.w.stop_pose[11],self.n.positions[11])
    def test_historical_targets_conditional_only(self):
        # Actual and old target numbers are from the archive. Every sensor,
        # clearance, force and release bound is synthetic in this test.
        e=json.loads((ROOT/'tests95/episode_0095.json').read_bytes())['collection_motion_at_start']
        self.n.applied_axes=e['saved_left']['target']+e['saved']['target']
        old=np.array(self.n.applied_axes);old[[7,15]]/=-1.0472
        doc=config();l=limits(doc)
        l.update(pose_rad=.023270008,handover_rad=.034332799,grip_fraction=.040799524,
                 handover_grip_fraction=.040799524,tool_m=.08)
        cell=l['geometry_cell']
        cell.update(low=(np.minimum(Q,old)-.001).tolist(),high=(np.maximum(Q,old)+.001).tolist())
        c=l['commissioning']
        c['cell_sha256']=sc.canonical_hash(cell)
        def load():
            c['settings_sha256']=sc.binding(l,doc)
            self.w.record=sc.SiteParameters(doc);self.w.record.digest='synthetic'
        load()
        self.frame()
        with self.assertRaisesRegex(ValueError,'预算'):self.op('policy_prepare')
        l['static_release']=dict(gap_min=(old-Q-.00005).tolist(),gap_max=(old-Q+.00005).tolist(),
            release_bound=[.0001]*16,episode_sha256=sc.PULL95_SHA256,
            trace_sha256=H,condition_sha256=H,approved=True)
        load()
        with self.assertRaisesRegex(ValueError,'插值'):self.op('policy_prepare')
        for _ in range(52):self.frame()
        self.claim()
        self.assertAlmostEqual(self.w.reserved,.0007)
        self.frame((5,5),self.w.command_ns,30)
        res=self.step(1)
        self.assertAlmostEqual(res['cumulative_command_rad'],0.)
        np.testing.assert_allclose(res['issued'],old[8:])
    def test_fault_invalidates_window(self):
        self.n.safety.update(state='FAULT',fault_bits=145)
        with self.assertRaises(ValueError):self.op('stationary')
        self.frame()
        self.assertFalse(self.w.driver_ok)
        self.assertFalse(self.w.history)
        self.n.safety.update(state='RUNNING',fault_bits=0)
        for _ in range(50):self.frame()
        with self.assertRaises(ValueError):self.op('stationary')
        self.frame()
        self.assertEqual(self.op('stationary')['window_ms'],500)
    def test_changed_watchdog_cannot_reuse_window(self):
        self.n.safety['watchdog_session_id']+=1
        with self.assertRaises(ValueError):self.op('stationary')
        self.frame()
        self.assertEqual(len(self.w.history),1)
        with self.assertRaises(ValueError):self.op('stationary')
    def test_signed_gripper_early_stop(self):
        self.claim()
        self.n.efforts[7]=-.12  # Within absolute 1 Nm cap, outside synthetic signed envelope
        self.frame((5,5),self.w.command_ns)
        self.assertEqual(self.w.owner,'hold')
        self.assertTrue(self.w.contact_hold)
    def test_legacy_ack(self):
        self.claim()
        self.frame((5,5),0,30)
        with self.assertRaises(ValueError):self.step(1)
    def test_partial_ack(self):
        self.claim()
        self.frame((5,0),self.w.command_ns,30)
        with self.assertRaises(ValueError):self.step(1)
        self.assertEqual(self.w.owner,'hold')
    def test_modified_feedforward(self):
        self.claim()
        def perturb(t):
            x=t[0].split(',');x[8]='.2';t[0]=','.join(x)
        self.frame((5,5),self.w.command_ns,20,perturb)
        self.assertEqual(self.w.owner,'hold')
    def test_corrupt_gripper(self):
        self.claim()
        def perturb(t):
            x=t[1].split(',');x[5]='0';t[1]=','.join(x)
        self.frame((5,5),self.w.command_ns,20,perturb)
        self.assertEqual(self.w.owner,'hold')
    def test_one_frame_effort(self):
        self.claim()
        self.n.efforts[7]=1.1
        self.frame((5,5),self.w.command_ns)
        self.assertEqual(self.w.owner,'hold')
    def test_signed_epochs(self):
        self.w.driver_epoch=(11,13)
        with self.assertRaises(ValueError):self.op("stationary")
        with self.assertRaises(ValueError):self.op("policy_prepare")
    def test_missing_heartbeat(self):
        self.claim()
        self.assertEqual(self.w.arbitrate(self.n,[],self.now+100_000_000)[1],'act-hold')
