"""No transport. Synthetic permissions, capture and timing failures."""
import hashlib,json,tempfile,time,unittest
from pathlib import Path
from unittest.mock import patch,Mock
from types import SimpleNamespace as NS
import numpy as np
from test_joint_v6 import sc,gm,Q,REV,H,config,limits,raw
from policy_trial import Trial,mjpeg_video
from policy_stream import Timeline
from registry import ROLES
class Pipeline(unittest.TestCase):
    def test_continuous_shadow(self):
        class Source:
            count=0
            def __enter__(self):return self
            def __exit__(self,*args):pass
            def sample(self,*,policy):
                time.sleep(.032)
                self.count+=1
                t=time.time_ns()
                return dict(state=Q.tolist(),state_ns=[t]*16,camera_ns=dict.fromkeys(ROLES,t),
                    seq=dict.fromkeys(ROLES,self.count),camera_device_us=dict.fromkeys(ROLES,self.count*33333),human=Q.tolist(),action_ns=[t]*2,
                    images={r:np.zeros((480,640,3),np.uint8) for r in ROLES})
        with tempfile.TemporaryDirectory() as tmp,patch('policy_trial.Live',Source):
            model=NS(name="mock",release=NS(id=REV),predict=lambda *args:(np.tile(Q,(100,1)),1.))
            trial=Trial(model,"shadow",1,"sim",Path(tmp))
            result=trial.run(lambda *args,**kwargs:None)
            self.assertEqual(result['status'],'completed',result)
            self.assertEqual(result['issued_steps'],0)
            self.assertEqual(trial.replan,1)
            self.assertEqual(result['frames'],result['video_count'])
            for row in (trial.path/'ticks.jsonl').read_text().splitlines():
                t=json.loads(row)
                self.assertIsNone(t['issued'])
                self.assertLess(t['plan_image_age_ms'],100)
    def test_video_stall(self):
        p=Mock()
        p.stdin.fileno.return_value=3
        p.wait.return_value=0
        with patch('policy_trial.subprocess.Popen',return_value=p),patch('policy_trial.os.set_blocking'),patch('policy_trial.select.select',return_value=([],[],[])):
            with self.assertRaisesRegex(RuntimeError,'超时'),mjpeg_video(Path("sim.avi")) as send:
                send(np.zeros((20,20,3),np.uint8))
    def test_latest_block_only(self):
        tl=Timeline()
        tl.replace(100,np.zeros((100,16)),100)
        tl.replace(33333444,np.ones((100,16)),33333444)
        np.testing.assert_equal(tl.target(33333444,blend=False)[1],np.ones(8))
    def test_capture_gap(self):
        s=Mock()
        s.__enter__=lambda obj:obj
        s.__exit__=lambda *a:None
        s.rejected_joint_samples=s.rejected_pair_samples=0
        s.sample.side_effect=[dict(seq=dict.fromkeys(ROLES,i),camera_device_us=dict.fromkeys(ROLES,i*33333)) for i in [2,4]]
        with tempfile.TemporaryDirectory() as tmp,patch("policy_trial.Live",return_value=s):
            t=Trial(NS(name='sim',release=NS(id=REV)),'shadow',1,'sim',Path(tmp))
            t.v6=True
            with self.assertRaisesRegex(ValueError,"缺帧"):t.capture()
    def test_box_lower_bound(self):
        doc=config()
        scene=sc.SiteParameters(doc)
        l=scene.limits(REV,'empty')
        for s in np.random.default_rng(192).uniform(-.001,.001,(8,16)):
            p=scene.scene.sweep(Q+s,Q[8:15]-s[8:15],l)
            r=scene.scene.right
            cover,radius=r.cover(r.points((Q+s)[8:15]))
            g=np.repeat(np.arange(8),5)
            static=np.linalg.norm(cover[:,None]-cover,axis=2)-radius[:,None]-radius
            self.assertLessEqual(p['min_clearance_m'],static[g[:,None]>g[None,:]+1].min())
            self.assertEqual(p['coarse_scope'],'full_joint_box')
    def test_actual_return_proof(self):
        # Simulate root metadata only in a temporary, uninstalled file tree.
        with tempfile.TemporaryDirectory() as tmp,patch.object(sc,'CONFIG',Path(tmp)/'site.json'),patch.object(sc.stat,'S_ISREG',return_value=True):
            x=raw(Q);n=NS(positions=x,applied_axes=x,latest_action=NS(axes=x),stop_intent=None,
                act=NS(driver_ok=True,telemetry=[{},{}],modes=(0,0),driver_epoch=(11,12),sample_ns=8_000_000))
            f=Path(tmp)/"return95.json"
            p=dict(boot_id=sc._current_boot(),version=sc.EMPTY_GUARD,episode_sha256=sc.PULL95_SHA256,
                right=dict(approved=True,commands=['right_return'],witnesses=['A','B'],expires_unix_s=time.time()+20,
                 record_id="SIM",drive_epoch=[11,12],proofs={k:H for k in ('sweep','stop','leader_and_follower','attachments')},
                 actual=[x,x],published=[x,x],leader=[x,x]))
            f.write_text(json.dumps(p))
            def check():
                with patch.object(Path,'lstat',return_value=NS(st_uid=0,st_mode=0o100600)),patch.object(Path,'is_symlink',return_value=False),patch.object(sc,'evidence_file') as ef,patch.object(sc.time,'monotonic_ns',return_value=9_000_000):
                    sc.verify_return(n,'right_return',{},9_000_000)
                    self.assertEqual(ef.call_count,4)
            check()
            n.positions=x.copy();n.positions[15]+=.00001
            with self.assertRaisesRegex(ValueError,'实际|actual'):check()
            n.positions=x
            n.act.driver_epoch=(11,13)
            with self.assertRaises(ValueError):check()
            n.act.driver_epoch=(11,12)
            p['right']['approved']=False
            f.write_text(json.dumps(p))
            with self.assertRaises(ValueError):check()
    def test_evidence_changed(self):
        with tempfile.TemporaryDirectory() as tmp:
            d=Path(tmp)
            h=hashlib.sha256(b'original').hexdigest()
            (d/h).write_bytes(b'changed')
            with patch.object(Path,'lstat',side_effect=[NS(st_uid=0,st_mode=0o40700),NS(st_uid=0,st_mode=0o100600)]),patch.object(Path,'is_symlink',return_value=False):
                with self.assertRaisesRegex(ValueError,'摘要不符'):sc.evidence_file(h,d)
    def test_grid_covers_full_static_gap(self):
        m=json.loads(Path(gm.__file__).with_name("cell95.json").read_bytes())
        pair=json.loads(Path(gm.__file__).with_name('tests95').joinpath('episode_0095.json').read_bytes())['collection_motion_at_start']
        old=np.array(pair['saved_left']['target']+pair['saved']['target'])
        old[[7,15]]/=-1.0472
        lo,hi=np.minimum(Q,old),np.maximum(Q,old)
        a=gm.nominal_bounds(lo,hi,m['chains'])
        self.assertEqual(len(a),231)
        self.assertGreater(min(a.values()),.0023)
        b=gm.nominal_bounds(lo-.02,hi+.02,m['chains'])
        self.assertLess(min(b.values()),0)
        self.assertTrue(all(b[k]<=v for k,v in a.items()))
