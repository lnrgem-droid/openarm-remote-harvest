"""Inert right-pull tests. Fake writer and fake joint approval stay in memory."""
import io
import json
from pathlib import Path
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import Mock,patch

from empty95_draft import draft95
import interlock
from jog import OneShot
import site_config as sc
import site_setup
import test_joint_v6 as fixtures
import worker

REV=sc.RIGHT_PULL_REVISION
def compact(data):
    p=fixtures.limits(data)
    for k in sc.FIXED_GRIP_RATES:del p[k]
    for k in sc.JOINT_GLOBAL:del data['evidence'][k]
    for k in sc.JOINT_POLICY:del p['evidence'][k]
    data['empty_trial_report']['covered_checks']=list(sc.EMPTY_SCOPE)
    data['empty_trial_report']['right_start_rule']=sc.START95_RULE
    p['commissioning']['settings_sha256']=sc.binding(p,data)
    return data

class TrialForm(unittest.TestCase):
    def setUp(self):
        self.d=compact(fixtures.config())
        self.l=fixtures.limits(self.d)

    def check(self):
        self.l['commissioning']['settings_sha256']=sc.binding(self.l,self.d)
        return sc.SiteParameters(self.d).limits(REV,'empty')

    def test_combined(self):
        self.assertTrue(self.check()['_v6'])
        self.assertEqual(len(sc.EMPTY_SCOPE),11)
        self.assertFalse(set(self.l).intersection(sc.FIXED_GRIP_RATES))

    def test_missing_or_mixed(self):
        report=self.d['empty_trial_report']
        for key in sc.EMPTY_SCOPE:
            with patch.dict(report,covered_checks=[x for x in sc.EMPTY_SCOPE if x!=key]), self.assertRaises(ValueError):
                self.check()
        for bad in ([],[*sc.EMPTY_SCOPE,sc.EMPTY_SCOPE[0]],["other"]+list(sc.EMPTY_SCOPE[1:]),None):
            with patch.dict(report,covered_checks=bad), self.assertRaises(ValueError):self.check()
        for ok in (False,True):
            with patch.dict(self.d['evidence'],{sc.EMPTY_SCOPE[0]:dict(approved=ok)}), self.assertRaises(ValueError):
                self.check()
        with patch.dict(report,approved=False), self.assertRaises(ValueError):self.check()

    def test_source_required(self):
        for section in (self.d['evidence'],self.l['evidence'],self.l['commissioning']['proofs']):
            for key in section:
                with patch.dict(section,{key:None}),self.assertRaises(ValueError):self.check()
        with patch.dict(self.d,witnesses=['A','a']),self.assertRaises(ValueError):self.check()
        with patch.dict(self.l['commissioning'],version="old"),self.assertRaises(ValueError):self.check()

    def test_rate_not_reused(self):
        site=sc.SiteParameters(self.d)
        with self.assertRaises(ValueError):site.limits(REV,'empty',for_return=True)
        with self.assertRaises(ValueError):site.limits(REV,'loaded')
        with self.assertRaises(ValueError):site.limits(REV)
        for k in ('grip_seam','grip_tracking',*sc.FIXED_GRIP_RATES):
            for v in (None,0,True,-.1):
                with patch.dict(self.l,{k:v}),self.assertRaises(ValueError):self.check()
        with patch.dict(self.l,grip_step=.051),self.assertRaises(ValueError):self.check()

    def test_new_wizard(self):
        doc=draft95()
        arms={s:doc['scene'][s] for s in ['left','right']}
        with tempfile.TemporaryDirectory() as tmp,patch('builtins.input',side_effect=AssertionError('unexpected prompt')):
            root=Path(tmp)
            with patch.object(site_setup,'CONFIG',root/'absent'):
                for t in [None,self.l['live_report']]:
                    self.assertIsNone(site_setup.prepare(root,REV,arms,t,False,simple=True))
                self.assertFalse((root/'site.candidate.json').exists())
                drafts=list(root.glob('review95-*/site.draft.json'))
                self.assertEqual(len(drafts),2)
                for path in drafts:
                    d=json.loads(path.read_bytes())
                    self.assertFalse(d['empty_trial_report']['approved'])
                    self.assertFalse(set(fixtures.limits(d)).intersection(sc.FIXED_GRIP_RATES))
                    with self.assertRaises(ValueError):sc.SiteParameters(d)
                with self.assertRaises(ValueError):site_setup.prepare(root,REV,{},None,False,simple=True)
    def test_approved_wizard(self):
        with tempfile.TemporaryDirectory() as tmp,patch('builtins.input',side_effect=AssertionError('unexpected prompt')):
            root=Path(tmp)
            path=root/'synthetic.json'
            path.write_text(json.dumps(self.d))
            with patch.object(site_setup,'CONFIG',path),patch.object(site_setup,'Commission'):
                output=site_setup.prepare(root,REV,{},self.l['live_report'],False,simple=True)
                self.assertEqual(json.loads(output.read_text()),self.d)

class ReadOnly(unittest.TestCase):
    def setUp(self):
        self.site=Mock(blockers=[])
        self.site.locked.return_value=True
        self.guard=OneShot(self.site)
        self.rest=Mock(side_effect=AssertionError('unexpected rest before model load'))
        self.session=interlock.Session(self.guard,self.rest)
        self.model=Mock(release=SimpleNamespace(id=REV))

    def test_selection(self):
        self.guard.target='stale'
        self.assertIsNone(self.session.select(lambda:self.model,prediction_only=True))
        self.assertIsNone(self.guard.target)
        self.assertIs(self.session.active,self.model)
        self.rest.assert_not_called()
        self.site.call.assert_not_called()

    def test_invalidated(self):
        for field in ['held','stop_pending']:
            with patch.object(self.guard,field,True),self.assertRaises(ValueError):
                self.session.select(lambda:self.model,prediction_only=True)
        self.site.locked.side_effect=[True,False]
        with self.assertRaises(ValueError):self.session.select(lambda:self.model,prediction_only=True)
        self.assertIsNone(self.session.active)

    def test_wrong_revision(self):
        self.model.release.id='other'
        with self.assertRaises(ValueError):self.session.select(lambda:self.model,prediction_only=True)
        self.assertIsNone(self.session.active)

    def run_worker(self,requests):
        events=[]
        inp=io.StringIO(''.join(json.dumps(d)+'\n' for d in [dict(op="select",id=REV),*requests]))
        with tempfile.TemporaryDirectory() as root,patch.object(worker,'LIBRARY',Path(root)/'models'), \
             patch.object(worker,'OneShot',return_value=self.guard),patch.object(worker,'catalog',return_value=[]), \
             patch.object(worker,'checked',return_value=self.model),patch.object(worker,'preview',return_value=2), \
             patch.object(worker.sys,'stdin',inp),patch.object(worker,'Trial') as trial, \
             patch.object(worker,'emit',side_effect=lambda t,**kw:events.append((t,kw))):
            worker.serve()
            trial.assert_not_called()
        self.assertIs(events[1][1].get('prediction_only'),True)
        self.assertNotIn('rest',events[1][1])
        return events

    def test_blocked_worker(self):
        self.site.blockers=['no site']
        events=self.run_worker([dict(op='preview'),dict(op='policy',phase='empty',confirmed=True,empty_guard=sc.EMPTY_GUARD)])
        self.assertEqual([e[0] for e in events],['connected','done','done','error'])
        self.site.call.assert_not_called()

    def test_no_legacy_fallback(self):
        self.site.call.side_effect=ValueError('stale')
        with patch.object(worker,"Commission",side_effect=ValueError("stale")) as config:
            events=self.run_worker([dict(op='stage',empty_confirmed=True),dict(op='policy',phase='empty',confirmed=True,empty_guard='old')])
        config.assert_called_once_with()
        self.assertEqual([e[0] for e in events],['connected','done','error','error'])
        self.site.call.assert_not_called()

class ActualWriter(unittest.TestCase):
    def setUp(self):
        self.b=b=fixtures.Writer6('test_grant_confirm_move_stop')
        self.addCleanup(b.doCleanups)
        b.setUp()
        b.w.record=sc.SiteParameters(compact(fixtures.config()))
        b.w.record.digest='synthetic'

    def test_both_grips_remain_fixed(self):
        b=self.b
        b.r['nonce']=b.op('policy_prepare')['nonce']
        b.frame()
        b.op('policy_claim')
        b.w.arbitrate(b.n,[],b.now)
        for i in (1,2):
            b.frame((5,5),b.w.command_ns,30)
            reply=b.step(i)
            self.assertAlmostEqual(reply['issued'][-1],fixtures.Q[15])
            new,_=b.w.arbitrate(b.n,[],b.now)
            self.assertEqual(new[:8],b.n.applied_axes[:8])
        self.assertGreater(reply['cumulative_command_rad'],0.)
        b.op('stop')

    def test_changed_session_before_prepare(self):
        self.b.n.safety['watchdog_session_id']+=1
        with self.assertRaisesRegex(ValueError,"会话"):self.b.op('policy_prepare')

    def test_changed_session_before_claim(self):
        b=self.b
        b.r['nonce']=b.op('policy_prepare')['nonce']
        b.frame()
        b.n.safety['watchdog_session_id']+=1
        with self.assertRaisesRegex(ValueError,"会话"):b.op('policy_claim')
        self.assertEqual(b.w.owner,'teleop')

    def test_force_before_claim(self):
        b=self.b
        b.r['nonce']=b.op('policy_prepare')['nonce']
        b.n.efforts[7]=.2
        b.frame()
        with self.assertRaises(ValueError):b.op('policy_claim')
        self.assertEqual(b.w.owner,'teleop')

class Reference95(unittest.TestCase):
    def setUp(self):
        import numpy as np
        self.q=fixtures.Q.copy()
        e=json.loads((fixtures.ROOT/'tests95/episode_0095.json').read_bytes())['collection_motion_at_start']
        self.old=self.q.copy()
        self.old[8:15]=e['saved']['target'][:7]
        self.doc=compact(fixtures.config())
        l=self.l=fixtures.limits(self.doc)
        l.update(pose_rad=.023270008,handover_rad=.034332799,grip_fraction=.040799524,
                handover_grip_fraction=.040799524,tool_m=.08)
        self.cell=l['geometry_cell']
        self.cell.update(low=(np.minimum(self.q,self.old)-.001).tolist(),
                         high=(np.maximum(self.q,self.old)+.001).tolist())

    def load(self):
        c=self.l['commissioning']
        c['cell_sha256']=sc.canonical_hash(self.cell)
        c['settings_sha256']=sc.binding(self.l,self.doc)
        self.site=sc.SiteParameters(self.doc)
        return self.site.limits(REV,'empty')

    def test_signed_rule_only(self):
        l=self.load()
        sc.model_start(self.old[8:],'fixture')
        sc.check_pull95(self.old[8:],l,'fixture')
        del self.doc['empty_trial_report']['right_start_rule']
        with self.assertRaises(ValueError):sc.check_pull95(self.old[8:],self.load(),'legacy')
        self.doc['empty_trial_report']['right_start_rule']='unknown'
        with self.assertRaises(ValueError):self.load()

    def test_cell_and_training(self):
        l=self.load()
        q=self.old[8:].copy();q[6]+=.00101
        sc.model_start(q,'fixture')
        with self.assertRaises(ValueError):sc.check_pull95(q,l,'outside')
        self.cell['low'][14]=self.q[14]+1e-6
        with self.assertRaises(ValueError):self.load()
        cell=dict(low=[-3]*16,high=[3]*16)
        l['_start95_box']=sc.start95_box(cell)
        for j in range(7):
            for sign in [-1,1]:
                q=self.q[8:].copy()
                q[j]=sc.START_STATE_MEDIAN[j+8]+sign*.050001
                with self.assertRaises(ValueError):sc.check_pull95(q,l,'outside')

    def test_archived_gap_not_waived(self):
        l=self.load()
        budget=sc.empty_budget(self.site.scene.right)
        with self.assertRaisesRegex(ValueError,"预算"):
            fixtures.JogAuthority.transfer_gap(self.q,self.old,l,budget)

    def test_95_writer_in_approved_cell(self):
        # Historical right target, synthetic calibrated cell and near-target feedback.
        # The actual 95 measurement remains unchanged in the saved objects.
        self.load()
        pos=self.old.copy()
        pos[14]-=.0003
        b=fixtures.Writer6('test_grant_confirm_move_stop')
        self.addCleanup(b.doCleanups)
        with patch.object(fixtures,'Q',pos):
            b.setUp()
            b.w.record=self.site
            b.w.record.digest='synthetic'
            b.n.applied_axes=fixtures.raw(self.old)
            for _ in range(55):b.frame()
            self.assertGreater(abs(pos[14]-self.q[14]),self.l['pose_rad'])
            b.claim()
            self.assertAlmostEqual(b.w.reserved,.0003)
            b.frame((5,5),b.w.command_ns,30)
            self.assertEqual(b.step(1)['cumulative_command_rad'],0.)
            b.op('stop')

    def test_left_and_grip_unchanged(self):
        l=self.load()
        right=self.q[8:].copy();right[7]-=.042
        sc.model_start(right,'fixture')
        with self.assertRaises(ValueError):sc.check_pull95(right,l,'grip')
        b=fixtures.Writer6('test_grant_confirm_move_stop')
        self.addCleanup(b.doCleanups)
        b.setUp()
        b.w.record=self.site
        x=self.q.copy()
        x[0]-=.024
        with self.assertRaises(ValueError):b.w.saved_start(b.n,l,x)
