"""Synthetic in-memory data only. No signed report is persisted."""
import sys,json,copy,unittest
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parent))
from coverage_import import assemble,template,unique,sc,gm
from empty95_draft import draft95
import numpy as np

def raw(r):return json.dumps(r,allow_nan=False).encode()

class Report(unittest.TestCase):
    def setUp(self):
        self.doc=draft95()
        self.p=self.doc['models'][sc.RIGHT_PULL_REVISION]['policy']['empty']
        self.doc['scene']['obstacle_spheres']=[dict(xyz_m=[2,1,2],radius_m=.1)]
        self.p.update(stop_distance_m=.0001,clearance_margin_m=.0001,tcp_min_m=[0,-.3,.35],tcp_max_m=[.2,-.1,.6])
        self.p['commissioning']['condition_sha256']=h=sc.canonical_hash("fixture")
        r=self.report=template()
        a=np.r_[sc.LEFT95_STATE,sc.PULL95_STATE]
        r.update(condition_sha256=h,scene_sha256=sc.canonical_hash(self.doc['scene']),approved=True,
                 whole_box_and_stopping_verified=True,low=(a-.001).tolist(),high=(a+.001).tolist(),source_record='fixture')
        for g in r['groups']:
            g.update(verified_for_every_member=True,mechanical_review=g['category']=='mounts',
                forbidden_clearance_lower_m=.001,relative_stop_upper_m=.0001,uncertainty_upper_m=.0001,
                additional_margin_m=.0001)
        self.groups=r['groups']

    def test_one_import_still_unsigned(self):
        orig=copy.deepcopy(self.doc)
        doc,status=assemble(self.doc,raw(self.report))
        cell=doc['models'][sc.RIGHT_PULL_REVISION]['policy']['empty']['geometry_cell']
        self.assertEqual(status['pairs'],465)
        self.assertEqual(set(cell['pairs']),set(dict(gm.coverage_keys())))
        self.assertFalse(status['motion_authorized'] or cell['approved'] or cell['whole_box_and_stopping_verified'])
        self.assertEqual(self.doc,orig)
        with self.assertRaises(ValueError):sc.SiteParameters(doc)
        with self.assertRaises(ValueError):assemble(doc,raw(self.report))

    def test_missing_or_duplicate(self):
        for i in range(3):
            removed=self.groups[i]['members'].pop()
            with self.assertRaises(ValueError):assemble(self.doc,raw(self.report))
            self.groups[i]['members'].extend([removed,removed])
            with self.assertRaises(ValueError):assemble(self.doc,raw(self.report))
            self.groups[i]['members'].pop()
        with self.assertRaises(ValueError):json.loads('{"a":0,"a":1}',object_pairs_hook=unique)

    def test_missing_or_false_evidence(self):
        for k,v in [('approved',False),('condition_sha256',None),('scene_sha256',None),('version','other'),
                    ('episode_sha256','96'),('whole_box_and_stopping_verified',False),('source_record',None)]:
            with self.assertRaises(ValueError):assemble(self.doc,raw(dict(self.report,**{k:v})))
        with self.assertRaises(ValueError):assemble(self.doc,raw(template()))
        self.groups[1]['verified_for_every_member']=False
        with self.assertRaises(ValueError):assemble(self.doc,raw(self.report))

    def test_stop_and_context(self):
        for i in range(3):
            self.groups[i]['relative_stop_upper_m']=.0009
            with self.assertRaises(ValueError):assemble(self.doc,raw(self.report))
            self.groups[i]['relative_stop_upper_m']=.0001
        self.p['stop_distance_m']=.001
        with self.assertRaises(ValueError):assemble(self.doc,raw(self.report))

    def test_mount_and_non_mount(self):
        self.groups[0]['mechanical_review']=False
        with self.assertRaises(ValueError):assemble(self.doc,raw(self.report))
        self.groups[0]['mechanical_review']=True
        self.groups[1]['mechanical_review']=True
        with self.assertRaises(ValueError):assemble(self.doc,raw(self.report))

    def test_split_group(self):
        sample=self.groups[1]
        part=sample['members'].pop()
        self.groups.append(dict(sample,members=[part],forbidden_clearance_lower_m=.0004))
        _,status=assemble(self.doc,raw(self.report))
        self.assertAlmostEqual(status['minimum_residual_m'],.0001)
        self.report['low'][0]=sc.LEFT95_STATE[0]+.0001
        with self.assertRaises(ValueError):assemble(self.doc,raw(self.report))
if __name__=='__main__':unittest.main()
