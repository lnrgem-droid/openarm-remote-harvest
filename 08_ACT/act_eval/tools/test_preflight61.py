"""Offline synthetic tests for a read-only snapshot. No connection to equipment."""
from preflight import master_idle
import unittest

def snapshot():
    d=dict(leader_ack=48,leader_left_mode=0,leader_right_mode=0,servo_released=True)
    return dict(left_master_align_detail=d,right_master_align_detail=d.copy(),
        home=dict(phase='idle',busy=False),aligned=True,reaction_verified=True,
        left_static_hold_phase='idle',right_return_phase='idle',transitioning_arms=[],
        recording=None,left_master_align_active=False,right_master_align_active=False,
        left_align_active=False,right_servo_release_pending=False,right_servo_release_required=False)

class MasterSnapshot(unittest.TestCase):
    def test_release(self):
        x=snapshot()
        self.assertTrue(master_idle(x))
        for s in ('left','right'):x[s+'_master_align_detail']['leader_ack']=16
        self.assertTrue(master_idle(x))
    def test_status_absent(self):
        for k in snapshot():
            x=snapshot()
            del x[k]
            self.assertFalse(master_idle(x),k)
    def test_disagreement(self):
        for k,v in [('leader_ack',16),('leader_ack',0),('leader_ack',True),('leader_ack',49),
                    ('servo_released',1),('leader_left_mode',1),('leader_right_mode',2)]:
            x=snapshot()
            x['right_master_align_detail'][k]=v
            self.assertFalse(master_idle(x),k)
    def test_activity(self):
        for k,v in [('recording',{}),('right_servo_release_pending',True),('transitioning_arms',['left']),
                    ('left_master_align_active',True),('home',dict(phase='idle',busy=True))]:
            self.assertFalse(master_idle(dict(snapshot(),**{k:v})),k)
class BriefTest(unittest.TestCase):
    def test_each_issue_once(self):
        from preflight import brief
        r=brief(dict(status="BLOCKED",issues=dict.fromkeys(["95","controller","proof/handover","effort","new"])))
        self.assertEqual([a["details"] for a in r["pending"]],[1,1,2,1])
        self.assertEqual(r["detail_count"],5)
        self.assertFalse(r["motion_authorized"])
        self.assertEqual(r["status"],"BLOCKED")

    def test_no_authority(self):
        from preflight import brief
        r=brief(dict(status="DOCUMENT_CHECK_ONLY",issues={}))
        self.assertEqual(r["pending"],[])
        self.assertFalse(r["motion_authorized"])
        self.assertTrue(r["read_only"])

if __name__=='__main__':unittest.main()
