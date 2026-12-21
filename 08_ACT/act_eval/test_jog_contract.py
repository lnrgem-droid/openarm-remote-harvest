"""Executable design of the one-shot protocol. Virtual time and in-memory sink only.

The plant here has one revolute joint and a locked gripper. Geometry, stopping
distance, and timing constants belong exclusively to this test fixture.
"""
from dataclasses import dataclass
import math
import unittest
import uuid


@dataclass(frozen=True)
class Preview:
    token: str
    q0: float
    goal: float
    time: int


class Bench:
    def __init__(self):
        self.commands = []
        self.stops = []
        self.reset()

    def reset(self):
        self.preview = None
        self.owner = "teleop"
        self.phase = "locked"
        self.last_beat = self.last_feedback = self.last_policy = -1000
        self.pressed = False
        self.at_rest = False
        self.release_seen = False

    def prepare(self, t, feedback_time, q, target, *, teleop_revoked, stationary, path_clear):
        if (self.phase not in ("locked","ready") or not teleop_revoked or not stationary or
                not path_clear or self.pressed or not 0 <= t-feedback_time <= 20 or
                not all(map(math.isfinite,(q,target))) or abs(target-q) > .01):
            return None
        self.owner = "model-simulator"
        self.preview = Preview(uuid.uuid4().hex,q,target,t)
        self.phase = "preview"
        self.last_policy = self.last_feedback = feedback_time
        return self.preview

    def press(self, t, preview, feedback_time, q):
        if self.phase != "preview" or self.preview != preview or self.pressed:
            return
        self.pressed = True
        if (t-preview.time > 30 or t < preview.time or feedback_time <= self.last_feedback or
                not 0 <= t-feedback_time <= 20 or not math.isfinite(q) or abs(q-preview.q0) > .0005):
            self.stop(t,"确认过期或姿态改变")
            return
        self.phase = "tracking"
        self.last_feedback = feedback_time
        self.last_step = self.last_beat = self.started = t
        self.commanded = q

    def stop(self,t,reason):
        if self.phase in ("tracking","preview"):
            self.stops.append((t,reason))
            self.phase, self.preview = "stopping", None
            self.at_rest = self.release_seen = False

    def tick(self,t,feedback_time,q,*,beat,policy_time,focused=True):
        # Called by the simulated execution-side clock even if the producer stalls.
        if self.phase != "tracking":
            return
        if (not self.pressed or not focused or not 0 <= t-beat <= 15 or
                not 0 <= t-policy_time <= 25 or not 0 <= t-feedback_time <= 20 or
                feedback_time <= self.last_feedback or beat < self.last_beat or
                t-self.started > 50 or not math.isfinite(q) or abs(q-self.preview.q0) > .01):
            self.stop(t,"使能/反馈/时限失效")
            return
        self.last_feedback, self.last_beat = feedback_time, beat
        goal = self.preview.goal
        if abs(goal-q) <= .0002:
            self.stop(t,"已到目标")
            return
        # Fixture speed cap 0.1 rad/s and per-update limit 0.001 rad.
        limit = min(.001,.0001*(t-self.last_step))
        if limit <= 0:
            self.stop(t,"周期时间无效")
            return
        self.commanded += max(-limit,min(limit,goal-self.commanded))
        self.commands.append((t,self.preview.token,self.commanded))
        self.last_step = t

    def release(self,t):
        self.pressed = False
        self.stop(t,"松手")
        self.release_seen = True

    def settle(self,t,stamp,stationary):
        if self.phase == "stopping" and stamp > self.last_feedback and 0 <= t-stamp <= 20:
            self.at_rest = stationary
            self.last_feedback = stamp
            if self.at_rest and self.release_seen:
                self.phase = "ready"


class Contract(unittest.TestCase):
    def arm(self):
        self.b=Bench()
        self.p=self.b.prepare(100,100,0,.004,teleop_revoked=True,stationary=True,path_clear=True)
        self.b.press(102,self.p,102,0)
        self.b.tick(110,110,0,beat=110,policy_time=110)

    def test_readonly_and_takeover(self):
        b=Bench()
        for revoked,clear,goal in [(False,True,.004),(True,False,.004),(True,True,.1)]:
            self.assertIsNone(b.prepare(100,100,0,goal,teleop_revoked=revoked,stationary=True,path_clear=clear))
        b.tick(101,101,0,beat=101,policy_time=101)
        self.assertEqual(b.commands,[])

    def test_changed_pose(self):
        b=Bench();p=b.prepare(100,100,0,.004,teleop_revoked=True,stationary=True,path_clear=True)
        b.press(105,p,105,.004)
        self.assertEqual((b.commands,b.phase),([],"stopping"))

    def test_independent_timeout_and_focus(self):
        for reason,stamp,beat,policy,focus in [
            ("断网",130,110,130,True),("推理卡住",140,140,110,True),("反馈重复",110,120,120,True),
            ("反馈过期",90,120,120,True),("窗口失焦",120,120,120,False)]:
            with self.subTest(reason=reason):
                self.arm()
                now=max(stamp,beat,policy)
                self.b.tick(now,stamp,0,beat=beat,policy_time=policy,focused=focus)
                self.assertEqual(self.b.phase,"stopping")
                self.assertEqual(self.b.stops[-1][0],now)
                self.b.tick(now+1,now+1,0,beat=now+1,policy_time=now+1)
                self.assertEqual(len(self.b.commands),1)

    def test_long_press_retries_and_restart(self):
        self.arm()
        self.b.press(111,self.p,111,0)
        self.b.tick(120,120,.004,beat=120,policy_time=120)
        self.b.press(121,self.p,121,.004)
        self.assertEqual(self.b.phase,"stopping")
        self.b.settle(124,124,True)
        self.assertEqual(self.b.phase,"stopping")
        self.b.release(125)
        self.b.settle(127,127,True)
        self.assertEqual(self.b.phase,"ready")
        self.b.reset()
        self.b.press(128,self.p,128,.004)
        self.b.tick(129,129,.004,beat=129,policy_time=129)
        self.assertEqual(len(self.b.commands),1)
        self.assertEqual(self.b.owner,"teleop")

    def test_release_settling_and_bounded_target(self):
        self.arm()
        self.b.tick(120,120,.0008,beat=120,policy_time=120)
        self.b.release(122)
        self.b.settle(123,90,True)
        self.assertEqual(self.b.phase,"stopping")
        self.b.settle(124,124,True)
        self.assertEqual(self.b.phase,"ready")
        self.assertEqual(self.b.stops[-1],(122,"松手"))
        self.assertEqual(len(self.b.commands),2)
        self.assertTrue(all(0 < q <= self.p.goal and token==self.p.token for _,token,q in self.b.commands))


if __name__ == "__main__":
    unittest.main()
