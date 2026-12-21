"""Jetson-side model sessions and physical standstill observation."""
import math
import json
from statistics import median
import time
import uuid


_MAX_GAP_NS = 100_000_000
_WINDOW_NS = 500_000_000
# Legacy bridge half-ranges (rad/s). The 12-bit code has no exact zero for J1–J7.
# The bridge reports each gripper separately, so that channel still requires 0.
_PREVIEW_VELOCITY_LSB = tuple(2 * v / 4095 for v in (45,45,8,8,30,30,30,0)) * 2
# libopenarm_can 1.4.1 with the saved-start follower's feedback gains:
# J3/J4 decode at 10 * 2.5, J5–J7 at 30 * (50/30).
_SAVED_START_LSB = tuple(2 * v / 4095 for v in (45,45,25,25,50,50,50,0)) * 2
# The calibrated overlay links the 8 rad/s J3/J4 decoder and scales by 2.5.
_CALIBRATED_LSB = tuple(2 * v / 4095 for v in (45,45,20,20,50,50,50,0)) * 2
_SCALED_AXES = (2,3,4,5,6,10,11,12,13,14)
_RIGHT_J1 = 8
# DM8009 position decoding spans ±12.5 rad over 65535 intervals.
_J1_POSITION_LSB_RAD = 25 / 65535


def _preview_steps(velocity):
    # Recognize only the two central encoder codes on every rescaled axis of
    # both arms. Do not extend a continuous speed tolerance to the larger range.
    for steps in (_CALIBRATED_LSB, _SAVED_START_LSB):
        if all(math.isclose(abs(velocity[i]), steps[i]/2,
                            rel_tol=0, abs_tol=1e-12) for i in _SCALED_AXES):
            return steps
    return _PREVIEW_VELOCITY_LSB


def stationary_window(packets, *, preview_velocity_lsb=None):
    """Require fresh, advancing feedback and unchanged positions for 500 ms."""
    previous = baseline = first = last_sample = None
    previous_steps = None
    velocities = []
    j1_min = j1_max = None
    reason = "未收到完整双臂反馈"
    for now, data in packets:
        arms = [data.get(k,{}) for k in ("left_arm","right_arm")]
        for a in arms:
            if any(len(a.get(k,[]))!=8 for k in ("position","velocity","joint_stamp_ns")):
                raise ValueError("停稳未知：需要双臂各 8 维源时间、位置与速度")
        stamps = [t for a in arms for t in a["joint_stamp_ns"]]
        p = [v for a in arms for v in a["position"]]
        v = [v for a in arms for v in a["velocity"]]
        if any(type(t)!=int or t<=0 for t in stamps) or not all(map(math.isfinite,p+v)):
            raise ValueError("停稳未知：反馈有无效值")
        age=(now-min(stamps))/1e6
        if max(stamps)>now or now-min(stamps)>_MAX_GAP_NS:
            raise ValueError(f"停稳未知：关节源反馈过期或超前，最老 {age:.1f} ms")
        steps = _preview_steps(v) if preview_velocity_lsb == _PREVIEW_VELOCITY_LSB else preview_velocity_lsb
        calibrated_preview = preview_velocity_lsb == _PREVIEW_VELOCITY_LSB and steps == _CALIBRATED_LSB
        j1 = p[_RIGHT_J1]
        if calibrated_preview:
            # Only the lock-only preview accepts the measured adjacent-code
            # toggling on right J1. Bound the whole window, not each step.
            p[_RIGHT_J1] = 0
        speed_exceeded = (any(v) if steps is None else
                          any(abs(x) > step * (1.5 + 1e-9) for x,step in zip(v,steps)))
        if previous and any(b<=a for a,b in zip(previous,stamps)):
            first = None
            reason = "重复或倒退的关节源时间"
        elif speed_exceeded or (baseline is not None and p!=baseline):
            first = None
            reason = "检测到位置或速度变化"
        else:
            if (first is None or steps != previous_steps or now-last_sample>_MAX_GAP_NS or
                    any(b-a>_MAX_GAP_NS for a,b in zip(previous,stamps))):
                first = max(stamps)
                velocities.clear()
                j1_min = j1_max = j1
            j1_min, j1_max = min(j1_min,j1), max(j1_max,j1)
            span = j1_max-j1_min
            if calibrated_preview and span and not math.isclose(span,_J1_POSITION_LSB_RAD,rel_tol=0,abs_tol=1e-10):
                first = None
                reason = "右臂 J1 位置变化超出相邻编码"
            else:
                velocities.append(tuple(map(abs,v)))
                if min(stamps)-first>=_WINDOW_NS:
                    if steps is None or all(
                            median(axis)<=step*(.5+1e-9) for axis,step in zip(zip(*velocities),steps)):
                        return {"window_ms":(min(stamps)-first)/1e6,"oldest_age_ms":age}
                    first = None
                    reason = "速度持续偏离零速量化范围"
        previous,baseline,last_sample,previous_steps=stamps,p,now,steps
    raise ValueError("停稳未知："+reason+"；未取得连续 500 ms 的新鲜静止反馈")


def confirm_rest(*, preview_velocity_lsb=None):
    from websockets.sync.client import connect
    with connect("ws://127.0.0.1:9000",open_timeout=2,close_timeout=1,max_queue=2) as ws:
        def messages():
            until=time.monotonic()+2
            while time.monotonic()<until:
                try:
                    msg=json.loads(ws.recv(timeout=.12))
                except TimeoutError:
                    continue
                if msg.get("type")=="state":
                    yield time.time_ns(),msg["data"]
        return stationary_window(messages(), preview_velocity_lsb=preview_velocity_lsb)


def confirm_preview_rest():
    return confirm_rest(preview_velocity_lsb=_PREVIEW_VELOCITY_LSB)


class Session:
    def __init__(self, guard, rest=confirm_rest):
        self.guard=guard
        self.rest=rest
        self.active=None
        self.previous_prediction=None
        self.generation=uuid.uuid4().hex

    def invalidate(self):
        self.generation=uuid.uuid4().hex
        self.previous_prediction=None
        old,self.active=self.active,None
        try:
            self.guard.cancel()
        finally:
            if old is not None:
                old.policy.reset()
                if callable(getattr(type(old),"close",None)):old.close()

    def select(self, load_checked):
        # A stop request alone never proves either lock acknowledgement or standstill.
        self.invalidate()
        self.guard.require_locked()
        self.rest()
        model=load_checked()
        try:
            model.policy.reset()
            self.guard.require_locked()
            evidence=self.rest()
            self.guard.require_locked()
            self.active=model
            return evidence
        except BaseException:
            if callable(getattr(type(model),"close",None)):model.close()
            raise
