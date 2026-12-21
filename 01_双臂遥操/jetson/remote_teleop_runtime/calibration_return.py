"""Sequence two operator-selected postures through the existing bilateral servo."""
import math

SIDES = ("left", "right")
START, POLL, STOP = "calib_pose_start", "calib_pose_poll", "calib_pose_stop"
COMMANDS = {START, POLL, STOP}
ARRIVAL = .05
LEASE = 1.5


def error(q, p):
    if len(q) != 7 or len(p) != 7 or not all(math.isfinite(x) for x in (*q, *p)):
        return math.inf
    return max(abs(a-b) for a, b in zip(q, p))


class CalibrationReturn:
    def __init__(self, owner):
        self.owner = owner
        self.ticket = None
        self.side = None
        self.phase = "idle"
        self.message = ""
        # Only holds left by this coordinator are eligible for a new return.
        self.retry_holds = {}
        self.home_goal = None

    @property
    def active(self):
        return self.phase in ("moving", "recovering")

    def status(self):
        return dict(ticket=self.ticket, side=self.side, phase=self.phase, message=self.message,
                    retry_from_hold=any(getattr(self.owner, side) is held
                                        for side, held in self.retry_holds.items()))

    def finish(self, phase, message, now):
        self.phase, self.message = phase, message
        home = self.owner.standard_home
        if home.busy:
            home.stop(now)
        if self.side is not None and home.side == self.side:
            held = getattr(self.owner, self.side)
            if held is not None:
                self.retry_holds[self.side] = held

    def guard(self, actual, leader, now):
        if not self.active:
            return
        if now > self.deadline or leader is None:
            self.finish("stopped", "工作台连接中断，回位已停止", now)
            return
        if self.phase == "recovering":
            return
        offset = 8 if self.side == "left" else 0
        if max(error(axes[offset:offset+7], ref) for axes, ref in
               zip((actual, leader), self.passive)) > .08:
            self.finish("stopped", "另一侧机械臂已移动，回位已停止", now)

    def move(self, side, actual, applied, leader, now):
        offset = 0 if side == "left" else 8
        self.owner.standard_home.start(side, actual, applied, leader, now, self.limits[side], reference=self.goals[side])
        self.home_goal = self.owner.standard_home.goal
        self.retry_holds.pop(side, None)
        other = 8-offset
        self.passive = [tuple(v[other:other+7]) for v in (actual, leader)]
        self.side = side
        self.message = ("左" if side == "left" else "右") + "侧正在回位，请松开主臂"

    def check_rest(self, velocities):
        o = self.owner
        for side in SIDES:
            held = getattr(o, side)
            if held is not None and held is not self.retry_holds.get(side):
                raise ValueError("检测到独立保持模式，请先用原控制台解除保持")
        speeds = (*velocities, o.left_leader_speed, o.leader_speed)
        if not all(math.isfinite(v) and abs(v) <= .08 for v in speeds):
            raise ValueError("请先让主从臂及夹爪停稳")

    def owns_released_hold(self):
        o = self.owner
        home = o.standard_home
        hold = self.retry_holds.get(self.side)
        return (hold is not None and home.side == self.side and home.goal is self.home_goal
                and getattr(o, self.side) is hold and o._collection_modes() == (0, 0)
                and o.leader_target is None and o.left_master_target is None)

    def command(self, name, req, actual, applied, leader, velocities, now, healthy, limits):
        ticket = req.get("ticket")
        if not isinstance(ticket, str) or len(ticket) != 32 or any(c not in "0123456789abcdef" for c in ticket):
            raise ValueError("回位请求编号无效")
        if name == START and ticket != self.ticket:
            o = self.owner
            if not healthy or self.active or o.recording or o.right_servo_release_pending:
                raise ValueError("需要遥操链路正常、录制空闲且无其他回位任务")
            home = o.standard_home
            if home.busy and not (self.phase in ("failed", "stopped")
                                  and home.phase in ("failed", "releasing")
                                  and self.owns_released_hold()):
                raise ValueError("请等上一次回位结束并确认主臂伺服释放")
            self.check_rest(velocities)
            goals = req.get("goals")
            if not isinstance(goals, dict) or set(goals) != set(SIDES):
                raise ValueError("缺少双臂姿态")
            for side in SIDES:
                q = goals[side]
                if not isinstance(q, list) or len(q) != 7 or not all(
                    type(x) in (int, float) and math.isfinite(x) and lo <= x <= hi
                    for x, (lo, hi) in zip(q, limits[side])
                ):
                    raise ValueError("参考姿态超出关节限位或数据无效")
            self.goals = {s: tuple(goals[s]) for s in SIDES}
            self.limits = limits
            if home.busy:
                # The hardware already reports both servos released. Reuse the
                # normal stable-release verification before issuing any trajectory.
                home.stop(now)
                self.ticket, self.phase, self.deadline = ticket, "recovering", now + LEASE
                self.message = "正在核验上次回位的伺服释放和停稳状态"
                return
            self.move("left", actual, applied, leader, now)
            self.ticket, self.phase, self.deadline = ticket, "moving", now+LEASE
            return
        if self.ticket != ticket:
            raise ValueError("回位请求已失效")
        if not self.active:
            return
        if name == STOP or not healthy or now > self.deadline:
            self.finish("stopped", "回位已停止", now)
            return
        self.deadline = now + LEASE
        h = self.owner.standard_home
        if self.phase == "recovering":
            o = self.owner
            try:
                if (not self.owns_released_hold() or o.recording or o.right_servo_release_pending
                        or h.phase not in ("releasing", "paused")):
                    raise ValueError("旧回位的保持或释放状态已改变，请检查现场控制台")
                self.check_rest(velocities)
                if h.phase == "paused":
                    self.move("left", actual, applied, leader, now)
                    self.phase = "moving"
            except ValueError as exc:
                self.phase, self.message = "failed", str(exc)
            return
        if h.phase in ("failed", "alignment_required", "paused"):
            self.finish("failed", h.detail.get("message", "回位失败"), now)
        elif h.phase == "completed" and not any(self.owner.transition.values()):
            sides = ("left",) if self.side == "left" else SIDES
            for side in sides:
                offset = 0 if side == "left" else 8
                if max(error(v[offset:offset+7], self.goals[side]) for v in (actual, leader)) > ARRIVAL:
                    self.finish("failed", "交接后关节实测偏差超过 0.05 rad，请核对姿态", now)
                    return
            if self.side == "left":
                try:
                    self.move("right", actual, applied, leader, now)
                except ValueError as exc:
                    self.side = "right"
                    self.finish("failed", f"未开始右侧回位：{exc}", now)
            else:
                self.finish("completed", "左右两侧已到位，已恢复遥操跟随", now)
