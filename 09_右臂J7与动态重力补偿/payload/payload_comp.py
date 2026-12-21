"""Right follower arm: grasped-log payload compensation (Claude, 2026-12-20).

What it does
------------
Adds  tau_payload = alpha * G_log(q)  to the right follower arm, where
  G_log(q)  = gravity torque of a nominal log (point mass, link7 frame) and
  alpha     = how much of that nominal weight the arm is carrying now.

alpha is learned online, only while the gripper is clamped on an object:
the part of the controller's P + tracking-assist torque that points along
G_log is integrated into alpha (one scalar = "log weight"), mainly from the
low-friction wrist joints. It drops fast when the gripper opens, when the
grip is lost, or when the arm moves up on its own (log gone). It is frozen
while leader commands are stale (network fault -> position hold keeps the
same support instead of letting the log sag).

Output goes into the existing additive torque input of
openarm_gravity_pd_node (force_feedback topic -> tau_haptic), which already
low-pass filters, clamps per joint, zeroes on timeout and is disabled during
ACT runs and saved-pose return. No C++ change, no gateway change.

The pure logic (PayloadCompensator) has no ROS dependency so it can be
simulated offline (sim_payload.py).
"""
from __future__ import annotations

import json
import math
import os
import time

# ---------------------------------------------------------------------------
# Right-arm kinematics (OpenArm v10, nominal URDF as run on the Jetson,
# exported 2026-12-17; the Python clone matched the controller's CAN tau_ff
# within 0.02 N*m on 2026-12-18).
KIN = {
    "base_xyz": [0.0, -0.031, 0.698],
    "base_rot": [[1.0, 0.0, 0.0],
                 [0.0, -3.673205103416066e-06, -0.9999999999932537],
                 [0.0, 0.9999999999932537, -3.673205103416066e-06]],
    "xyz": [[0.0, 0.0, 0.0625], [-0.0301, 0.0, 0.06], [0.0301, 0.0, 0.06625],
            [0.0, 0.0315, 0.15375], [0.0, -0.0315, 0.0955], [0.0375, 0.0, 0.1205],
            [-0.0375, 0.0, 0.0]],
    "rpy": [[0.0, 0.0, 0.0], [1.57079632679, 0.0, 0.0], [0.0, 0.0, 0.0], [0.0, 0.0, 0.0],
            [0.0, 0.0, 0.0], [0.0, 0.0, 0.0], [0.0, 0.0, 0.0]],
    "axis": [[0.0, 0.0, 1.0], [-1.0, 0.0, 0.0], [0.0, 0.0, 1.0], [0.0, 1.0, 0.0],
             [0.0, 0.0, 1.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]],
}
GRAVITY = 9.81
GRIPPER_OPEN_M = 0.044

DEFAULTS = {
    # nominal log: 850 g, centre of mass on the tool axis 356 mm from the
    # wrist centre (junior's geometry; J7 share matched CAN data 12-20 within 2%)
    "mass_kg": 0.85,
    "com_link7_m": [0.0, 0.0, 0.356],
    # must match the running controller (bimanual_follower.yaml right_kp, node
    # tracking-assist defaults); used only to read the missing support torque
    "kp": [30.0, 30.0, 15.0, 20.0, 8.0, 8.0, 30.0],   # 2026-12-21: right J7 Kp 30 (4340)
    "assist_kp": [20.0, 30.0, 20.0, 35.0, 12.0, 12.0, 25.0],
    "assist_max": [0.8, 1.5, 1.0, 1.5, 0.45, 0.45, 0.8],
    "assist_enabled": True,
    # estimation weights: wrist (DM4310, little friction) dominates; J1-J4
    # gearboxes showed ~1.7 N*m static friction while holding (12-20 data)
    "est_weight": [0.1, 0.1, 0.1, 0.25, 1.0, 1.0, 1.0],
    "gamma_up": 2.0,          # 1/s per unit missing fraction
    "gamma_down": 2.0,
    "gamma_fast_down": 8.0,   # arm above target (support took the weight)
    "fast_down_s": -0.08,
    "alpha_max": 1.3,
    "rise_rate_max": 2.5,     # alpha per second
    "fall_rate_max": 6.0,
    "release_rate": 25.0,     # gripper opening / grip lost / disabled
    "static_cmd_vel": 0.6,    # rad/s: alpha may only grow when quasi-static
    "static_vel": 0.8,
    "finger_min_mm": 4.0,     # clamped on an object, not closed on itself
    "finger_max_mm": 40.0,
    "grip_on_nm": 0.6,
    "grip_off_nm": 0.3,
    "grip_debounce_s": 0.10,
    "open_intent": 0.04,      # gripper command fraction opened since the grasp
    "drop_up_vel": 0.8,       # rad/s upward (along G_log) actual motion ...
    "drop_cmd_up_vel": 0.2,   # ... while the command is not moving up
    "drop_min_alpha": 0.3,
    "drop_max_err": 0.02,     # rad: only when the arm is not below its target
    "drop_cmd_quiet_s": 0.3,  # ... and the command has been still this long
    "drop_hold_s": 0.5,
    "stale_s": 0.15,
    "cap_nm": [7.5, 7.5, 5.0, 6.0, 3.0, 3.0, 5.0],   # 2026-12-21: J7 4340 -> 5.0
}


# ------------------------------- small 3-D math ------------------------------
def _mm(a, b):
    a0, a1, a2 = a
    b0, b1, b2 = b
    return [[a0[0] * b0[0] + a0[1] * b1[0] + a0[2] * b2[0], a0[0] * b0[1] + a0[1] * b1[1] + a0[2] * b2[1],
             a0[0] * b0[2] + a0[1] * b1[2] + a0[2] * b2[2]],
            [a1[0] * b0[0] + a1[1] * b1[0] + a1[2] * b2[0], a1[0] * b0[1] + a1[1] * b1[1] + a1[2] * b2[1],
             a1[0] * b0[2] + a1[1] * b1[2] + a1[2] * b2[2]],
            [a2[0] * b0[0] + a2[1] * b1[0] + a2[2] * b2[0], a2[0] * b0[1] + a2[1] * b1[1] + a2[2] * b2[1],
             a2[0] * b0[2] + a2[1] * b1[2] + a2[2] * b2[2]]]


def _mv(a, v):
    return [a[0][0] * v[0] + a[0][1] * v[1] + a[0][2] * v[2],
            a[1][0] * v[0] + a[1][1] * v[1] + a[1][2] * v[2],
            a[2][0] * v[0] + a[2][1] * v[1] + a[2][2] * v[2]]


def _rot(axis, ang):
    n = math.sqrt(axis[0] * axis[0] + axis[1] * axis[1] + axis[2] * axis[2])
    x, y, z = axis[0] / n, axis[1] / n, axis[2] / n
    c, s = math.cos(ang), math.sin(ang)
    C = 1.0 - c
    return [[c + x * x * C, x * y * C - z * s, x * z * C + y * s],
            [y * x * C + z * s, c + y * y * C, y * z * C - x * s],
            [z * x * C - y * s, z * y * C + x * s, c + z * z * C]]


def _rpy(r, p, y):
    return _mm(_rot([0, 0, 1], y), _mm(_rot([0, 1, 0], p), _rot([1, 0, 0], r)))


_FIXED = [_rpy(*r) for r in KIN["rpy"]]
_IDENT = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]
_IS_IDENT = [all(abs(_FIXED[i][a][b] - _IDENT[a][b]) < 1e-12 for a in range(3) for b in range(3)) for i in range(7)]


def log_gravity(q, mass, com):
    """Static torque (N*m) the motors must add to hold a point mass fixed in
    link7, same sign convention as KDL ChainDynParam::JntToGravity."""
    R = KIN["base_rot"]
    p = KIN["base_xyz"]
    pts, axes = [], []
    for i in range(7):
        d = _mv(R, KIN["xyz"][i])
        p = [p[0] + d[0], p[1] + d[1], p[2] + d[2]]
        if not _IS_IDENT[i]:
            R = _mm(R, _FIXED[i])
        axes.append(_mv(R, KIN["axis"][i]))
        pts.append(p)
        R = _mm(R, _rot(KIN["axis"][i], q[i]))
    c = _mv(R, com)
    cx, cy = p[0] + c[0], p[1] + c[1]
    fz = -GRAVITY * mass          # force m*g, only z component
    # torque_j = -(r x F).a_j with F=(0,0,fz): r x F = (ry*fz, -rx*fz, 0)
    return [-((cy - pts[j][1]) * fz * axes[j][0] - (cx - pts[j][0]) * fz * axes[j][1]) for j in range(7)]


def _clip(x, lo, hi):
    return lo if x < lo else hi if x > hi else x


# ------------------------------- pure logic ----------------------------------
class PayloadCompensator:
    """No ROS here. Call step() at the joint-state rate."""

    def __init__(self, cfg=None):
        self.cfg = dict(DEFAULTS)
        if cfg:
            self.cfg.update(cfg)
        self.alpha = 0.0
        self.t_prev = None
        self.hold_timer = 0.0
        self.holding = False
        self.grip_cmd_min = None
        self.open_latched = False
        self.drop_until = -1.0
        self.cmd = None
        self.cmd_t = None
        self.cmd_vel = [0.0] * 7
        self.cmd_quiet_since = None
        self.grip_cmd = None
        self.mode = "idle"
        self.last_s = 0.0
        self.events = []
        self.event_count = 0

    # leader-side target as published by the gateway (7 joints + gripper 0..1)
    def on_command(self, t, cmd7, grip_frac):
        if self.cmd is not None and self.cmd_t is not None and t > self.cmd_t:
            dt = t - self.cmd_t
            for j in range(7):
                v = (cmd7[j] - self.cmd[j]) / dt
                self.cmd_vel[j] += 0.2 * (v - self.cmd_vel[j])
        self.cmd = list(cmd7)
        self.cmd_t = t
        if max(abs(v) for v in self.cmd_vel) > 0.3:
            self.cmd_quiet_since = None
        elif self.cmd_quiet_since is None:
            self.cmd_quiet_since = t
        self.grip_cmd = grip_frac

    def _event(self, t, what):
        self.event_count += 1
        self.events.append((t, what))
        if len(self.events) > 50:
            del self.events[:-20]

    def step(self, t, q, dq, finger_m, grip_nm, enabled=True):
        c = self.cfg
        dt = 0.0 if self.t_prev is None else _clip(t - self.t_prev, 0.0, 0.02)
        self.t_prev = t
        L = log_gravity(q, c["mass_kg"], c["com_link7_m"])

        # ---- grasp gate (debounced) ----
        finger_mm = 1000.0 * finger_m
        thr = c["grip_off_nm"] if self.holding else c["grip_on_nm"]
        raw = (c["finger_min_mm"] <= finger_mm <= c["finger_max_mm"]) and grip_nm > thr
        if raw:
            self.hold_timer += dt
        else:
            self.hold_timer = 0.0
        was = self.holding
        self.holding = raw and (was or self.hold_timer >= c["grip_debounce_s"])
        if self.holding and not was:
            self.grip_cmd_min = getattr(self, "grip_cmd", None)
            self.open_latched = False
            self._event(t, "grasp")
        if was and not self.holding:
            self._event(t, "grip_lost")

        fresh = self.cmd_t is not None and (t - self.cmd_t) < c["stale_s"]
        gcmd = getattr(self, "grip_cmd", None)
        if self.holding and gcmd is not None:
            if self.grip_cmd_min is None or gcmd < self.grip_cmd_min:
                self.grip_cmd_min = gcmd
            if gcmd > self.grip_cmd_min + c["open_intent"]:
                if not self.open_latched:
                    self._event(t, "open_intent")
                self.open_latched = True
            elif self.open_latched and gcmd < self.grip_cmd_min + 0.5 * c["open_intent"]:
                self.open_latched = False

        # ---- drop: arm moves up on its own while compensating ----
        quiet = self.cmd_quiet_since is not None and t - self.cmd_quiet_since >= c["drop_cmd_quiet_s"]
        if self.alpha > c["drop_min_alpha"] and t >= self.drop_until and quiet:
            for j in (6, 5, 3):
                if abs(L[j]) < 0.3:
                    continue
                sgn = 1.0 if L[j] > 0 else -1.0
                below = sgn * (self.cmd[j] - q[j]) if self.cmd is not None else 0.0
                if (sgn * dq[j] > c["drop_up_vel"] and sgn * self.cmd_vel[j] < c["drop_cmd_up_vel"]
                        and below < c["drop_max_err"]):
                    self.drop_until = t + c["drop_hold_s"]
                    self._event(t, f"drop_J{j + 1}")
                    break

        # ---- alpha update ----
        release = (not enabled) or (not self.holding) or self.open_latched or t < self.drop_until
        s = 0.0
        if release:
            self.alpha = max(0.0, self.alpha - c["release_rate"] * dt)
            self.mode = "release" if self.alpha > 0 else ("idle" if not self.holding else "hold-off")
        elif not fresh:
            self.mode = "frozen"            # network fault: keep the same support
        else:
            num = den = 0.0
            for j in range(7):
                e = self.cmd[j] - q[j]
                r = c["kp"][j] * e
                if c["assist_enabled"]:
                    r += _clip(c["assist_kp"][j] * e, -c["assist_max"][j], c["assist_max"][j])
                w = c["est_weight"][j]
                num += w * L[j] * r
                den += w * L[j] * L[j]
            s = num / den if den > 1e-4 else 0.0
            static = (max(abs(v) for v in self.cmd_vel) < c["static_cmd_vel"]
                      and max(abs(v) for v in dq) < c["static_vel"])
            if s >= 0.0:
                rate = c["gamma_up"] * s if static else 0.0
            else:
                rate = (c["gamma_fast_down"] if s < c["fast_down_s"] else c["gamma_down"]) * s
            rate = _clip(rate, -c["fall_rate_max"], c["rise_rate_max"])
            self.alpha = _clip(self.alpha + rate * dt, 0.0, c["alpha_max"])
            self.mode = "learn" if static else "track"
        self.last_s = s
        tau = [_clip(self.alpha * L[j], -c["cap_nm"][j], c["cap_nm"][j]) for j in range(7)]
        return tau, L


# ------------------------------- ROS node ------------------------------------
HOME = os.path.expanduser("~/openarm_payload_comp")
RIGHT = [f"openarm_right_joint{i}" for i in range(1, 8)]
FINGER = "openarm_right_finger_joint1"


class _Logger:
    """Small CSV log: 20 Hz while compensating + events; 20 MB/day, 14 days."""

    def __init__(self, folder):
        self.folder = os.path.join(folder, "logs")
        os.makedirs(self.folder, exist_ok=True)
        self.day = None
        self.f = None
        self.size = 0
        self.last = 0.0
        self._prune()

    def _prune(self):
        cutoff = time.time() - 14 * 86400
        for n in os.listdir(self.folder):
            p = os.path.join(self.folder, n)
            try:
                if os.path.getmtime(p) < cutoff:
                    os.remove(p)
            except OSError:
                pass

    def write(self, line, force=False):
        now = time.time()
        if not force and now - self.last < 0.05:
            return
        self.last = now
        day = time.strftime("%Y%m%d")
        if day != self.day:
            if self.f:
                self.f.close()
            self.day = day
            path = os.path.join(self.folder, day + ".csv")
            self.f = open(path, "a", buffering=1)
            self.size = os.path.getsize(path)
            if self.size == 0:
                self.f.write("time,mode,enabled,holding,alpha,s,finger_mm,grip_nm,"
                             + ",".join(f"e{j}" for j in range(1, 8)) + ","
                             + ",".join(f"tau{j}" for j in range(1, 8)) + ",event\n")
            self._prune()
        if self.size > 20 * 1024 * 1024:
            return
        self.f.write(line + "\n")
        self.size += len(line) + 1


def main(args=None):
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
    from sensor_msgs.msg import JointState

    os.makedirs(HOME, exist_ok=True)
    cfg_path = os.path.join(HOME, "config.json")
    cfg = {}
    if os.path.exists(cfg_path):
        with open(cfg_path) as f:
            cfg = json.load(f)
    enable_path = os.path.join(HOME, "ENABLE")    # apply torque
    shadow_path = os.path.join(HOME, "SHADOW")    # compute + log only, publish zeros

    class PayloadNode(Node):
        def __init__(self):
            super().__init__("right_payload_comp")
            self.comp = PayloadCompensator(cfg)
            self.log = _Logger(HOME)
            self.enabled = os.path.exists(enable_path)
            self.shadow = os.path.exists(shadow_path)
            self.flags_checked = 0.0
            self.status_t = 0.0
            self.seen_events = 0
            qos = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=1,
                             reliability=ReliabilityPolicy.RELIABLE)
            self.pub = self.create_publisher(JointState, "/follower/right_arm/payload_torque", qos)
            self.create_subscription(JointState, "/follower/right_arm/joint_command", self.on_cmd, qos)
            self.create_subscription(JointState, "/follower/joint_states", self.on_state, 10)
            self.idx = None
            self.get_logger().info(
                f"payload comp ready: mass {self.comp.cfg['mass_kg']} kg com {self.comp.cfg['com_link7_m']}"
                f" enabled={self.enabled} shadow={self.shadow} (flags in {HOME})")
            self._mark(f"start enabled={int(self.enabled)} shadow={int(self.shadow)} cfg={json.dumps(cfg)}")

        def _mark(self, text):
            self.log.write(f"{time.strftime('%F %T')},{text.replace(',', ';')}", True)

        def on_cmd(self, msg):
            if len(msg.position) < 8:
                return
            self.comp.on_command(time.monotonic(), list(msg.position[:7]), float(msg.position[7]))

        def on_state(self, msg):
            now = time.monotonic()
            if now - self.flags_checked > 0.5:
                en, sh = os.path.exists(enable_path), os.path.exists(shadow_path)
                if (en, sh) != (self.enabled, self.shadow):
                    if en and not self.enabled:
                        self.comp.alpha = 0.0     # shadow alpha has no feedback; learn from zero
                    self.get_logger().info(f"payload comp enabled={en} shadow={sh}")
                    self._mark(f"flags enabled={int(en)} shadow={int(sh)}")
                self.enabled, self.shadow = en, sh
                self.flags_checked = now
            if self.idx is None:
                try:
                    self.idx = [msg.name.index(n) for n in RIGHT] + [msg.name.index(FINGER)]
                except ValueError:
                    return
            ix = self.idx
            if max(ix) >= min(len(msg.position), len(msg.velocity), len(msg.effort)):
                return
            q = [msg.position[i] for i in ix[:7]]
            dq = [msg.velocity[i] for i in ix[:7]]
            finger = msg.position[ix[7]]
            grip = msg.effort[ix[7]]
            if not all(math.isfinite(v) for v in q + dq + [finger, grip]):
                return
            c = self.comp
            tau, _ = c.step(now, q, dq, finger, grip, self.enabled or self.shadow)
            applied = tau if self.enabled else [0.0] * 7
            out = JointState()
            out.header.stamp = msg.header.stamp
            out.name = list(RIGHT)
            out.effort = [float(v) for v in applied]
            self.pub.publish(out)
            ev = ""
            if c.event_count != self.seen_events:
                k = min(c.event_count - self.seen_events, len(c.events))
                ev = " ".join(w for _, w in c.events[-k:])
                self.seen_events = c.event_count
            if ev or ((self.enabled or self.shadow) and (c.alpha > 0 or c.holding)):
                e = [(c.cmd[j] - q[j]) * 57.29578 if c.cmd else 0.0 for j in range(7)]
                tag = c.mode if self.enabled else "shadow-" + c.mode
                self.log.write(
                    f"{time.strftime('%F %T')}.{int((time.time() % 1) * 1000):03d},{tag},{int(self.enabled)},"
                    f"{int(c.holding)},{c.alpha:.3f},{c.last_s:.3f},{finger * 1000:.1f},{grip:.2f},"
                    + ",".join(f"{v:.2f}" for v in e) + "," + ",".join(f"{v:.2f}" for v in applied) + f",{ev}",
                    force=bool(ev))
            if now - self.status_t > 0.2:
                self.status_t = now
                st = {"t": time.time(), "enabled": self.enabled, "shadow": self.shadow, "mode": c.mode,
                      "holding": c.holding, "alpha": round(c.alpha, 3),
                      "est_kg": round(c.alpha * c.cfg["mass_kg"], 3), "s": round(c.last_s, 3),
                      "finger_mm": round(finger * 1000, 1), "grip_nm": round(grip, 2),
                      "tau_applied": [round(v, 2) for v in applied], "events": c.events[-5:]}
                tmp = "/tmp/openarm_payload_comp.json.tmp"
                try:
                    with open(tmp, "w") as f:
                        json.dump(st, f)
                    os.replace(tmp, "/tmp/openarm_payload_comp.json")
                except OSError:
                    pass

    rclpy.init(args=args)
    node = PayloadNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, Exception) as exc:  # noqa: BLE001
        if not isinstance(exc, KeyboardInterrupt):
            node.get_logger().error(f"payload comp stopped: {exc!r}")
    finally:
        try:
            node.destroy_node()
            rclpy.try_shutdown()
        except Exception:  # noqa: BLE001
            pass
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
