"""Per-arm collection control. No ROS/CAN access; all motion requires a live gate.

Holds preserve applied targets (including contact preload). Saved poses contain
both the applied target and the measured equilibrium. Return is a slow joint
trajectory, not a collision-aware Cartesian planner.
"""
import json
import math
import os
from pathlib import Path
import time
import uuid
from typing import NamedTuple
from . import calibration_return
from .standard_home import StandardHome, at_saved_command
from remote_teleop_protocol.protocol import decode_collection_ack, PacketError, COLLECTION_ACK_STATIC_HOLD_CAPABLE


# Match the right-arm xacro/controller J2 +pi/2 offset.
LIMITS = [(-1.396263, 3.490659), (-1.745329+math.pi/2, 1.745329+math.pi/2),
          (-1.570796, 1.570796), (0.0, 2.443461), (-1.570796, 1.570796),
          (-0.785398, 0.785398), (-1.570796, 1.570796), (-1.0472, 0.0)]
COMMANDS = calibration_return.COMMANDS | {"left_home", "right_home", "left_home_stop", "right_home_stop", "left_lock", "left_follow", "left_align_follow", "left_align_pause",
            "left_lock_both", "left_hold_release",
            "left_master_align", "left_master_pause", "left_save", "left_return", "right_save", "right_return", "resume_after_saved_return",
            "right_pause", "right_follow", "right_master_align", "right_master_pause", "collection_begin", "collection_end"}
# Saved-pose return only. Startup homing and normal FOLLOW limits are separate.
# Quintic smoothstep has peak derivative 1.875; both arms share a duration
# calculated from these peak velocity bounds (gripper speed is unchanged).
HELD_RECORDING_POSE_TOLERANCE_RAD = .10
RETURN_SPEED_RAD_S = (0.20,) * 7 + (0.25,)
# Left v10 URDF offsets differ from the right arm: J1 -2.094396,
# J2 -pi/2. Remaining arm limits and the motor-space gripper range match.
LEFT_LIMITS = [(-1.396263-2.094396, 3.490659-2.094396),
               (-1.745329-math.pi/2, 1.745329-math.pi/2), *LIMITS[2:]]
LEFT_ALIGN_SPEED_RAD_S = (0.10,) * 7 + (0.15,)
RIGHT_MASTER_ALIGN_SPEED_RAD_S = (0.10,) * 7 + (0.15,)
LEFT_ALIGN_MAX_LEADER_DRIFT_RAD = 0.10
LEFT_ALIGN_MAX_TRACKING_ERROR_RAD = 0.20
LEFT_ALIGN_TOLERANCE_RAD = 0.06


def pose(values):
    result = tuple(float(v) for v in values)
    if len(result) != 8 or not all(math.isfinite(v) for v in result):
        raise ValueError("姿态必须包含 8 个有限数值")
    return result


def distance(a, b):
    return max(abs(x-y) for x, y in zip(a, b))


class HeldSample(NamedTuple):
    target: tuple
    measured: tuple
    since: float
    last: float


class CollectionMotion:
    def __init__(self, path):
        self.saved_return_timeout = None
        self.standard_home = StandardHome(self)
        self.calibration = calibration_return.CalibrationReturn(self)
        self.path = Path(path)
        self.left = self.right = None
        self.returning = False
        self.leader_target = None
        self.phase = "idle"
        self.resume_on_release = True
        self.right_servo_release_pending = False
        self.right_servo_release_detail = {}
        self.right_servo_free_since = None
        self.leader_now = None
        self.leader_speed = 0.0
        self.left_leader_speed = 0.0
        self.left_path = self.path.with_name("left-start-pose.json")
        self.note = ""
        self.recording = None
        self.held_samples = {}
        self.reached_since = None
        self.return_detail = {}
        self.transition = {"left": None, "right": None}
        self.last_update = None
        self.left_align_active = False
        self.left_align_phase = "idle"
        self.left_align_detail = {}
        self.collection_ack = 0
        self.left_master_target = None
        self.left_static_hold = False
        self.left_static_phase = "idle"
        self.left_static_started = 0.0
        self.left_static_free_since = None
        self.left_master_align_active = False
        self.left_master_align_phase = "idle"
        self.left_master_align_detail = {}
        self.left_master_pause_requested = False
        self.right_master_align_active = False
        self.right_master_align_phase = "idle"
        self.right_master_align_detail = {}
        self.right_master_pause_requested = False
        self.saved = self._read_saved(self.path, "right")
        self.saved_left = self._read_saved(self.left_path, "left")

    def _read_saved(self, path, side):
        try:
            data = json.loads(path.read_text())
            self.validate_saved(data, side)
            return data
        except FileNotFoundError:
            pass
        except (OSError, ValueError, KeyError, TypeError, OverflowError) as exc:
            self.note = f"{path.name} 起始位文件不可用，请重新保存：{exc}"
        return None

    @staticmethod
    def validate_saved(data, side="right"):
        if not isinstance(data, dict) or data.get("schema_version") != 2:
            raise ValueError("起始位版本不匹配")
        if data.get("robot") != f"OpenArm-v10-{side}":
            raise ValueError("起始位机械臂型号/左右角色不匹配")
        limits = LEFT_LIMITS if side == "left" else LIMITS
        for field in ("target", "actual", "leader"):
            q = pose(data[field])
            if any(v < low - 0.01 or v > high + 0.01 for v, (low, high) in zip(q, limits)):
                raise ValueError("起始位超出 v10 关节限位")
        if distance(data["target"][:7], data["actual"][:7]) > 0.20:
            raise ValueError("起始位跟踪误差过大")
        if distance(data["leader"], data["target"]) > 0.06:
            raise ValueError("保存时主从目标未对齐，请静止后重新保存")

    @property
    def flags(self):
        return ((1 if self.left is not None else 0) | (2 if self.right is not None else 0)
                | (4 if self.leader_target is not None else 0)
                | (8 if self.left_master_target is not None else 0)
                | (16 if self.left_static_hold else 0))

    def _static_hold_confirmed(self):
        return (self.left_static_hold and self.left_static_phase == "held"
                and self._collection_modes()[1] == 1
                and bool(self.collection_ack & COLLECTION_ACK_STATIC_HOLD_CAPABLE))

    def _left_safe_for_right(self):
        return ((self.left_static_phase == "idle" and self._collection_modes()[1] in (None, 0))
                or self._static_hold_confirmed())

    def _update_static_hold(self, now):
        ack = self._collection_modes()[1]
        if self.left_static_phase == "preparing":
            if ack == 1:
                self.left_static_phase = "held"
                self.note = "左主臂、左从臂及夹爪均已进入电机保持"
            elif ack != 0 or now-self.left_static_started > 2.0:
                self.left_static_phase = "failed"
                self.note = "左主臂保持未确认；从臂保持，请检查并显式解除主臂保持"
        elif self.left_static_phase == "held" and not self._static_hold_confirmed():
            self.left_static_phase = "failed"
            self.note = "左主臂保持确认丢失；请检查，不能自动恢复"
        elif self.left_static_phase == "releasing":
            if ack == 0:
                if self.left_static_free_since is None:
                    self.left_static_free_since = now
                if now-self.left_static_free_since >= .1:
                    self.left_static_phase = "idle"
                    self.note = "左主臂保持已解除；左从臂及夹爪继续保持，请对齐后恢复跟随"
            else:
                self.left_static_free_since = None

    @property
    def leader_servo_target(self):
        return self.left_master_target if self.left_master_target is not None else self.leader_target

    def _collection_modes(self):
        try:
            return decode_collection_ack(self.collection_ack)
        except (PacketError, TypeError):
            return 3, None  # Never turn an unknown peer into an idle servo.

    def mark_saved_return_timeout(self, side):
        self.saved_return_timeout = {"side": side, "id": uuid.uuid4().hex}

    def interrupt(self, actual, reason):
        if self.calibration.active:
            self.calibration.finish("stopped", reason, self.last_update or 0.)
        self.saved_return_timeout = None
        self.standard_home.fail(reason)
        if self.left_static_phase in {"preparing", "held"}:
            self.left_static_phase = "failed"
            self.note = reason + "；左主臂保持不可确认，需显式解除；从臂继续保持"
        if self.right_master_align_active and self.right_master_align_phase != "failed":
            self._fail_right_master(reason + "；右主臂轨迹已停止，从臂继续保持", self.leader_now)
        if self.left_master_align_active and self.left_master_align_phase != "failed":
            self._fail_left_master(reason + "；左主臂轨迹已停止，从臂继续保持", self.leader_now)
        if self.left_align_active:
            self._stop_left_alignment("failed", reason + "；左从臂停止对齐并保持，不会自动继续")
        if self.right_servo_release_pending:
            # Withdrawal was explicitly requested. Never turn a failed release
            # into a fresh servo target, or relatch either follower's pose.
            self.right_servo_release_pending = False
            self.returning = False
            self.phase = "hold"
            self.right_servo_free_since = None
            self.note = reason + "；右从臂保持，右主臂解除尚未确认，请显式重试"
            self.right_servo_release_detail["message"] = self.note
        elif self.returning:
            # right_return seeds this from the last applied target; each
            # successful trajectory step replaces it with the target returned
            # for publication. Preserve that preload on interruption, including
            # a healthy transport reporting a failed leader servo ACK.
            if self.right is None:
                self.right = pose(actual[8:16])
            if self.leader_now is not None:
                self.leader_target = pose(self.leader_now[8:16])
            self.returning = False
            self.phase = "hold"
            self.note = reason + "；右主从臂停止回位并保持，不会自动继续"
        home = self.standard_home
        if home.phase == "completed" and home.bounded_residual and self.transition[home.side] is not None:
            setattr(self, home.side, tuple(self.transition[home.side]))
            home.hold_for_alignment(reason + "，已中止低速衔接")
        self.transition = {"left": None, "right": None}

    def _sample_held_pose(self, side, offset, actual, now):
        held = getattr(self, side)
        if (held is None or self.standard_home.busy or self.returning or self.left_align_active
                or self.left_master_align_active or self.right_master_align_active
                or self.right_servo_release_pending or any(self.transition.values())):
            self.held_samples.pop(side, None)
            return
        previous = self.held_samples.get(side)
        if previous and previous.target == held and 0 <= now - previous.last < .04:
            return
        measured = tuple(actual[offset:offset+8])
        if len(measured) != 8 or not all(math.isfinite(v) for v in measured):
            self.held_samples.pop(side, None)
            return
        if (not previous or previous.target != held or not 0 < now - previous.last < .10
                or distance(measured, previous.measured) > .015):
            self.held_samples[side] = HeldSample(tuple(held), measured, now, now)
        else:
            self.held_samples[side] = previous._replace(last=now)

    def _held_recording_ready(self, side, actual, now):
        sample = self.held_samples.get(side)
        saved = self.saved if side == 'right' else self.saved_left
        held = getattr(self, side)
        if (not sample or not saved or sample.target != held or now is None
                or not 0 <= now - sample.last < .10 or sample.last - sample.since < .5
                or self.returning or self.standard_home.busy or self.right_servo_release_pending
                or self.left_align_active or self.left_master_align_active or self.right_master_align_active
                or any(self.transition.values()) or not self._left_safe_for_right()
                or self._collection_modes()[0] not in (0, 1)):
            return False
        measured = tuple(actual[:8] if side == 'left' else actual[8:16])
        return (len(measured) == 8 and all(math.isfinite(v) for v in measured)
                and distance(measured, sample.measured) <= .015 and distance(measured, held) <= .20
                and distance(measured, saved['actual']) <= HELD_RECORDING_POSE_TOLERANCE_RAD)

    def status(self, actual, leader):
        right_ack, left_ack = self._collection_modes()
        return {
            "standard_home_supported": True,
            "calibration_return": self.calibration.status(),
            "standard_home": self.standard_home.status(),
            "independent_log_recording_supported": True,
            "split_log_tasks_supported": True,
            "held_recording_ready": {side: self._held_recording_ready(side, actual, self.last_update)
                                     for side in ("left", "right")},
            "left_mode": "HOLD" if self.left is not None else "FOLLOW",
            "left_static_hold_supported": bool(self.collection_ack & COLLECTION_ACK_STATIC_HOLD_CAPABLE),
            "left_static_hold_requested": self.left_static_hold,
            "left_static_hold_phase": self.left_static_phase,
            "left_static_hold_confirmed": self._static_hold_confirmed(),
            "right_mode": "RETURNING" if self.returning else "HOLD" if self.right is not None else "FOLLOW",
            "saved_left": self.saved_left,
            "saved_return_timeout": self.saved_return_timeout,
            "saved": self.saved, "note": self.note, "recording": self.recording,
            "return_phase": self.phase,
            "return_detail": self.return_detail,
            "right_pause_release_supported": True,
            "right_servo_release_pending": self.right_servo_release_pending,
            "right_servo_release_required": (self.right is not None and not self.returning
                and not self.right_master_align_active
                and (self.leader_target is not None or right_ack in (1, 2))),
            "right_servo_release_detail": dict(self.right_servo_release_detail),
            "transitioning_arms": [side for side, value in self.transition.items() if value is not None],
            "left_alignment_error_rad": distance(leader[:8], self.left) if self.left else 0.0,
            "right_alignment_error_rad": distance(leader[8:16], self.right) if self.right else 0.0,
            "right_ready_error_rad": distance(actual[8:15], self.saved["actual"][:7]) if self.saved else None,
            "left_align_supported": True,
            "left_align_active": self.left_align_active,
            "left_align_phase": self.left_align_phase,
            "left_align_detail": dict(self.left_align_detail),
            "right_master_align_with_left_follow": True,
            "right_master_align_supported": left_ack is not None and right_ack in (0, 1, 2),
            "right_master_align_active": self.right_master_align_active,
            "right_master_align_phase": self.right_master_align_phase,
            "right_master_align_detail": {**self.right_master_align_detail,
                "leader_ack": self.collection_ack, "leader_left_mode": left_ack,
                "leader_right_mode": right_ack,
                "servo_released": right_ack == 0 and self.leader_target is None and not self.right_master_align_active},
            "left_master_align_supported": left_ack is not None,
            "left_master_align_active": self.left_master_align_active,
            "left_master_align_phase": self.left_master_align_phase,
            "left_master_align_detail": {**self.left_master_align_detail,
                "leader_ack": self.collection_ack, "leader_left_mode": left_ack,
                "leader_right_mode": right_ack,
                "servo_released": left_ack == 0 and self.left_master_target is None and not self.left_master_align_active},
        }

    def _stop_left_alignment(self, phase, message):
        # self.left is the last commanded target, including any contact preload.
        # Never relatch a drifting measurement or resume an interrupted path.
        self.left_align_active = False
        self.left_align_phase = phase
        self.transition["left"] = None
        self.left_align_detail = {**self.left_align_detail, "message": message}

    def _start_left_alignment(self, actual, applied, leader, now):
        if self.left is None:
            raise ValueError("请先保持左臂及夹爪，再开始低速对齐")
        if self.returning or any(self.transition.values()):
            raise ValueError("运动切换未完成，不能开始左臂对齐")
        start, goal, measured = pose(applied[:8]), pose(leader[:8]), pose(actual[:8])
        for label, values in (("当前目标", start), ("主臂目标", goal)):
            for index, (value, (low, high)) in enumerate(zip(values, LEFT_LIMITS)):
                if value < low-1e-6 or value > high+1e-6:
                    axis = f"J{index+1}" if index < 7 else "夹爪"
                    raise ValueError(f"左臂{label}{axis}超出 v10 左臂限位")
        if distance(start, measured) > LEFT_ALIGN_MAX_TRACKING_ERROR_RAD:
            raise ValueError("左从臂当前目标与实测偏差超过 0.20 rad，不能开始对齐")
        self.left_align_start, self.left_align_goal = start, goal
        self.left_align_duration = max(2.0, 1.875 * max(
            abs(a-b)/speed for a, b, speed in zip(start, goal, LEFT_ALIGN_SPEED_RAD_S)))
        self.left_align_started = self.left_align_last_tick = now
        self.left_align_elapsed = 0.0
        self.left_align_reached_since = None
        self.left_align_stable_s = 0.0
        self.left = start
        self.left_align_active = True
        self.left_align_phase = "aligning"
        self.left_align_detail = {
            "message": "左从臂及夹爪正低速对齐固定主臂目标；请保持左主臂和夹爪静止",
            "goal_rad": list(goal), "start_rad": list(start),
            "elapsed_s": 0.0, "duration_s": self.left_align_duration, "progress": 0.0,
            "leader_error_rad": 0.0, "follower_error_rad": distance(start, measured),
            "speed_limits_rad_s": list(LEFT_ALIGN_SPEED_RAD_S),
        }

    def _update_left_alignment(self, actual, leader, now):
        try:
            measured, master = pose(actual[:8]), pose(leader[:8])
        except (TypeError, ValueError):
            self._stop_left_alignment("failed", "左臂反馈包含无效数值；已停止对齐并保持")
            return
        dt = min(0.02, max(0.0, now-self.left_align_last_tick))
        self.left_align_last_tick = now
        elapsed = self.left_align_elapsed + dt
        fraction = min(1.0, elapsed/self.left_align_duration)
        blend = 10*fraction**3-15*fraction**4+6*fraction**5
        candidate = tuple(a+blend*(b-a) for a, b in zip(self.left_align_start, self.left_align_goal))
        errors = [abs(a-b) for a, b in zip(candidate, measured)]
        leader_error = distance(master, self.left_align_goal)
        worst = max(range(8), key=errors.__getitem__)
        axis = f"J{worst+1}" if worst < 7 else "夹爪"
        self.left_align_detail.update(
            elapsed_s=elapsed, duration_s=self.left_align_duration, progress=fraction,
            leader_error_rad=leader_error, follower_error_rad=errors[worst],
            follower_goal_error_rad=distance(measured, self.left_align_goal), worst_axis=axis)
        failure = None
        if leader_error > LEFT_ALIGN_MAX_LEADER_DRIFT_RAD:
            failure = f"左主臂或夹爪已移离固定目标 {leader_error:.3f} rad（上限 0.10）"
        elif errors[worst] > LEFT_ALIGN_MAX_TRACKING_ERROR_RAD:
            failure = f"左从臂{axis}跟踪偏差 {errors[worst]:.3f} rad（上限 0.20）"
        elif now-self.left_align_started > self.left_align_duration+8.0:
            failure = "左臂对齐到位超时，未满足稳定对齐"
        if failure:
            self._stop_left_alignment("failed", failure + "；已停止并保持，不会自动继续")
            return
        self.left_align_elapsed = elapsed
        self.left = candidate
        self.left_align_phase = "settling" if fraction >= 1.0 else "aligning"
        reached = (fraction >= 1.0 and leader_error <= LEFT_ALIGN_TOLERANCE_RAD
                   and distance(measured, self.left_align_goal) <= LEFT_ALIGN_TOLERANCE_RAD)
        if reached:
            if self.left_align_reached_since is None:
                self.left_align_reached_since = now
            self.left_align_stable_s += dt
            self.left_align_detail["message"] = "左臂及夹爪已到达固定目标，正在确认稳定对齐"
            if self.left_align_stable_s >= 0.5:
                self.left_align_active = False
                self.left_align_phase = "completed"
                self.transition["left"] = list(candidate)
                self.left = None
                self.left_align_detail["message"] = "左臂及夹爪已稳定对齐，正在平滑恢复跟随"
        else:
            self.left_align_reached_since = None
            self.left_align_stable_s = 0.0

    def _fail_left_master(self, message, leader):
        # Once a path fails it can only hold or release, never resume motion.
        if self.left_master_target is not None:
            try:
                self.left_master_target = pose(leader[:8])
            except (TypeError, ValueError):
                pass  # Preserve the last finite target; local watchdog holds.
        self.left_master_align_phase = "failed"
        # Even a cached ACK=0 is insufficient after an interrupted handshake.
        # An explicit pause must withdraw the target and observe fresh free ACKs.
        self.left_master_align_active = True
        self.left_master_align_detail.update(message=message, failure_reason=message)

    def _left_master_release(self, now, result):
        self.left_master_target = None  # Explicit withdrawal; receiver sends empty release.
        self.left_master_align_active = True
        self.left_master_align_phase = "releasing"
        self.left_master_release_result = result
        self.left_master_phase_started = self.left_master_last_tick = now
        self.left_master_free_s = 0.0
        self.left_master_align_detail["message"] = "等待左主臂解除伺服；左从臂和夹爪继续保持"

    def _pause_left_master(self, applied, leader, now, healthy):
        if self.left_master_pause_requested and self.left_master_align_phase in {"stopping", "releasing"}:
            return
        if (not self.left_master_align_active and self.left_master_align_phase != "completed"
                and self._collection_modes()[1] not in (1, 2)):
            return
        if self.left is None:
            # A queued stop may arrive after follow has resumed. Latch exactly
            # the newest applied command rather than the old alignment goal.
            self.left = pose(applied[:8])
            self.transition["left"] = None
        self.left_master_pause_requested = True
        if self.left_master_align_phase == "releasing":
            self.left_master_release_result = "paused"
            return  # Keep the withdrawal/free-ACK timer already in progress.
        if not healthy:
            self._fail_left_master("停止已请求；等待新鲜控制状态以确认左主臂安全释放", leader)
            self.left_master_align_active = True
            return
        right_ack, left_ack = self._collection_modes()
        if left_ack is None:
            self._fail_left_master("左主臂伺服能力/状态未知；从臂保持，不能确认释放", leader)
            self.left_master_align_active = True
        elif left_ack in (0, 2) or self.left_master_target is None:
            self._left_master_release(now, "paused")
        else:
            self.left_master_target = pose(leader[:8])
            self.left_master_align_active = True
            self.left_master_align_phase = "stopping"
            self.left_master_phase_started = self.left_master_last_tick = now
            self.left_master_stable_s = 0.0
            self.left_master_align_detail["message"] = "左主臂停止在当前姿态，正在解除伺服；从臂继续保持"

    def _start_left_master(self, actual, leader, now):
        right_ack, left_ack = self._collection_modes()
        if left_ack is None:
            raise ValueError("当前左主臂控制器未提供左伺服能力及模式反馈")
        if left_ack != 0:
            raise ValueError("左主臂伺服或故障尚未释放，请先明确停止左主臂对齐")
        if self.left is None:
            raise ValueError("请先保持左从臂及夹爪")
        if (self.returning or self.leader_target is not None or self.left_align_active
                or any(self.transition.values()) or right_ack != 0):
            raise ValueError("已有回位、伺服或跟随切换；请先完成或停止")
        goal, master, measured = pose(self.left), pose(leader[:8]), pose(actual[:8])
        for label, values in (("从臂保持目标", goal), ("主臂当前位置", master)):
            if any(v < lo-1e-6 or v > hi+1e-6 for v, (lo, hi) in zip(values, LEFT_LIMITS)):
                raise ValueError(f"左{label}超出左臂及夹爪限位")
        self.left_master_goal = goal
        self.left_master_follower_start = measured
        self.left_master_target = None
        self.left_master_align_active = True
        self.left_master_align_phase = "resetting"
        self.left_master_phase_started = self.left_master_last_tick = now
        self.left_master_free_s = 0.0
        self.left_master_pause_requested = False
        self.left_master_align_detail = {"message": "确认左主臂伺服已释放；左从臂及夹爪保持目标不变",
            "goal_rad": list(goal), "progress": 0.0}

    def _update_left_master(self, actual, requested, leader, now):
        right_ack, left_ack = self._collection_modes()
        phase = self.left_master_align_phase
        if phase == "failed":
            if self.left_master_pause_requested:
                self._pause_left_master(requested, leader, now, True)
            return
        if left_ack is None:
            self._fail_left_master("左主臂模式反馈/能力丢失；轨迹停止，从臂保持", leader)
            return
        try:
            master, measured = pose(leader[:8]), pose(actual[:8])
        except (TypeError, ValueError):
            self._fail_left_master("左主从反馈包含非有限值；轨迹停止，从臂保持", leader)
            return
        dt = min(.02, max(0., now-self.left_master_last_tick))
        self.left_master_last_tick = now
        follower_drift = distance(measured, getattr(self, "left_master_follower_start", measured))
        self.left_master_align_detail["follower_drift_rad"] = follower_drift
        if phase == "releasing":
            if self.left_master_release_result == "completed" and follower_drift > .10:
                self.left_master_release_result = "failed"
                self.left_master_align_detail["failure_reason"] = "释放期间左从臂或夹爪发生显著位移"
            self.left_master_free_s = self.left_master_free_s+dt if left_ack == 0 else 0.0
            if self.left_master_free_s >= .1:
                result = self.left_master_release_result
                self.left_master_align_active = False
                self.left_master_pause_requested = False
                if result == "completed" and right_ack == 0 and distance(master, self.left) <= .06:
                    self.transition["left"] = list(self.left)
                    self.left = None
                    self.left_align_phase = "idle"; self.left_align_detail = {}
                    self.left_master_align_phase = "completed"
                    self.left_master_align_detail["message"] = "左主臂及夹爪已对齐并释放伺服，正在恢复跟随"
                elif result == "paused":
                    self.left_master_align_phase = "paused"
                    self.left_master_align_detail["message"] = "左主臂伺服已释放；左从臂及夹爪继续保持"
                else:
                    self.left_master_align_phase = "failed"
                    reason = self.left_master_align_detail.get("failure_reason", "未满足最终对齐门槛")
                    self.left_master_align_detail["message"] = f"左主臂已释放；{reason}；从臂保持，请重新对齐"
            elif now-self.left_master_phase_started > 2.0:
                # Keep explicit release pending; never reacquire an old target.
                self.left_master_align_detail["message"] = "尚未确认左主臂伺服释放；从臂保持，继续等待或检查控制状态"
            return
        if right_ack != 0:
            self._fail_left_master("右主臂伺服状态冲突；左轨迹停止，从臂保持", leader)
            return
        if phase not in {"stopping"} and follower_drift > .10:
            self._fail_left_master("左从臂或夹爪在保持期间发生显著位移；轨迹停止，从臂保持", leader)
            return
        if phase == "resetting":
            self.left_master_free_s = self.left_master_free_s+dt if left_ack == 0 else 0.0
            if self.left_master_free_s >= .1:
                self.left_master_target = master
                self.left_master_align_phase = "preparing"
                self.left_master_phase_started = now
                self.left_master_align_detail["message"] = "等待左主臂伺服确认；请松开左主臂和夹爪"
            elif now-self.left_master_phase_started > 2.0:
                self._fail_left_master("左主臂未确认退出旧伺服状态；从臂保持", leader)
            return
        if phase == "preparing":
            if left_ack == 1:
                self.left_master_start = master
                self.left_master_target = master
                self.left_master_duration = max(2., 1.875*max(abs(a-b)/v for a, b, v in zip(
                    master, self.left_master_goal, LEFT_ALIGN_SPEED_RAD_S)))
                self.left_master_started = now
                self.left_master_elapsed = self.left_master_stable_s = 0.0
                self.left_master_align_phase = "moving"
                self.left_master_align_detail.update(message="左主臂及夹爪低速对齐；左从臂保持不动",
                    duration_s=self.left_master_duration, elapsed_s=0., start_rad=list(master))
            elif left_ack == 2 or now-self.left_master_phase_started > 2.0:
                self._fail_left_master("左主臂未确认伺服或控制器故障；从臂保持", leader)
            return
        if phase == "stopping":
            if left_ack in (0, 2):
                self._left_master_release(now, "paused")
            elif distance(master, self.left_master_target) <= .06:
                self.left_master_stable_s += dt
                if self.left_master_stable_s >= .1:
                    self._left_master_release(now, "paused")
            else:
                self.left_master_stable_s = 0.0
            if self.left_master_align_phase == "stopping" and now-self.left_master_phase_started > 2.0:
                self._fail_left_master("左主臂停止姿态未稳定，保持伺服；请再次停止或检查状态", leader)
                self.left_master_pause_requested = False
            return
        if phase not in {"moving", "settling"}:
            return
        elapsed = self.left_master_elapsed + dt
        fraction = min(1., elapsed/self.left_master_duration)
        blend = 10*fraction**3-15*fraction**4+6*fraction**5
        candidate = tuple(a+blend*(b-a) for a, b in zip(self.left_master_start, self.left_master_goal))
        errors = [abs(a-b) for a, b in zip(candidate, master)]
        worst = max(range(8), key=errors.__getitem__)
        axis = f"J{worst+1}" if worst < 7 else "夹爪"
        follower_drift = distance(measured, self.left_master_follower_start)
        self.left_master_align_detail.update(elapsed_s=elapsed, progress=fraction,
            leader_error_rad=errors[worst], leader_goal_error_rad=distance(master, self.left_master_goal),
            follower_drift_rad=follower_drift, worst_axis=axis)
        failure = None
        if left_ack != 1:
            failure = "左主臂伺服确认丢失或控制器故障"
        elif errors[worst] > .20:
            failure = f"左主臂{axis}跟踪偏差 {errors[worst]:.3f} rad 超过 0.20"
        elif follower_drift > .10:
            failure = "左从臂或夹爪在保持期间发生显著位移"
        elif now-self.left_master_started > self.left_master_duration+8.0:
            failure = "左主臂对齐超时，尚未稳定到达目标"
        if failure:
            self._fail_left_master(failure+"；轨迹停止，从臂继续保持", leader)
            return
        self.left_master_target = candidate
        self.left_master_elapsed = elapsed
        self.left_master_align_phase = "settling" if fraction >= 1. else "moving"
        reached = fraction >= 1. and distance(master, self.left_master_goal) <= .06
        self.left_master_stable_s = self.left_master_stable_s+dt if reached else 0.0
        if self.left_master_stable_s >= .5:
            self._left_master_release(now, "completed")

    def _fail_right_master(self, message, leader):
        # Once a path fails it can only hold or release, never resume motion.
        if self.leader_target is not None:
            try:
                self.leader_target = pose(leader[8:16])
            except (TypeError, ValueError):
                pass  # Preserve the last finite target; local watchdog holds.
        self.right_master_align_phase = "failed"
        # Even a cached ACK=0 is insufficient after an interrupted handshake.
        # An explicit pause must withdraw the target and observe fresh free ACKs.
        self.right_master_align_active = True
        self.right_master_align_detail.update(message=message, failure_reason=message)

    def _right_master_release(self, now, result):
        self.leader_target = None  # Explicit withdrawal; receiver sends empty release.
        self.right_master_align_active = True
        self.right_master_align_phase = "releasing"
        self.right_master_release_result = result
        self.right_master_phase_started = self.right_master_last_tick = now
        self.right_master_free_s = 0.0
        self.right_master_align_detail["message"] = "等待右主臂解除伺服；右从臂和夹爪继续保持"

    def _pause_right_master(self, applied, leader, now, healthy):
        if self.right_master_pause_requested and self.right_master_align_phase in {"stopping", "releasing"}:
            return
        if (not self.right_master_align_active and self.right_master_align_phase != "completed"
                and self._collection_modes()[0] not in (1, 2)):
            return
        if self.right is None:
            # A queued stop may arrive after follow has resumed. Latch exactly
            # the newest applied command rather than the old alignment goal.
            self.right = pose(applied[8:16])
            self.transition["right"] = None
        self.right_master_pause_requested = True
        if self.right_master_align_phase == "releasing":
            self.right_master_release_result = "paused"
            return  # Keep the withdrawal/free-ACK timer already in progress.
        if not healthy:
            self._fail_right_master("停止已请求；等待新鲜控制状态以确认右主臂安全释放", leader)
            self.right_master_align_active = True
            return
        right_ack, left_ack = self._collection_modes()
        if left_ack is None or right_ack not in (0, 1, 2):
            self._fail_right_master("右主臂伺服能力/状态未知；从臂保持，不能确认释放", leader)
            self.right_master_align_active = True
        elif right_ack in (0, 2) or self.leader_target is None:
            self._right_master_release(now, "paused")
        else:
            self.leader_target = pose(leader[8:16])
            self.right_master_align_active = True
            self.right_master_align_phase = "stopping"
            self.right_master_phase_started = self.right_master_last_tick = now
            self.right_master_stable_s = 0.0
            self.right_master_align_detail["message"] = "右主臂停止在当前姿态，正在解除伺服；从臂继续保持"

    def _start_right_master(self, actual, leader, now):
        right_ack, left_ack = self._collection_modes()
        if left_ack is None or right_ack not in (0, 1, 2):
            raise ValueError("当前右主臂控制器未提供右伺服能力及模式反馈")
        if right_ack != 0:
            raise ValueError("右主臂伺服或故障尚未释放，请先明确停止右主臂对齐")
        if self.right is None:
            raise ValueError("右臂已在跟随，不能启动保持姿态对齐")
        if (self.returning or self.leader_target is not None or self.left_master_target is not None
                or self.left_master_align_active or self.left_align_active
                or any(self.transition.values()) or not self._left_safe_for_right()):
            raise ValueError("已有回位、伺服或跟随切换；请先完成或停止")
        goal, master, measured = pose(self.right), pose(leader[8:16]), pose(actual[8:16])
        for label, values in (("从臂保持目标", goal), ("主臂当前位置", master)):
            if any(v < lo-1e-6 or v > hi+1e-6 for v, (lo, hi) in zip(values, LIMITS)):
                raise ValueError(f"右{label}超出右臂及夹爪限位")
        self.right_master_goal = goal
        self.right_master_follower_start = measured
        self.leader_target = None
        self.right_master_align_active = True
        self.right_master_align_phase = "resetting"
        self.right_master_phase_started = self.right_master_last_tick = now
        self.right_master_free_s = 0.0
        self.right_master_pause_requested = False
        self.right_master_align_detail = {"message": "确认右主臂伺服已释放；右从臂及夹爪保持目标不变",
            "goal_rad": list(goal), "progress": 0.0}

    def _update_right_master(self, actual, requested, leader, now):
        right_ack, left_ack = self._collection_modes()
        phase = self.right_master_align_phase
        if phase == "failed":
            if self.right_master_pause_requested:
                self._pause_right_master(requested, leader, now, True)
            return
        if left_ack is None or right_ack not in (0, 1, 2):
            self._fail_right_master("右主臂模式反馈/能力丢失；轨迹停止，从臂保持", leader)
            return
        try:
            master, measured = pose(leader[8:16]), pose(actual[8:16])
        except (TypeError, ValueError):
            self._fail_right_master("右主从反馈包含非有限值；轨迹停止，从臂保持", leader)
            return
        dt = min(.02, max(0., now-self.right_master_last_tick))
        self.right_master_last_tick = now
        follower_drift = distance(measured, getattr(self, "right_master_follower_start", measured))
        self.right_master_align_detail["follower_drift_rad"] = follower_drift
        if phase == "releasing":
            if self.right_master_release_result == "completed" and follower_drift > .10:
                self.right_master_release_result = "failed"
                self.right_master_align_detail["failure_reason"] = "释放期间右从臂或夹爪发生显著位移"
            self.right_master_free_s = self.right_master_free_s+dt if right_ack == 0 else 0.0
            if self.right_master_free_s >= .1:
                result = self.right_master_release_result
                self.right_master_align_active = False
                self.right_master_pause_requested = False
                if result == "completed" and self._left_safe_for_right() and distance(master, self.right) <= .06:
                    self.transition["right"] = list(self.right)
                    self.right = None
                    self.phase = "idle"
                    self.right_servo_release_detail = {}
                    self.right_master_align_phase = "completed"
                    self.right_master_align_detail["message"] = "右主臂及夹爪已对齐并释放伺服，正在恢复跟随"
                elif result == "paused":
                    self.right_master_align_phase = "paused"
                    self.right_master_align_detail["message"] = "右主臂伺服已释放；右从臂及夹爪继续保持"
                else:
                    self.right_master_align_phase = "failed"
                    reason = self.right_master_align_detail.get("failure_reason", "未满足最终对齐门槛")
                    self.right_master_align_detail["message"] = f"右主臂已释放；{reason}；从臂保持，请重新对齐"
            elif now-self.right_master_phase_started > 2.0:
                # Keep explicit release pending; never reacquire an old target.
                self.right_master_align_detail["message"] = "尚未确认右主臂伺服释放；从臂保持，继续等待或检查控制状态"
            return
        if not self._left_safe_for_right() and phase != "stopping":
            self._fail_right_master("左主臂伺服状态冲突；右轨迹停止，从臂保持", leader)
            return
        if phase not in {"stopping"} and follower_drift > .10:
            self._fail_right_master("右从臂或夹爪在保持期间发生显著位移；轨迹停止，从臂保持", leader)
            return
        if phase == "resetting":
            self.right_master_free_s = self.right_master_free_s+dt if right_ack == 0 else 0.0
            if self.right_master_free_s >= .1:
                self.leader_target = master
                self.right_master_align_phase = "preparing"
                self.right_master_phase_started = now
                self.right_master_align_detail["message"] = "等待右主臂伺服确认；请松开右主臂和夹爪"
            elif now-self.right_master_phase_started > 2.0:
                self._fail_right_master("右主臂未确认退出旧伺服状态；从臂保持", leader)
            return
        if phase == "preparing":
            if right_ack == 1:
                self.right_master_start = master
                self.leader_target = master
                self.right_master_duration = max(2., 1.875*max(abs(a-b)/v for a, b, v in zip(
                    master, self.right_master_goal, RIGHT_MASTER_ALIGN_SPEED_RAD_S)))
                self.right_master_started = now
                self.right_master_elapsed = self.right_master_stable_s = 0.0
                self.right_master_align_phase = "moving"
                self.right_master_align_detail.update(message="右主臂及夹爪低速对齐；右从臂保持不动",
                    duration_s=self.right_master_duration, elapsed_s=0., start_rad=list(master))
            elif right_ack == 2 or now-self.right_master_phase_started > 2.0:
                self._fail_right_master("右主臂未确认伺服或控制器故障；从臂保持", leader)
            return
        if phase == "stopping":
            if right_ack in (0, 2):
                self._right_master_release(now, "paused")
            elif distance(master, self.leader_target) <= .06:
                self.right_master_stable_s += dt
                if self.right_master_stable_s >= .1:
                    self._right_master_release(now, "paused")
            else:
                self.right_master_stable_s = 0.0
            if self.right_master_align_phase == "stopping" and now-self.right_master_phase_started > 2.0:
                self._fail_right_master("右主臂停止姿态未稳定，保持伺服；请再次停止或检查状态", leader)
                self.right_master_pause_requested = False
            return
        if phase not in {"moving", "settling"}:
            return
        elapsed = self.right_master_elapsed + dt
        fraction = min(1., elapsed/self.right_master_duration)
        blend = 10*fraction**3-15*fraction**4+6*fraction**5
        candidate = tuple(a+blend*(b-a) for a, b in zip(self.right_master_start, self.right_master_goal))
        errors = [abs(a-b) for a, b in zip(candidate, master)]
        worst = max(range(8), key=errors.__getitem__)
        axis = f"J{worst+1}" if worst < 7 else "夹爪"
        follower_drift = distance(measured, self.right_master_follower_start)
        self.right_master_align_detail.update(elapsed_s=elapsed, progress=fraction,
            leader_error_rad=errors[worst], leader_goal_error_rad=distance(master, self.right_master_goal),
            follower_drift_rad=follower_drift, worst_axis=axis)
        failure = None
        if right_ack != 1:
            failure = "右主臂伺服确认丢失或控制器故障"
        elif errors[worst] > .20:
            failure = f"右主臂{axis}跟踪偏差 {errors[worst]:.3f} rad 超过 0.20"
        elif follower_drift > .10:
            failure = "右从臂或夹爪在保持期间发生显著位移"
        elif now-self.right_master_started > self.right_master_duration+8.0:
            failure = "右主臂对齐超时，尚未稳定到达目标"
        if failure:
            self._fail_right_master(failure+"；轨迹停止，从臂继续保持", leader)
            return
        self.leader_target = candidate
        self.right_master_elapsed = elapsed
        self.right_master_align_phase = "settling" if fraction >= 1. else "moving"
        reached = fraction >= 1. and distance(master, self.right_master_goal) <= .06
        self.right_master_stable_s = self.right_master_stable_s+dt if reached else 0.0
        if self.right_master_stable_s >= .5:
            self._right_master_release(now, "completed")

    def command(self, name, request, actual, applied, leader, velocities, now, healthy, leader_ack=None):
        self.leader_now = tuple(leader)
        if leader_ack is not None:
            self.collection_ack = leader_ack
        if name in calibration_return.COMMANDS:
            self.calibration.command(name, request, actual, applied, leader, velocities, now, healthy,
                                     {"left": LEFT_LIMITS, "right": LIMITS})
            return
        if self.calibration.active:
            if name in {"left_home_stop", "right_home_stop", "left_lock", "right_pause", "left_master_pause", "right_master_pause"}:
                self.calibration.finish("stopped", "操作员已停止回位", now)
                return
            raise ValueError("双臂标定回位进行中")
        if name == "resume_after_saved_return":
            ticket = self.saved_return_timeout
            if (not ticket or request.get("timeout_id") != ticket["id"] or not healthy
                    or self.recording or self.returning or self.left_align_active
                    or self.left_master_align_active or self.right_master_align_active or any(self.transition.values())):
                raise ValueError("回位状态已改变或控制许可不足，未接回遥操")
            side = ticket["side"]
            offset = 0 if side == "left" else 8
            moving = pose(velocities[offset:offset+8])
            speed = self.left_leader_speed if side == "left" else self.leader_speed
            if max(abs(v) for v in moving) > .08 or not math.isfinite(speed) or speed > .08:
                raise ValueError("请等待主从臂和夹爪停稳")
            self.standard_home.start_saved_handoff(side, actual, leader, now)
            self.saved_return_timeout = None
            self.note = "已请求接回遥操，等待主臂释放和对齐核验"
            return
        if name not in {"collection_begin", "collection_end"}:
            self.saved_return_timeout = None
        if name == "left_master_pause" and self.left_static_phase != "idle":
            name = "left_hold_release"
        if name == "collection_end":
            if self.recording and self.recording["token"] != request.get("token"):
                raise ValueError("录制锁不属于本条 episode")
            self.recording = None
            return
        if name in {"left_home_stop", "right_home_stop"}:
            if name.startswith(str(self.standard_home.side) + "_"):
                self.standard_home.stop(now)
            return
        if self.standard_home.busy:
            if name in {self.standard_home.side + "_master_pause",
                        "left_lock" if self.standard_home.side == "left" else "right_pause"}:
                self.standard_home.stop(now)
                return
            raise ValueError("标准回位或主臂释放尚未结束，请先停止标准回位")
        if name == "right_master_pause" or (name == "right_pause" and self.right_master_align_active):
            if self.returning:
                self.interrupt(actual, "已点击停止右臂运动")
                return  # Never run two release/trajectory coordinators together.
            self._pause_right_master(applied, leader, now, healthy)
            return
        if name == "right_pause":
            if self.right_servo_release_pending:
                return  # A duplicate cannot extend the release deadline.
            if self.returning:
                self.interrupt(actual, "已点击停止回位")
            elif request.get("release_servo") is True and self.right is not None:
                # A delayed/repeated ordinary STOP must never relax the master.
                right_ack, left_ack = self._collection_modes()
                if not healthy:
                    raise ValueError("需要 RUNNING、无故障、主从反馈及动作均新鲜")
                if self.recording:
                    raise ValueError("正在录制或封装，请先结束本条数据")
                if (self.left_master_align_active or self.left_master_target is not None
                        or self.left_align_active or any(self.transition.values())
                        or (not self._left_safe_for_right() and not (
                            self.left_static_hold and self.left_static_phase == "failed"
                            and left_ack in (1, 2)))
                        or right_ack not in (0, 1, 2)):
                    raise ValueError("运动切换或主臂伺服状态不明，不能解除右主臂回位伺服")
                if self.leader_target is None and right_ack == 0:
                    return  # Already free; never relatch or start another wait.
                self.right_servo_release_detail = {
                    "source_phase": self.phase, "source_leader_mode": right_ack,
                    "source_target_present": self.leader_target is not None,
                    "message": "等待右主臂确认解除回位伺服；右从臂继续保持，不会自动跟随",
                }
                self.leader_target = None
                self.resume_on_release = False
                self.phase = "releasing"
                self.returning = True
                self.right_servo_release_pending = True
                self.right_servo_free_since = None
                self.started = now
                self.note = self.right_servo_release_detail["message"]
            return
        if name == "left_master_pause" or (name in {"left_lock", "left_align_pause"} and self.left_master_align_active):
            self._pause_left_master(applied, leader, now, healthy)
            return
        if name == "left_align_pause" or (name == "left_lock" and self.left_align_active):
            if self.left_align_active:
                self._stop_left_alignment("paused", "已停止左臂对齐并保持当前目标；不会自动继续")
            elif name == "left_align_pause" and self.left_align_phase == "completed":
                # A pause click may arrive after completion through SSH. Hold
                # the latest applied target, never the old alignment goal.
                self.left = pose(applied[:8])
                self._stop_left_alignment("paused", "已停止左臂衔接跟随并保持当前目标；不会自动继续")
            return
        if not healthy:
            raise ValueError("需要 RUNNING、无故障、主从反馈及动作均新鲜")
        if self.recording:
            if name == "collection_begin" and request.get("token") == self.recording["token"]:
                return
            raise ValueError("正在录制或封装，请先结束本条数据")
        if name == "left_return":
            if self.saved_left is None:
                raise ValueError("请先保存左臂初始位")
            self.standard_home.start("left", actual, applied, leader, now, LEFT_LIMITS, saved=self.saved_left)
            self.note = "正在恢复已保存的左臂初始位"
            return
        if name in {"left_home", "right_home"}:
            side = name.split("_")[0]
            self.standard_home.start(side, actual, applied, leader, now,
                                     LEFT_LIMITS if side == "left" else LIMITS)
            return
        if name == "left_hold_release":
            if self.left_static_phase == "idle":
                return
            if (self.returning or self.right_master_align_active or self.leader_target is not None
                    or self._collection_modes()[0] != 0):
                raise ValueError("请先结束右主臂运动并确认释放，再解除左主臂保持")
            if self.left_static_phase != "releasing":
                self.left_static_hold = False
                self.left_static_phase = "releasing"
                self.left_static_free_since = None
                self.note = "正在解除左主臂保持；左从臂和夹爪继续保持"
            return
        if name == "left_lock_both" and self.left_static_phase != "idle":
            return  # Duplicate requests never relatch a displaced pose.
        if self.left_static_phase != "idle":
            if name in {"left_follow", "left_master_align", "left_align_follow", "left_master_pause", "left_lock"}:
                raise ValueError("请先显式解除左主臂保持并等待确认")
            if not self._static_hold_confirmed():
                raise ValueError("左主臂保持尚未确认，请先处理保持状态")
        if self.right_master_align_active:
            if name == "right_master_align" and self.right_master_align_phase != "failed":
                return
            raise ValueError("右主臂正在对齐或尚未释放伺服，请先停止右主臂对齐")
        if self.left_master_align_active:
            if name == "left_master_align" and self.left_master_align_phase != "failed":
                return
            raise ValueError("左主臂正在对齐或尚未释放伺服，请先停止左主臂对齐")
        if name == "right_master_align":
            self._start_right_master(actual, leader, now)
            return
        if name == "left_master_align":
            self._start_left_master(actual, leader, now)
            return
        if (name in {"right_return", "right_follow", "right_save", "left_follow", "left_align_follow", "collection_begin"}
                and (not self._left_safe_for_right() or self._collection_modes()[0] == 3)):
            raise ValueError("左主臂伺服尚未释放，禁止切换其他运动")
        if self.left_align_active:
            if name == "left_align_follow":
                return  # Duplicate clicks cannot recapture a moving master.
            raise ValueError("左臂正在低速对齐，请先完成或停止对齐")
        if name == "left_align_follow":
            self._start_left_alignment(actual, applied, leader, now)
            return
        if name == "collection_begin":
            side = request.get("side")
            if side not in {"left", "right"} or not request.get("token"):
                raise ValueError("录制任务/标识无效")
            if self.returning or any(self.transition.values()):
                raise ValueError("运动切换未完成，不能录制")
            task = request.get("task")
            task_sides = {"LEFT_PICK_ONE": "left", "RIGHT_PULL_LOG": "right", "RIGHT_PUSH_LOG": "right"}
            if task is not None and task_sides.get(task) != side:
                raise ValueError("录制任务与机械臂不匹配")
            if task is not None and getattr(self, side) is not None:
                # Admission to a recording lease never changes a motion target or servo.
                rates = velocities[:7] if side == 'left' else velocities[8:15]
                if (not self._held_recording_ready(side, actual, now) or len(rates) != 7
                        or any(not math.isfinite(rate) or abs(rate) > .08 for rate in rates)):
                    raise ValueError("从臂保持录制需要已保存初始位、姿态稳定且各轴实测偏差 ≤0.10 rad")
            elif side == "left" and self.left is not None:
                raise ValueError("左臂仍在保持，请先恢复左臂跟随")
            elif side == "right" and task is None:
                if self.left is None or self.right is not None or self.saved is None:
                    raise ValueError("右臂采集需要左臂保持、已保存起始位、右臂恢复跟随")
                if distance(actual[8:15], self.saved["actual"][:7]) > 0.07:
                    raise ValueError("右臂尚未到达保存的起始位（允许误差 0.07 rad）")
            self.recording = {"side": side, "token": request["token"]}
            if task is not None:
                self.recording["task"] = task
            return
        if name in {"left_lock", "left_lock_both"}:
            if name == "left_lock_both":
                if not self.collection_ack & COLLECTION_ACK_STATIC_HOLD_CAPABLE:
                    raise ValueError("当前主臂网关不支持双端保持，需要更新并重启")
                if (self._collection_modes() != (0, 0) or self.returning
                        or self.leader_target is not None or self.left_master_target is not None
                        or any(self.transition.values())):
                    raise ValueError("请先完成运动切换，确认主臂伺服已释放")
                self.left_static_hold = True
                self.left_static_phase = "preparing"
                self.left_static_started = now
            if self.left is None:
                self.left = pose(applied[:8])
                self.transition["left"] = None
            self.left_align_phase = "idle"
            self.left_align_detail = {}
            self.left_master_align_phase = "idle"
            self.left_master_align_detail = {}
            self.note = ("左从臂及夹爪目标已保持，等待左主臂保持确认"
                         if name == "left_lock_both" else "左从臂及夹爪目标已保持；左主臂仍可移动")
        elif name in {"left_follow", "right_follow"}:
            side = name.split("_")[0]; offset = 0 if side == "left" else 8
            target = getattr(self, side)
            if target is None:
                return
            if self.returning:
                raise ValueError("右臂仍在回位")
            error = distance(leader[offset:offset+8], target)
            if side == "right" and self.leader_target is not None:
                self.leader_target = None
                self.phase = "releasing"
                self.returning = True
                self.resume_on_release = error <= 0.06
                self.started = now
                self.note = "等待右主臂退出回位伺服；未对齐时从臂将继续保持"
                return
            if side == "right" and self._collection_modes()[0] != 0:
                # A failed explicit release leaves no target but can still
                # have a physically latched master servo. Geometry alone is
                # never permission to resume follower motion.
                raise ValueError("右主臂伺服尚未确认解除，请先明确解除右主臂回位伺服")
            if error > 0.06:
                arm = "左" if side == "left" else "右"
                raise ValueError(f"请将{arm}主臂和夹爪对齐，当前最大差 {error:.3f} rad，要求 ≤0.06")
            self.transition[side] = list(target)
            setattr(self, side, None)
            if side == "left":
                self.left_align_phase = "idle"
                self.left_align_detail = {}
                self.left_master_align_phase = "idle"
                self.left_master_align_detail = {}
            self.note = "已对齐，正在平滑恢复跟随"
        elif name in {"left_save", "right_save"}:
            left = name == "left_save"
            side, label, offset = ("left", "左", 0) if left else ("right", "右", 8)
            axes = slice(offset, offset + 8)
            if self.returning or getattr(self, side) is not None or self.transition[side] is not None:
                raise ValueError(f"请在{label}臂跟随稳定后保存初始位")
            if left and (self._collection_modes() != (0, 0) or self.left_master_target is not None):
                raise ValueError("请先确认主臂伺服已释放")
            speed = self.left_leader_speed if left else self.leader_speed
            if any(not math.isfinite(v) or abs(v) > .08 for v in velocities[offset:offset+7]) or speed > .08:
                raise ValueError(f"请先让{label}主从臂都静止再保存")
            data = {"schema_version": 2, "robot": f"OpenArm-v10-{side}",
                    "saved_unix_s": time.time(), "target": list(pose(applied[axes])),
                    "actual": list(pose(actual[axes])), "leader": list(pose(leader[axes]))}
            self.validate_saved(data, side)
            path = self.left_path if left else self.path
            path.parent.mkdir(parents=True, exist_ok=True)
            temporary = path.with_suffix(".tmp")
            with temporary.open("w") as file:
                json.dump(data, file, ensure_ascii=False, indent=2)
                file.flush()
                os.fsync(file.fileno())
            os.replace(temporary, path)
            if left:
                self.saved_left = data
            else:
                self.saved = data
            self.note = f"已保存{label}主从臂初始位及夹爪开合"
        elif name == "right_return":
            if self.returning:
                return
            if self.transition["left"] is not None:
                raise ValueError("左臂正在恢复跟随，请等切换完成后再回位")
            if not self.saved:
                raise ValueError("请先保存右臂起始位")
            self.validate_saved(self.saved)
            self.right_master_align_phase = "idle"
            self.right_master_align_detail = {}
            self.start_pose = pose(applied[8:16])
            self.leader_start = pose(leader[8:16])
            # An explicit new return first releases any previously latched
            # master servo failure. The follower stays held throughout.
            self.leader_target = None
            self.right = self.start_pose
            self.duration = max(2.0, 1.875 * max(abs(a-b)/v for a,b,v in zip(
                self.start_pose, self.saved["target"], RETURN_SPEED_RAD_S)))
            self.duration = max(self.duration, 1.875 * max(abs(a-b)/v for a,b,v in zip(
                self.leader_start, self.saved["leader"], RETURN_SPEED_RAD_S)))
            self.started = now; self.returning = True; self.reached_since = None
            self.standard_home.saved_handoff_sample = None
            self.return_detail = {}
            self.phase = "resetting"
            self.transition["right"] = None
            self.note = "准备右主从回位；请松开右主臂和夹爪"

    def update(self, actual, requested, now, healthy, leader=None, leader_ack=0, *, gate_reason="控制许可或反馈中断"):
        self.collection_ack = leader_ack
        right_ack, left_ack = self._collection_modes()
        if leader is not None:
            if self.leader_now is not None and self.last_update is not None and now > self.last_update:
                self.left_leader_speed = distance(leader[:8], self.leader_now[:8]) / (now-self.last_update)
                self.leader_speed = distance(leader[8:16], self.leader_now[8:16]) / (now-self.last_update)
            self.leader_now = tuple(leader)
        dt = min(0.02, max(0.0, now-self.last_update)) if self.last_update is not None else 0.0
        self.last_update = now
        if not healthy:
            self.held_samples.clear()
            self.interrupt(actual, gate_reason)
            result = list(requested)
            if self.left is not None:
                result[:8] = self.left
            if self.right is not None:
                result[8:16] = self.right
            return result
        result = list(requested)
        self.calibration.guard(actual, self.leader_now, now)
        self.standard_home.update(actual, self.leader_now, now)
        self._update_static_hold(now)
        if self.right_master_align_active:
            self._update_right_master(actual, requested, self.leader_now, now)
        if self.left_master_align_active:
            self._update_left_master(actual, requested, self.leader_now, now)
        if self.left_align_active:
            self._update_left_alignment(actual, self.leader_now, now)
        releasing_right_after_static_fault = (
            self.right_servo_release_pending and self.left_static_hold
            and self.left_static_phase == "failed" and left_ack in (1, 2))
        if self.returning and not self._left_safe_for_right() and not releasing_right_after_static_fault:
            self.interrupt(actual, "左主臂伺服状态冲突，右回位已停止")
        leader_ack = right_ack  # Old right-return state machine retains its 0/1/2 meaning.
        if self.returning and self.phase == "resetting":
            if leader_ack == 0:
                self.phase = "preparing"; self.started = now
                self.leader_start = pose(self.leader_now[8:16])
                if any(v < lo-.01 or v > hi+.01 for v, (lo, hi) in zip(self.leader_start, LIMITS)):
                    self.returning = False; self.phase = "hold"
                    self.leader_target = None
                    self.note = "右主臂回位初始反馈超出关节限位；从臂保持"
                else:
                    # As in standard home, do not send a slightly negative J4
                    # encoder sample as a target: the master rejects that packet.
                    self.leader_start = tuple(max(lo, min(hi, v)) for v, (lo, hi) in zip(self.leader_start, LIMITS))
                    self.leader_target = self.leader_start
                    self.duration = max(self.duration, 1.875 * max(abs(a-b)/v for a,b,v in zip(
                        self.leader_start, self.saved["leader"], RETURN_SPEED_RAD_S)))
            elif now-self.started > 2.0:
                self.interrupt(actual, "右主臂无法解除旧回位状态")
        if self.returning and leader_ack == 2 and self.phase not in {"resetting", "releasing"}:
            self.interrupt(actual, "右主臂控制器故障，请恢复跟随后重试")
        if self.returning and self.phase == "preparing":
            if leader_ack == 1:
                self.phase = "moving"; self.started = now
                self.note = "右主从臂一起低速回位中；不要触碰右主臂及夹爪"
            elif now-self.started > 2.0:
                self.interrupt(actual, "右主臂未确认回位控制")
        if self.returning and self.phase == "releasing":
            if self.right_servo_release_pending:
                if now-self.started > 2.0:
                    self.interrupt(actual, "右主臂解除伺服确认超时")
                elif leader_ack not in (0, 1, 2):
                    self.interrupt(actual, "右主臂伺服确认无效")
                elif leader_ack == 0:
                    if self.right_servo_free_since is None:
                        self.right_servo_free_since = now
                    # Healthy means all inputs are <100 ms old. Requiring a
                    # continuous 100 ms free ACK prevents a pre-withdrawal
                    # sample from completing this explicit release handshake.
                    if now-self.right_servo_free_since >= 0.10:
                        self.right_servo_release_pending = False
                        self.returning = False
                        self.phase = "hold"
                        self.note = "右主臂已确认解除回位伺服；右从臂继续保持，不会自动跟随"
                        self.right_servo_release_detail["message"] = self.note
                else:
                    self.right_servo_free_since = None
            elif leader_ack == 0:
                if self.resume_on_release and distance(self.leader_now[8:16], self.right) <= 0.06:
                    self.transition["right"] = list(self.right)
                    self.right = None; self.phase = "idle"
                    self.note = "右主从已自动恢复跟随；可以准备录制"
                else:
                    self.phase = "hold"
                    self.note = "右主臂已恢复重力补偿，从臂保持；可重新回位，或手动对齐后恢复跟随"
                self.returning = False
            elif now-self.started > 2.0:
                self.interrupt(actual, "右主臂未确认恢复跟随")
        if self.returning and self.phase == "moving":
            s = min(1.0, max(0.0, (now-self.started)/self.duration))
            blend = 10*s**3-15*s**4+6*s**5
            candidate = tuple(a+blend*(b-a) for a,b in zip(self.start_pose, self.saved["target"]))
            master = tuple(a+blend*(b-a) for a,b in zip(self.leader_start, self.saved["leader"]))
            follower_errors = [abs(a-b) for a,b in zip(candidate[:7], actual[8:15])]
            leader_errors = [abs(a-b) for a,b in zip(master, self.leader_now[8:16])]
            fj = max(range(7), key=follower_errors.__getitem__)
            lj = max(range(8), key=leader_errors.__getitem__)
            leader_axis = f"J{lj+1}" if lj < 7 else "夹爪"
            self.return_detail = {
                "elapsed_s": now-self.started, "duration_s": self.duration,
                "leader_ack": leader_ack, "leader_worst_axis": leader_axis,
                "leader_error_rad": leader_errors[lj],
                "follower_worst_axis": f"J{fj+1}", "follower_error_rad": follower_errors[fj],
                "leader_goal_error_rad": distance(self.leader_now[8:16], self.saved["leader"]),
                "follower_goal_error_rad": distance(actual[8:15], self.saved["actual"][:7]),
                "leader_gripper_error_rad": leader_errors[7],
                "follower_gripper_error_rad": abs(actual[15] - self.saved["actual"][7]),
                "follower_gripper_tracking_rad": abs(actual[15] - candidate[7]),
                "gripper_pair_error_rad": abs(self.leader_now[15] - actual[15]),
                "pair_target_error_rad": distance(self.leader_now[8:16], candidate),
            }
            failure = None
            arrival_timeout = False
            if leader_ack != 1:
                failure = "右主臂回位控制确认丢失"
            elif max(follower_errors) > 0.20 or max(leader_errors) > 0.20:
                failure = (f"回位跟踪误差超限：主臂{leader_axis} {leader_errors[lj]:.3f} rad，"
                           f"从臂J{fj+1} {follower_errors[fj]:.3f} rad（上限0.20）")
            elif now-self.started > self.duration+8.0:
                arrival_timeout = True
                failure = (f"回位到位超时：主臂{leader_axis}仍差{leader_errors[lj]:.3f} rad，"
                           f"从臂J{fj+1}仍差{follower_errors[fj]:.3f} rad；未满足稳定对齐")
            if failure:
                self.interrupt(actual, failure)
                if arrival_timeout:
                    self.mark_saved_return_timeout("right")
            else:
                self.right = candidate
                self.leader_target = master
                reached = (s >= 1.0 and distance(actual[8:15], self.saved["actual"][:7]) <= 0.06
                           and abs(actual[15]-self.saved["actual"][7]) <= 0.1
                           and distance(self.leader_now[8:16], self.right) <= 0.06)
                at_command = s >= 1.0 and at_saved_command(actual[8:16], self.leader_now[8:16], self.saved)
                self.reached_since = (self.reached_since if self.reached_since is not None else now) if reached or at_command else None
                measured, master_feedback = tuple(actual[8:16]), tuple(self.leader_now[8:16])
                settled = s >= 1.0 and self.standard_home.settled_saved_handoff(
                    measured, master_feedback, candidate, self.saved, LIMITS, now)
                if settled and not reached and not at_command:
                    self.returning = False
                    self.phase = "hold"
                    self.standard_home.side = "right"
                    self.standard_home.saved_return = True
                    self.standard_home.detail = {}
                    self.standard_home.release_to_teleoperation(now, measured, master_feedback, False, bounded_residual=True)
                    self.note = "已到达初始位附近，等待右主臂解除伺服并低速恢复跟随"
                elif self.reached_since is not None and now-self.reached_since >= 0.5 and at_command and not reached:
                    # The saved loaded equilibrium was missed, but the actual
                    # arms have met at their saved commands. Recheck after release.
                    self.returning = False
                    self.phase = "hold"
                    self.standard_home.start_saved_handoff("right", actual, self.leader_now, now)
                elif reached and now-self.reached_since >= 0.5:
                    self.leader_target = None; self.phase = "releasing"; self.started = now
                    self.resume_on_release = True
                    self.note = "右主从已到位，等待主臂解除回位伺服"
        for side, offset in (("left", 0), ("right", 8)):
            self._sample_held_pose(side, offset, actual, now)
            held = getattr(self, side)
            if held is not None:
                result[offset:offset+8] = held
            elif self.transition[side] is not None:
                old = self.transition[side]; goal = result[offset:offset+8]
                stepped = [a+max(-0.15*dt, min(0.15*dt, b-a)) for a,b in zip(old,goal)]
                result[offset:offset+8] = stepped
                self.transition[side] = None if distance(stepped, goal) < 0.001 else stepped
        return result
