"""CH7 单次相对定位。CAN 工作线程独占电机，ROS 定时器不等待 SDO。"""
from __future__ import annotations

import math
import threading
import time

from .lift_driver.position_control import PositionMotor, Settings, setup_logging, LOG
from .lift_driver.canopen_node7 import Node
from .lift_driver.socketcan import SocketCanBus


class LiftSwitch:
    """上=+1、中=0、下=-1；必须先回中；保持方向不重复触发。"""
    def __init__(self, mapping, timeout=.3, neutral_hold=.3, debounce=.1):
        if mapping is not None and (mapping.kind != 'switch' or
                                   set(mapping.points) != {'upper', 'middle', 'lower'}):
            raise ValueError('CH7 必须包含上/中/下三挡校准')
        for value in (timeout, neutral_hold, debounce):
            if not math.isfinite(value) or value <= 0:
                raise ValueError('CH7 时间参数必须是有限正数')
        self.mapping = mapping
        self.timeout, self.neutral_hold, self.debounce = timeout, neutral_hold, debounce
        self.neutral_since = self.candidate_since = None
        self.candidate = self.latched = None
        self.armed = False
        self.state = 'WAIT_NEUTRAL'
        self.raw = self.normalized = None

    def reset(self, state):
        self.armed = False
        self.neutral_since = self.candidate_since = None
        self.candidate = self.latched = None
        self.state = state
        return 0

    def update(self, frame, now, error=None):
        self.raw = self.normalized = None
        if self.mapping is None:
            return self.reset('CH7_UNCALIBRATED')
        if error or frame is None or not frame.healthy or now-frame.timestamp > self.timeout:
            return self.reset('SERIAL_ERROR' if error else 'RC_LOST')
        self.raw = frame.channels[6]
        value, label = self.mapping.evaluate(self.raw)
        self.normalized = None if value is None else -value
        if value is None:
            return self.reset('INVALID_SWITCH')
        if label == 'middle':
            self.latched = self.candidate = None
            self.candidate_since = None
            if self.neutral_since is None:
                self.neutral_since = now
            self.armed = now-self.neutral_since >= self.neutral_hold
            self.state = 'READY' if self.armed else 'WAIT_NEUTRAL'
            return 0
        self.neutral_since = None
        direction = 1 if label == 'upper' else -1
        if self.latched is not None:
            if direction != self.latched:
                return self.reset('WAIT_NEUTRAL')
            self.state = 'DIRECTION_HELD'
            return self.latched
        if not self.armed:
            self.state = 'WAIT_NEUTRAL'
            return 0
        if self.candidate != direction:
            self.candidate, self.candidate_since = direction, now
        self.state = 'DEBOUNCE'
        if now-self.candidate_since < self.debounce:
            return 0
        self.armed = False
        self.latched = direction
        self.state = 'TRIGGERED'
        return direction


class Cancelled(RuntimeError):
    pass


class GuardedNode(Node):
    """运动参数/使能/定位触发前重新检查最新 CH7 和信号时效。"""
    def __init__(self, bus, node, guard):
        super().__init__(bus, node)
        self.guard = guard
        self.guarded = False
        self.read_guard = None

    def transmit(self, data):
        # Node.exchange先排空接收缓存，再到这里检查，检查后直接发送。
        disable = data[0] in (0x2F,0x2B,0x23) and data[1:4] == b'\x40\x60\x00' and int.from_bytes(data[4:], 'little') == 6
        if self.guarded and data[0] != 0x40 and not disable:
            self.guard()
        return super().transmit(data)

    def read(self, index, sub=0, signed=False):
        if self.read_guard:
            self.read_guard()
        result = super().read(index, sub, signed)
        if self.read_guard:
            self.read_guard()
        return result


class LiftWorker:
    def __init__(self, mapping, params, bus_factory=None):
        self.switch = LiftSwitch(mapping, timeout=params['rc_timeout'],
                                 neutral_hold=params['neutral_hold'])
        self.enabled = params['lift_enable_output']
        self.bus_factory = bus_factory
        self.port = params['lift_can_interface']
        self.node_id = params['lift_node_id']
        self.settings = Settings(distance_mm=params['lift_distance_mm'], rpm=params['lift_rpm'],
                                 accel=params['lift_accel'], decel=params['lift_decel'],
                                 encoder=params['lift_encoder'], lead_mm=params['lift_lead_mm'])
        self.settings.validate()
        if not 1 <= self.node_id <= 127:
            raise ValueError('lift_node_id 必须为1~127')
        if self.enabled and (mapping is None or not self.port.strip()):
            raise ValueError('升降输出需要有效CH7校准和lift_can_interface；先采样，不能假设挡位值')
        if self.enabled and self.port.strip().casefold() == 'can0':
            raise ValueError('CAN1电机不能占用底盘can0接口')
        self.lock = threading.Lock()
        self.wakeup = threading.Event()
        self.closing = threading.Event()
        self.thread = None
        self.direction = self.version = 0
        self.fresh_until = 0.
        self.initialized = False
        self.failed = None
        self.motor_state = 'PREVIEW' if not self.enabled else 'CONNECTING'

    def start(self):
        if self.enabled:
            self.thread = threading.Thread(target=self.run, name='ch7-motor', daemon=False)
            self.thread.start()

    def offer(self, frame, now, error=None):
        with self.lock:
            direction = self.switch.update(frame, now, error)
            if self.enabled and not self.initialized:
                direction = self.switch.reset('MOTOR_FAULT' if self.failed else 'WAIT_MOTOR')
            if direction != self.direction:
                self.direction = direction
                self.version += 1
                self.wakeup.set()
            self.fresh_until = (frame.timestamp+self.switch.timeout if frame and not error
                                and frame.healthy else 0.)

    def status(self):
        with self.lock:
            return dict(enable_output=self.enabled, input_state=self.switch.state,
                        raw=self.switch.raw, normalized=self.switch.normalized,
                        direction=self.direction, motor_state=self.motor_state, error=self.failed,
                        interface=self.port, can_channel=1,
                        distance_mm=self.settings.distance_mm, rpm=self.settings.rpm,
                        transport='ucan401_bridge' if self.bus_factory else 'socketcan')

    def guard(self, version):
        with self.lock:
            if (self.closing.is_set() or not self.direction or self.version != version
                    or time.monotonic() > self.fresh_until):
                raise Cancelled('CH7已回中/改变、遥控超时或节点正在退出，取消本次定位')

    def run(self):
        motor = None
        fault_path = None
        try:
            fault_path = setup_logging()
            with (self.bus_factory() if self.bus_factory else SocketCanBus(self.port, self.node_id)) as bus:
                try:
                    node = GuardedNode(bus, self.node_id, lambda: self.guard(command_version))
                    # Prove bidirectional SDO communication before any write.
                    # Do this before constructing motor: failed probes must not
                    # enter the cleanup path that sends a disable command.
                    for attempt in range(3):
                        try:
                            node.read(0x6041)
                            break
                        except TimeoutError:
                            if attempt == 2:
                                raise
                            time.sleep(.05)
                    LOG.info('CAN1 bidirectional SDO communication confirmed')
                    motor = PositionMotor(node, self.settings)
                    motor.startup()
                    with self.lock:
                        self.initialized = True
                    consumed = -1
                    while not self.closing.is_set():
                        self.wakeup.clear()
                        with self.lock:
                            direction, command_version = self.direction, self.version
                            fresh = time.monotonic() <= self.fresh_until
                        if not fresh:
                            direction = 0
                        if direction == 0:
                            if motor.enabled or motor.active:
                                motor.stop()
                            self.motor_state = 'DISABLED'
                            consumed = command_version
                        elif command_version != consumed:
                            # 版本只消费一次：保持拨杆、定位到位均不会重放。
                            consumed = command_version
                            node.guarded = True
                            try:
                                self.guard(command_version)
                                if motor.enabled or motor.active:
                                    motor.stop()
                                self.guard(command_version)
                                node.read_guard = lambda: self.guard(command_version)
                                motor.command(direction)
                            except Cancelled:
                                node.read_guard = None
                                motor.stop()
                            finally:
                                node.guarded = False
                                node.read_guard = None
                        try:
                            if motor.enabled or motor.active:
                                node.read_guard = lambda: self.guard(command_version)
                            motor.monitor()
                        except Cancelled:
                            node.read_guard = None
                            motor.stop()
                            self.motor_state = 'DISABLED'
                        finally:
                            node.read_guard = None
                        if motor.active:
                            self.motor_state = 'MOVING'
                        elif motor.enabled:
                            self.motor_state = 'HOLDING'
                        self.wakeup.wait(.02)
                except Exception as exc:
                    if motor:
                        # 停机先于耗时诊断；错误锁定至重新启动。
                        try:
                            motor.stop()
                        except Exception:
                            LOG.exception('升降故障后取消使能未确认')
                        try:
                            motor.snapshot(str(exc), fault_path)
                        except Exception:
                            LOG.exception('升降故障快照失败')
                    raise
                finally:
                    if motor:
                        motor.stop()
        except Exception as exc:
            LOG.exception('CH7升降停止；不自动重试')
            with self.lock:
                self.failed = str(exc)
                self.motor_state = 'FAULT'
        finally:
            with self.lock:
                self.initialized = False

    def close(self):
        self.closing.set()
        self.wakeup.set()
        if self.thread:
            # 每个SDO有超时；等工作线程完成取消使能和CAN清理后再退出。
            self.thread.join()
