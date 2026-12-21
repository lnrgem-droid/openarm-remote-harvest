"""FD144S-CB-000 CANopen 相对定位：1=+行程，0=取消使能并由驱动器联动抱闸，-1=-行程。

由CAN1节点工作线程调用；SocketCAN接口及节点ID由ROS参数指定。
每条方向命令只执行一次定位，到位后保持使能，不连续循环。
"""
from __future__ import annotations

from collections import deque
from dataclasses import dataclass
from datetime import datetime
import json
import logging
import math
from pathlib import Path
import time

from .canopen_node7 import Node, SdoError

LOG = logging.getLogger('kinco.position')
# 2026-10-24 用户实机日志：6410:03=10000。此值是驱动器配置的每转计数。
DEFAULT_ENCODER = 10000
INPUT_CLOSED = object()


@dataclass
class Settings:
    distance_mm: float = 100.0
    rpm: float = 240.0
    accel: float = 4.0
    decel: float = 4.0
    encoder: int = DEFAULT_ENCODER
    lead_mm: float = 10.0

    def validate(self):
        for name in ('distance_mm', 'rpm', 'accel', 'decel', 'lead_mm'):
            value = getattr(self, name)
            if not math.isfinite(value) or value <= 0:
                raise ValueError(f'{name} 必须是有限正数')
        if not 1 <= self.encoder <= 2**24:
            raise ValueError('encoder 超出允许范围')
        for value, upper in ((self.counts, 2**31), (self.velocity_raw, 2**32),
                             (self.accel_raw, 2**32), (self.decel_raw, 2**32)):
            if not 1 <= value < upper:
                raise ValueError('位移/速度/加减速度换算结果超出寄存器范围')

    @property
    def counts(self):
        return round(self.distance_mm / self.lead_mm * self.encoder)

    @property
    def velocity_raw(self):
        return round(self.rpm * 512 * self.encoder / 1875)

    @property
    def accel_raw(self):
        return round(self.accel * 65536 * self.encoder / 4000000)

    @property
    def decel_raw(self):
        return round(self.decel * 65536 * self.encoder / 4000000)

    @property
    def timeout(self):
        # 比理想运动时间保守的上界，兼顾短行程三角速度曲线。
        turns = self.counts / self.encoder
        rps = self.velocity_raw * 1875 / (512 * self.encoder * 60)
        a = self.accel_raw * 4000000 / (65536 * self.encoder)
        d = self.decel_raw * 4000000 / (65536 * self.encoder)
        return turns / rps + rps / a + rps / d + 10


class PositionMotor:
    def __init__(self, node, settings):
        settings.validate()
        self.n, self.cfg = node, settings
        self.active = False
        self.enabled = False
        self.start_position = None
        self.expected = None
        self.deadline = 0
        self.last_report = 0
        self.last_observation = None
        self.unsupported_diagnostics = set()
        self.stationary_samples = deque(maxlen=7)

    def diagnostic_read(self, index, sub=0, signed=False):
        key = (index, sub)
        if key in self.unsupported_diagnostics:
            return None
        try:
            return self.n.read(index, sub, signed=signed)
        except SdoError as exc:
            # 仅忽略明确的“不存在”abort；真实通信错误仍触发停止。
            if '0x06020000' not in str(exc) and '0x06090011' not in str(exc):
                raise
            self.unsupported_diagnostics.add(key)
            LOG.warning('诊断对象%04X:%02X不可用，停止读取该对象：%s', index, sub, exc)
            return None

    def wait_state(self, enabled, timeout=3):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            status = self.n.read(0x6041)
            if enabled and status & 8:
                raise RuntimeError(f'驱动器故障，状态字0x{status:04X}')
            if bool(status & 4) == enabled:
                return status
            time.sleep(.02)
        raise TimeoutError(f'未确认使能状态 enabled={enabled}')

    def stop(self):
        # 第一条驱动器写操作就是 0006；不以写零速代替取消使能。
        last_error = None
        for attempt in range(3):
            try:
                try:
                    self.n.checked_write(0x6040, 0x0006, 2)
                except TimeoutError:
                    # The write may have succeeded despite a lost SDO reply.
                    LOG.warning('Disable acknowledgement timeout; checking readback')
                control = self.n.read(0x6040)
                status = self.wait_state(False)
                if control == 0x0006 and not status & 4:
                    break
                last_error = RuntimeError(f'Disable controlword mismatch: 0x{control:04X}')
            except TimeoutError as exc:
                last_error = exc
            if attempt < 2:
                time.sleep(.05)
        else:
            raise TimeoutError('Disable 0006 unconfirmed after 3 attempts') from last_error
        self.active = self.enabled = False
        self.stationary_samples.clear()
        LOG.info('已确认控制字0x0006、取消使能；抱闸由FD144S-CB-000驱动器联动控制')

    def startup(self):
        self.stop()
        status = self.n.read(0x6041)
        if status & 8:
            raise RuntimeError(f'启动时驱动器已有故障0x{status:04X}；不自动清故障')
        actual_encoder = self.n.read(0x6410, 3)
        LOG.info('编码器计数核对：驱动器6410:03=%d inc/转，程序=%d inc/转',
                 actual_encoder, self.cfg.encoder)
        if actual_encoder != self.cfg.encoder:
            raise RuntimeError(f'编码器分辨率不一致：驱动器6410:03={actual_encoder}，'
                               f'程序={self.cfg.encoder}。请核实计数，禁止直接按{self.cfg.distance_mm:g}mm运行')
        if self.cfg.rpm > self.n.read(0x6080):
            raise ValueError('梯形速度超过驱动器最大速度6080，未启动运动')
        self.ensure_stationary()
        for index in (0x2601, 0x2602):
            if self.n.read(index):
                raise RuntimeError(f'错误字{index:04X}非零，请查日志，不自动复位')
        self.n.checked_write(0x6060, 1, 1, signed=True)
        window = self.diagnostic_read(0x6067)
        follow_limit = self.diagnostic_read(0x6065)
        LOG.info('驱动器到位窗口=%s inc；最大跟随误差阈值=%s inc；程序终点容差=20 inc',
                 window, follow_limit)
        if follow_limit is not None and follow_limit > self.cfg.encoder:
            LOG.warning('最大跟随误差阈值超过一转；无报警不能证明定位准确，本程序不自动修改此阈值')
        LOG.info('启动检查通过；保持取消使能，等待输入')

    def sample_stationary(self):
        position = self.n.read(0x6063, signed=True)
        raw = self.n.read(0x606C, signed=True)
        now = time.monotonic()
        if self.stationary_samples and now-self.stationary_samples[-1][0] > .2:
            self.stationary_samples.clear()
        self.stationary_samples.append((now, position, raw * 1875 / (512 * self.cfg.encoder)))

    def ensure_stationary(self, timeout=3):
        # 瞬时速度在静止时可能正负跳动，不能用单次1rpm阈值判定。
        # 至少7次采样、跨越0.5秒，同时检查位置范围、累计位移和速度上限。
        samples = self.stationary_samples
        deadline = time.monotonic() + timeout
        span_limit = max(2, round(self.cfg.encoder * .0003))
        last = None
        while time.monotonic() < deadline:
            # Always read fresh position/speed before accepting idle history.
            self.sample_stationary()
            rpm = samples[-1][2]
            positions = [s[1] for s in samples]
            span = max(positions) - min(positions)
            travel = sum(abs(b - a) for a, b in zip(positions, positions[1:]))
            max_rpm = max(abs(s[2]) for s in samples)
            last = {'samples': len(samples), 'position_span_inc': span,
                    'position_travel_inc': travel, 'max_abs_rpm': round(max_rpm, 3),
                    'last_rpm': round(rpm, 3), 'span_limit_inc': span_limit}
            if (len(samples) == 7 and samples[-1][0] - samples[0][0] >= .5
                    and span <= span_limit and travel <= span_limit * 2 and max_rpm <= 10):
                LOG.info('静止确认：位置范围%d inc，累计变化%d inc，瞬时速度最大%.2f rpm',
                         span, travel, max_rpm)
                return
            time.sleep(.1)
        LOG.error('静止检查未通过：%s', last)
        raise RuntimeError(f'未确认电机静止，未触发定位：{last}；检查实际滑动或速度反馈')

    def command(self, direction):
        if direction == 0:
            self.stop()
            return
        if direction not in (-1, 1):
            raise ValueError('仅支持1、0、-1')
        if self.active:
            LOG.warning('当前定位未完成，忽略方向命令；输入0可取消使能')
            return
        self.ensure_stationary()
        self.stationary_samples.clear()
        if self.n.read(0x6041) & 8:
            raise RuntimeError('驱动器故障，未触发定位')
        start = self.n.read(0x6063, signed=True)
        delta = direction * self.cfg.counts
        expected = start + delta
        if not -(2**31) <= expected < 2**31:
            raise ValueError('本次定位终点超出有符号32位位置范围')
        n = self.n
        n.checked_write(0x6060, 1, 1, signed=True)
        n.checked_write(0x6081, self.cfg.velocity_raw, 4)
        n.checked_write(0x6083, self.cfg.accel_raw, 4)
        n.checked_write(0x6084, self.cfg.decel_raw, 4)
        # 地址仅针对当前节点，不广播，不自动重发定位触发。
        n.bus.send(0, bytes((1, n.node)))
        if not self.enabled:
            # 本驱动器手册使用000F直接使能；实机写0007虽获SDO应答，
            # 控制字仍回读0006。以000F回读和6041使能位共同确认。
            try:
                n.checked_write(0x6040, 0x000F, 2)
            except SdoError:
                LOG.error('使能控制字未通过回读校验；可能存在DIN使能覆盖或其他控制来源。'
                          '停止后查看快照的2010:03~06、2010:0A及2020:0F；'
                          '退出后可运行diagnose_position.py只读采集，不自动修改IO配置')
                raise
            self.wait_state(True)
            self.enabled = True
        if n.read(0x6061, signed=True) != 1:
            raise RuntimeError('有效工作模式不是1，未触发运动；检查IO或其他主站覆盖')
        # 先清触发位，再写本次位移，最后上升沿。超时不重发5F，避免重复行程。
        n.checked_write(0x6040, 0x004F, 2)
        n.checked_write(0x607A, delta, 4, signed=True)
        self.start_position, self.expected = start, expected
        self.active = True
        self.deadline = time.monotonic() + self.cfg.timeout
        n.checked_write(0x6040, 0x005F, 2)
        LOG.info('相对定位已触发：%+.3f mm / %+d inc，起点%d，预计终点%d，速度%g rpm',
                 direction * self.cfg.distance_mm, delta, start, expected, self.cfg.rpm)

    def monitor(self):
        status = self.n.read(0x6041)
        if status & 8:
            raise RuntimeError(f'故障状态字0x{status:04X}')
        if getattr(self.n.bus, 'emergency', None):
            raise RuntimeError(self.n.bus.emergency)
        if not self.enabled:
            if status & 4:
                raise RuntimeError('程序等待期间驱动器被外部使能')
            if not self.stationary_samples or time.monotonic()-self.stationary_samples[-1][0] >= .1:
                self.sample_stationary()
            return
        if not status & 4:
            raise RuntimeError('使能意外丢失')
        if self.n.read(0x6061, signed=True) != 1 or self.n.read(0x6060, signed=True) != 1:
            raise RuntimeError('工作模式被修改，停止控制')
        position = self.n.read(0x6063, signed=True)
        rpm = self.n.read(0x606C, signed=True) * 1875 / (512 * self.cfg.encoder)
        # 快照必须保留取消使能之前的观测；松轴后60F4等对象可能被驱动器清零。
        self.last_observation = {
            'time': datetime.now().astimezone().isoformat(),
            'status': status, 'target_reached': bool(status & 0x400),
            'position_inc': position, 'rpm': rpm, 'expected_inc': self.expected,
            'endpoint_error_inc': None if self.expected is None else self.expected - position,
        }
        now = time.monotonic()
        if now - self.last_report >= 1 or self.active and now >= self.deadline:
            following = self.diagnostic_read(0x60F4, signed=True)
            current = self.diagnostic_read(0x6078, signed=True)
            demand = self.diagnostic_read(0x606B, signed=True)
            self.last_observation.update(following_error_inc=following,
                                         current_raw=current, velocity_demand_raw=demand)
            LOG.info('状态0x%04X，到位位=%d，位置%d inc，速度%.2f rpm，终点差%s inc，'
                     '驱动器跟随误差%s inc，电流原始值%s，速度需求原始值%s，%s',
                     status, bool(status & 0x400), position, rpm,
                     self.last_observation['endpoint_error_inc'], following, current, demand,
                     '定位中' if self.active else '到位保持')
            self.last_report = now
        if not self.active:
            return
        # 不能只看bit10：它可能保留上一次到位状态，必须同时验证本次终点与速度。
        if status & 0x400 and abs(position - self.expected) <= 20 and abs(rpm) <= 1:
            self.active = False
            actual_mm = (position - self.start_position) / self.cfg.encoder * self.cfg.lead_mm
            LOG.info('定位完成：实际位移%+.4f mm；保持使能，等待下一条命令', actual_mm)
        elif now >= self.deadline:
            error = self.expected - position
            error_mm = error / self.cfg.encoder * self.cfg.lead_mm
            raise TimeoutError(f'定位超时：当前位置{position}，预计{self.expected}，'
                               f'终点偏差{error} inc（{error_mm:+.4f} mm），'
                               f'到位位={bool(status & 0x400)}；参见日志中的跟随误差、电流和速度需求')

    def snapshot(self, reason, path):
        record = {'time': datetime.now().astimezone().isoformat(), 'reason': reason,
                  'node': self.n.node, 'active': self.active, 'expected': self.expected,
                  'settings': vars(self.cfg), 'last_enabled_observation': self.last_observation}
        for index, sub, signed in (
            (0x6040, 0, False), (0x6041, 0, False),
            (0x2010, 3, False), (0x2010, 4, False),
            (0x2010, 5, False), (0x2010, 6, False),
            (0x2010, 10, False), (0x2010, 1, False), (0x2010, 2, False),
            (0x2020, 15, False), (0x6060, 0, True),
            (0x6061, 0, True), (0x6063, 0, True), (0x606C, 0, True),
            (0x607A, 0, True), (0x6081, 0, False), (0x6083, 0, False),
            (0x6084, 0, False), (0x603F, 0, False), (0x1001, 0, False),
            (0x60F4, 0, True), (0x6078, 0, True), (0x6073, 0, False),
            (0x6065, 0, False), (0x6067, 0, False),
            (0x60FB, 1, False), (0x60FB, 2, False), (0x60FB, 3, False),
            (0x60F9, 1, False), (0x60F9, 2, False),
            (0x2601, 0, False), (0x2602, 0, False), (0x2680, 0, False),
            (0x60FD, 0, False), (0x6410, 3, False)):
            try:
                record[f'{index:04X}:{sub:02X}'] = self.n.read(index, sub, signed=signed)
            except Exception as exc:
                record[f'{index:04X}:{sub:02X}'] = f'读取失败: {exc}'
                # 总线超时后不再等待其他16个超时；保留失败点。
                if isinstance(exc, (TimeoutError, OSError)):
                    break
        with path.open('a', encoding='utf-8') as stream:
            stream.write(json.dumps(record, ensure_ascii=False) + '\n')
        LOG.error('诊断快照：%s', json.dumps(record, ensure_ascii=False))



def setup_logging():
    directory = Path.home() / '.ros' / 'rc_can1_logs'
    directory.mkdir(parents=True, exist_ok=True)
    stamp = datetime.now().strftime('%Y%m%d-%H%M%S-%f')
    LOG.setLevel(logging.DEBUG)
    handler = logging.FileHandler(directory / f'position-{stamp}.log', encoding='utf-8')
    handler.setFormatter(logging.Formatter('%(asctime)s %(levelname)s %(message)s'))
    LOG.addHandler(handler)
    return directory / f'faults-{stamp}.jsonl'
