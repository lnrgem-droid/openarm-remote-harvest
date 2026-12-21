"""离线测试：不打开串口，不连接电机。"""
import queue
import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

from rc_chassis_control.lift_driver.position_control import PositionMotor, Settings


class Bus:
    emergency = None

    def __init__(self):
        self.frames = []

    def send(self, identifier, data):
        self.frames.append((identifier, data))


class FakeNode:
    node = 7

    def __init__(self, encoder=65536):
        self.bus = Bus()
        self.values = {0x6040: 6, 0x6041: 0x4231, 0x6060: 1, 0x6061: 0,
                       0x6063: 500, 0x606C: 0, 0x6080: 5001,
                       0x2601: 0, 0x2602: 0}
        self.encoder = encoder
        self.writes = []
        self.trigger_timeout = False

    def read(self, index, sub=0, signed=False):
        if index == 0x6410 and sub == 3:
            return self.encoder
        return self.values.get(index, 0)

    def checked_write(self, index, value, size, sub=0, signed=False):
        self.writes.append((index, value, size, signed))
        self.values[index] = value
        if index == 0x6040:
            if value == 6:
                self.values[0x6041] &= ~4
                self.values[0x6061] = 0
            elif value in (15, 79, 95):
                self.values[0x6041] |= 4
                self.values[0x6061] = 1
            if value == 95 and self.trigger_timeout:
                raise TimeoutError('模拟5F应答丢失')


class PositionTests(unittest.TestCase):
    def setUp(self):
        # 使连续采样/等待使用可控时间；测试仍不实际等待或连接硬件。
        self.clock = 1000.0
        monotonic = patch('rc_chassis_control.lift_driver.position_control.time.monotonic', side_effect=lambda: self.clock)
        sleep = patch('rc_chassis_control.lift_driver.position_control.time.sleep', side_effect=self.advance)
        monotonic.start()
        sleep.start()
        self.addCleanup(monotonic.stop)
        self.addCleanup(sleep.stop)

    def advance(self, seconds):
        self.clock += seconds

    def make_motor(self):
        n = FakeNode()
        m = PositionMotor(n, Settings(encoder=65536))
        m.startup()
        n.writes.clear()
        return m, n

    def test_units(self):
        c = Settings(encoder=65536)
        c.validate()
        self.assertEqual(c.counts, 655360)
        self.assertEqual(c.velocity_raw, 4294967)
        self.assertEqual(c.accel_raw, 4295)
        self.assertEqual(c.decel_raw, 4295)
        self.assertEqual(Settings(distance_mm=5, encoder=65536).counts, 32768)
        self.assertGreater(c.timeout, 7.0)

    def test_invalid_configuration(self):
        for field, value in [('distance_mm', float('nan')), ('rpm', float('inf')),
                             ('encoder', 0), ('lead_mm', 0), ('decel', -1),
                             ('distance_mm', 1e12)]:
            with self.subTest(field=field), self.assertRaises(ValueError):
                Settings(**{field: value}).validate()

    def test_stationary_position_accepts_small_speed_feedback_noise(self):
        n = FakeNode(10000)
        n.values[0x606C] = round(-1.59 * 512 * 10000 / 1875)
        m = PositionMotor(n, Settings())
        m.ensure_stationary()
        self.assertGreaterEqual(self.clock, 1000.5)
        self.assertEqual(n.writes, [])

    def test_position_drift_blocks_start_even_if_speed_reports_zero(self):
        n = FakeNode(10000)
        original = n.read

        def drifting_read(index, sub=0, signed=False):
            if index == 0x6063:
                n.values[index] += 2
            return original(index, sub, signed)

        n.read = drifting_read
        m = PositionMotor(n, Settings())
        with self.assertRaisesRegex(RuntimeError, '未确认电机静止'):
            m.ensure_stationary()
        self.assertEqual(n.writes, [])

    def test_high_speed_with_frozen_position_is_not_treated_as_stationary(self):
        n = FakeNode(10000)
        n.values[0x606C] = round(20 * 512 * 10000 / 1875)
        with self.assertRaisesRegex(RuntimeError, '未确认电机静止'):
            PositionMotor(n, Settings()).ensure_stationary()

    def test_encoder_mismatch_never_enables(self):
        n = FakeNode(10000)
        m = PositionMotor(n, Settings(encoder=65536))
        with self.assertRaisesRegex(RuntimeError, '分辨率不一致'):
            m.startup()
        self.assertEqual([v for i, v, *_ in n.writes if i == 0x6040], [6])

    def test_real_device_10000_counts_default_and_signed_moves(self):
        cfg = Settings()
        self.assertEqual(cfg.encoder, 10000)
        self.assertEqual(cfg.counts, 100000)
        self.assertEqual(cfg.velocity_raw, 655360)
        self.assertEqual(cfg.accel_raw, 655)
        self.assertEqual(cfg.decel_raw, 655)
        self.assertEqual(Settings(distance_mm=5).counts, 5000)
        n = FakeNode(10000)
        m = PositionMotor(n, cfg)
        m.startup()
        for direction in (1, -1):
            m.command(direction)
            self.assertEqual(n.writes[-3:], [
                (0x6040, 0x4F, 2, False),
                (0x607A, direction * 100000, 4, True),
                (0x6040, 0x5F, 2, False)])
            m.stop()

    def test_relative_positive_order_and_units(self):
        m, n = self.make_motor()
        m.command(1)
        writes = [(i, v) for i, v, *_ in n.writes]
        self.assertIn((0x6081, 4294967), writes)
        self.assertNotIn(0x60FF, [i for i, v in writes])
        self.assertEqual(writes[-3:], [(0x6040, 0x4F), (0x607A, 655360), (0x6040, 0x5F)])
        self.assertEqual(m.expected, 655860)
        self.assertTrue(m.active)
        self.assertEqual(n.bus.frames[0][1], bytes((1, 7)))

    def test_negative_target_is_signed_velocity_positive(self):
        m, n = self.make_motor()
        m.command(-1)
        self.assertIn((0x607A, -655360, 4, True), n.writes)
        self.assertIn((0x6081, 4294967, 4, False), n.writes)

    def test_device_that_does_not_accept_0007_enables_directly_with_000f(self):
        m, n = self.make_motor()
        original = n.checked_write

        def device_write(index, value, size, sub=0, signed=False):
            if index == 0x6040 and value == 7:
                raise RuntimeError('6040:00 readback 6 != 7')
            original(index, value, size, sub, signed)

        n.checked_write = device_write
        m.command(1)
        controls = [v for i, v, *_ in n.writes if i == 0x6040]
        self.assertEqual(controls, [0x000F, 0x004F, 0x005F])
        self.assertTrue(m.enabled)
        self.assertTrue(m.active)

    def test_enable_status_not_confirmed_never_writes_target_or_trigger(self):
        m, n = self.make_motor()
        original = n.checked_write

        def device_write(index, value, size, sub=0, signed=False):
            original(index, value, size, sub, signed)
            if index == 0x6040 and value == 0x000F:
                n.values[0x6041] &= ~4

        n.checked_write = device_write
        with self.assertRaisesRegex(TimeoutError, '未确认使能状态'):
            m.command(1)
        self.assertFalse(m.active)
        self.assertFalse(m.enabled)
        self.assertNotIn(0x607A, [i for i, *_ in n.writes])
        self.assertEqual([v for i, v, *_ in n.writes if i == 0x6040], [0x000F])

    def test_stale_target_reached_does_not_complete_new_move(self):
        m, n = self.make_motor()
        m.command(1)
        n.values[0x6041] |= 0x400
        m.monitor()
        self.assertTrue(m.active)
        n.values[0x6063] = m.expected
        m.monitor()
        self.assertFalse(m.active)
        self.assertTrue(m.enabled)
        # 相同方向可再次移动一个相对行程。
        previous = m.expected
        m.command(1)
        self.assertEqual(m.expected, previous + 655360)

    def test_busy_direction_is_ignored_and_zero_disables(self):
        m, n = self.make_motor()
        m.command(1)
        count = len(n.writes)
        m.command(-1)
        self.assertEqual(len(n.writes), count)
        m.command(0)
        self.assertEqual(n.writes[-1], (0x6040, 6, 2, False))
        self.assertFalse(m.active)
        self.assertFalse(m.enabled)

    def test_lost_trigger_response_is_not_retried(self):
        m, n = self.make_motor()
        n.trigger_timeout = True
        with self.assertRaises(TimeoutError):
            m.command(1)
        self.assertEqual(sum(i == 0x6040 and v == 95 for i, v, *_ in n.writes), 1)

    def test_fault_mode_override_timeout_detected(self):
        for kind in ('fault', 'mode', 'timeout', 'emcy'):
            with self.subTest(kind=kind):
                m, n = self.make_motor()
                m.command(1)
                if kind == 'fault':
                    n.values[0x6041] |= 8
                elif kind == 'mode':
                    n.values[0x6061] = 3
                elif kind == 'timeout':
                    m.deadline = 0
                else:
                    n.bus.emergency = 'EMCY 0x2310'
                with self.assertRaises((RuntimeError, TimeoutError)):
                    m.monitor()

    def test_timeout_snapshot_preserves_feedback_before_disable(self):
        m, n = self.make_motor()
        m.command(1)
        n.values[0x6063] = m.expected - 1457
        n.values[0x60F4] = 1457
        n.values[0x6078] = 100
        m.deadline = 0
        with self.assertRaisesRegex(TimeoutError, '1457 inc'):
            m.monitor()
        m.stop()
        n.values[0x60F4] = 0  # 模拟松轴后跟随误差清零。
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / 'fault.jsonl'
            m.snapshot('test timeout', path)
            record = json.loads(path.read_text(encoding='utf-8'))
        self.assertEqual(record['60F4:00'], 0)
        cached = record['last_enabled_observation']
        self.assertEqual(cached['following_error_inc'], 1457)
        self.assertEqual(cached['endpoint_error_inc'], 1457)
        self.assertEqual(cached['current_raw'], 100)
        self.assertFalse(cached['target_reached'])






if __name__ == '__main__':
    unittest.main()
