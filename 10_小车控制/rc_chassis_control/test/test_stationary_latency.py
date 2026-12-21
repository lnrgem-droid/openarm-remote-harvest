"""Validate prewarmed stationarity without hardware or real sleeps."""
import unittest
from unittest.mock import patch
from test_position_control import FakeNode
from rc_chassis_control.lift_driver.position_control import PositionMotor, Settings

class StationaryLatencyTests(unittest.TestCase):
    def setUp(self):
        self.clock = 1000.
        self.sleeps = []
        for name, value in [('monotonic', lambda: self.clock), ('sleep', self.sleep)]:
            p = patch('rc_chassis_control.lift_driver.position_control.time.'+name, side_effect=value)
            p.start()
            self.addCleanup(p.stop)
        self.node = FakeNode(encoder=10000)
        self.motor = PositionMotor(self.node, Settings())

    def sleep(self, seconds):
        self.sleeps.append(seconds)
        self.clock += seconds

    def warm(self):
        for _ in range(7):
            self.motor.monitor()
            self.clock += .11

    def test_warm_history_avoids_half_second_wait(self):
        self.warm()
        before = self.clock
        self.motor.ensure_stationary()
        self.assertLess(self.clock-before, .1)
        self.assertFalse(self.sleeps)

    def test_cold_and_stale_history_still_wait(self):
        for stale in (False, True):
            self.motor.stationary_samples.clear()
            if stale:
                self.warm()
                self.clock += .3
            before = self.clock
            self.motor.ensure_stationary()
            self.assertGreaterEqual(self.clock-before, .5)

    def test_fresh_movement_invalidates_old_stationary_history(self):
        self.warm()
        self.node.values[0x6063] += 100
        before = self.clock
        self.motor.ensure_stationary()
        self.assertGreaterEqual(self.clock-before, .5)

    def test_current_speed_is_checked_before_reusing_history(self):
        self.warm()
        self.node.values[0x606C] = round(20*512*10000/1875)
        with self.assertRaises(RuntimeError):
            self.motor.ensure_stationary()
        self.assertEqual(self.node.writes, [])

    def test_move_and_stop_clear_history(self):
        self.warm()
        self.motor.command(1)
        self.assertFalse(self.motor.stationary_samples)
        self.motor.stop()
        self.assertFalse(self.motor.stationary_samples)

    def test_idle_sampling_is_rate_limited(self):
        self.motor.monitor()
        for _ in range(10):
            self.motor.monitor()
        self.assertEqual(len(self.motor.stationary_samples), 1)
