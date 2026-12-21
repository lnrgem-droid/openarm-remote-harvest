"""Bound retries to disable only; startup probes cannot write motion commands."""
import unittest
from unittest.mock import patch, MagicMock
from test_position_control import FakeNode
from test_ch7 import params
from rc_chassis_control.lift_control import LiftWorker
from rc_chassis_control.rc_normalize import ChannelMap
from rc_chassis_control.lift_driver.position_control import PositionMotor, Settings
from rc_chassis_control.lift_driver.canopen_node7 import Node, SdoError

class StartupHandshakeTests(unittest.TestCase):
    def setUp(self):
        self.clock = 1000.
        for name, effect in [('monotonic', lambda: self.clock), ('sleep', self.advance)]:
            p = patch('rc_chassis_control.lift_driver.position_control.time.'+name, side_effect=effect)
            p.start(); self.addCleanup(p.stop)

    def advance(self, seconds):
        self.clock += seconds

    def test_lost_ack_with_confirmed_disable_needs_no_resend(self):
        n = FakeNode(10000)
        original = n.checked_write
        def lost(*args, **kwargs):
            original(*args, **kwargs)
            raise TimeoutError('ack lost after applying disable')
        n.checked_write = lost
        with patch.object(n, 'read', wraps=n.read) as reads:
            m = PositionMotor(n, Settings()); m.enabled = m.active = True
            m.stop()
        self.assertEqual(len(n.writes), 1)
        self.assertIn(0x6040, [c.args[0] for c in reads.call_args_list])
        self.assertIn(0x6041, [c.args[0] for c in reads.call_args_list])
        self.assertFalse(m.enabled or m.active)

    def test_lost_write_retries_then_confirms(self):
        n = FakeNode(10000); original = n.checked_write
        calls = []
        n.values[0x6040] = 15
        def lost_once(*args, **kwargs):
            calls.append(args)
            if len(calls) == 1: raise TimeoutError('write lost')
            return original(*args, **kwargs)
        n.checked_write = lost_once
        PositionMotor(n, Settings()).stop()
        self.assertEqual(len(calls), 2)
        self.assertTrue(all(c[:2] == (0x6040, 6) for c in calls))

    def test_unconfirmed_status_stops_at_three_attempts(self):
        n = FakeNode(10000)
        def unconfirmed(*args, **kwargs):
            n.writes.append(args); n.values[0x6040] = 6; n.values[0x6041] |= 4
        n.checked_write = unconfirmed
        m = PositionMotor(n, Settings()); m.enabled = True
        with self.assertRaisesRegex(TimeoutError, '3 attempts'):m.stop()
        self.assertEqual(len(n.writes), 3)
        self.assertTrue(m.enabled)

    def test_readback_timeout_is_bounded(self):
        n = FakeNode(10000)
        n.read = MagicMock(side_effect=TimeoutError('read lost'))
        with self.assertRaisesRegex(TimeoutError, '3 attempts'):
            PositionMotor(n, Settings()).stop()
        self.assertEqual(len(n.writes), 3)

    def test_abort_is_not_hidden_by_retries(self):
        n = FakeNode(10000)
        n.checked_write = MagicMock(side_effect=SdoError('SDO abort'))
        with self.assertRaises(SdoError):PositionMotor(n, Settings()).stop()
        self.assertEqual(n.checked_write.call_count, 1)

    def make_worker(self):
        mapping = ChannelMap('switch', dict(upper=200, middle=1000, lower=1800))
        bus = MagicMock(); bus.__enter__.return_value = bus
        return LiftWorker(mapping, params(lift_enable_output=True, lift_can_interface='can1'), bus_factory=lambda: bus)

    def test_failed_readonly_probes_send_no_cleanup_write(self):
        w = self.make_worker()
        with patch('rc_chassis_control.lift_control.GuardedNode.read', side_effect=TimeoutError('probe lost')) as read, \
             patch('rc_chassis_control.lift_control.PositionMotor') as motor, \
             patch('rc_chassis_control.lift_control.setup_logging'):
            w.run()
        self.assertEqual(read.call_count, 3)
        motor.assert_not_called()
        self.assertEqual(w.motor_state, 'FAULT')

    def test_successful_probe_precedes_motor_startup(self):
        w = self.make_worker(); events = []
        def read(*args, **kwargs):
            events.append('probe')
            if len(events) == 1: raise TimeoutError('first probe lost')
            return 0x4231
        def startup():events.append('startup');w.closing.set()
        with patch('rc_chassis_control.lift_control.GuardedNode.read', side_effect=read), \
             patch('rc_chassis_control.lift_control.PositionMotor') as motor, \
             patch('rc_chassis_control.lift_control.setup_logging'):
            motor.return_value.startup.side_effect = startup
            w.run()
        self.assertEqual(events, ['probe','probe','startup'])
        self.assertIsNone(w.failed)

    def test_trigger_timeout_transmits_exactly_once(self):
        class Bus:
            def __init__(bus):bus.sent=[]
            def poll(bus):self.advance(.1);return []
            def send(bus, identifier, data):bus.sent.append((identifier, data))
        bus=Bus()
        with self.assertRaises(TimeoutError):Node(bus, 7).write(0x6040, 0x005F, 2)
        self.assertEqual(len(bus.sent), 1)
        self.assertEqual(bus.sent[0][1][4:6], b'\x5f\x00')
