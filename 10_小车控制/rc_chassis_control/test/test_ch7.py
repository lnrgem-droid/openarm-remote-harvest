import time
import sys
from types import SimpleNamespace
import unittest
from unittest.mock import patch

from rc_chassis_control.rc_calibrate import Frame, Parser, crc16
from rc_chassis_control.rc_normalize import ChannelMap
from rc_chassis_control.lift_control import LiftSwitch, LiftWorker, GuardedNode, Cancelled


def frame(raw=1000, stamp=1., flags=0):
    values=[1000]*18
    values[6]=raw
    return Frame(tuple(values), flags, stamp)


def params(**overrides):
    result=dict(rc_timeout=.3, neutral_hold=.3, lift_enable_output=False,
                lift_can_interface='', lift_node_id=7, lift_distance_mm=100., lift_rpm=240.,
                lift_accel=4., lift_decel=4., lift_encoder=10000, lift_lead_mm=10., serial_port='can0')
    result.update(overrides)
    return result


class LiftTests(unittest.TestCase):
    def setUp(self):
        # 仅为测试夹具，不作为实机校准值提供。
        self.mapping=ChannelMap('switch', dict(upper=200, middle=1000, lower=1800))
        self.switch=LiftSwitch(self.mapping)

    def step(self, raw, now):
        return self.switch.update(frame(raw, now), now)

    def arm(self):
        self.step(1000, 1.)
        self.step(1000, 1.31)
        self.assertTrue(self.switch.armed)

    def trigger(self, raw=200):
        self.arm()
        self.assertEqual(self.step(raw, 1.4), 0)
        return self.step(raw, 1.51)

    def test_startup_direction_never_moves_without_center(self):
        for i in range(100):
            self.assertEqual(self.step(200, 1+i*.02), 0)

    def test_up_positive_down_negative_and_debounce(self):
        self.assertEqual(self.trigger(), 1)
        self.switch=LiftSwitch(self.mapping)
        self.assertEqual(self.trigger(1800), -1)

    def test_held_direction_is_one_version_and_middle_disables(self):
        worker=LiftWorker(self.mapping, params())
        for raw, now in [(1000,1.),(1000,1.31),(200,1.4),(200,1.51)]:
            worker.offer(frame(raw, now),now)
        version=worker.version
        self.assertEqual(worker.direction, 1)
        for i in range(100):
            worker.offer(frame(200, 2+i*.02), 2+i*.02)
        self.assertEqual(worker.version, version)
        worker.offer(frame(1000, 5.),5.)
        self.assertEqual(worker.direction, 0)
        self.assertGreater(worker.version, version)

    def test_direct_reverse_stops_and_requires_center(self):
        self.trigger()
        self.assertEqual(self.step(1800, 2.),0)
        self.assertEqual(self.step(1800, 3.),0)
        self.step(1000,4.)
        self.step(1000,4.31)
        self.step(1800,4.4)
        self.assertEqual(self.step(1800,4.51),-1)

    def test_invalid_transition_cancels_and_cannot_restart_held(self):
        self.trigger()
        self.assertEqual(self.step(600,2.),0)
        self.assertEqual(self.switch.state,'INVALID_SWITCH')
        self.assertEqual(self.step(200,3.),0)

    def test_loss_stale_flags_serial_error_all_cancel(self):
        for value in (None, frame(200,0), frame(200,2,4), frame(200,2,8)):
            self.switch=LiftSwitch(self.mapping)
            self.trigger()
            self.assertEqual(self.switch.update(value,2.),0)
            self.assertEqual(self.step(200,2.1),0)
        self.assertEqual(self.switch.update(frame(200,3),3,error='unplugged'),0)

    def test_uncalibrated_preview_and_enabled_rejected(self):
        worker=LiftWorker(None, params())
        worker.offer(frame(),1.)
        self.assertEqual(worker.status()['input_state'],'CH7_UNCALIBRATED')
        with self.assertRaises(ValueError):
            LiftWorker(None,params(lift_enable_output=True,lift_can_interface='/dev/motor'))
        with self.assertRaises(ValueError):
            LiftWorker(self.mapping,params(lift_enable_output=True))
        with self.assertRaises(ValueError):
            LiftWorker(self.mapping,params(lift_enable_output=True,lift_can_interface='can0'))

    def test_guard_cancels_old_version_and_stale_even_without_timer(self):
        worker=LiftWorker(self.mapping,params())
        worker.direction=1
        worker.version=2
        worker.fresh_until=time.monotonic()+10
        worker.guard(2)
        with self.assertRaises(Cancelled):
            worker.guard(1)
        worker.fresh_until=0
        with self.assertRaises(Cancelled):
            worker.guard(2)

    def test_trigger_guard_prevents_can_write_but_allows_disable(self):
        def cancelled():
            raise Cancelled('neutral')
        node=GuardedNode(object(),7,cancelled)
        node.guarded=True
        node.bus=SimpleNamespace(poll=lambda:[],write=lambda frame:None)
        with patch('rc_chassis_control.lift_control.Node.transmit') as write:
            with self.assertRaises(Cancelled):
                node.transmit(b'\x2b\x40\x60\x00\x5f\x00\x00\x00')
            write.assert_not_called()
            node.transmit(b'\x2b\x40\x60\x00\x06\x00\x00\x00')
            write.assert_called_once()

    def test_serial_parser_extracts_ch7_split_packet_and_rejects_crc(self):
        payload=b'\x55\xaa'+b''.join(v.to_bytes(2,'big') for v in [1000]*6+[1800]+[1000]*9)+b'\0'
        packet=payload+crc16(payload).to_bytes(2,'little')+b'\0'
        parser=Parser()
        self.assertEqual(parser.feed(packet[:13]),[])
        frames=parser.feed(packet[13:])
        self.assertEqual(frames[0].channels[6],1800)
        bad=bytearray(packet)
        bad[16]^=1
        self.assertEqual(parser.feed(bad),[])
        self.assertEqual(parser.bad_frames,1)

    def test_worker_holding_switch_never_repeats_completed_move(self):
        self.run_worker_scenario('hold')

    def test_worker_stale_signal_disables_without_timer_update(self):
        self.run_worker_scenario('stale')

    def test_worker_cancelled_preparation_disables_without_retry(self):
        self.run_worker_scenario('cancel')

    def run_worker_scenario(self, scenario):
        worker=LiftWorker(self.mapping,params(lift_enable_output=True,lift_can_interface='/dev/motor'))
        worker.direction=1
        worker.version=1
        worker.fresh_until=time.monotonic()+10
        motors=[]

        class Motor:
            def __init__(self, node, settings):
                self.node=node
                self.enabled=self.active=False
                self.commands=[]
                self.stops=self.polls=0
                motors.append(self)

            def startup(self):
                pass

            def command(self, direction):
                self.commands.append(direction)
                self.enabled=True
                if scenario=='cancel':
                    worker.direction=0
                    worker.version+=1
                    self.node.guard()

            def stop(self):
                self.enabled=self.active=False
                self.stops+=1

            def monitor(self):
                self.polls+=1
                if scenario=='stale' and self.polls==1:
                    worker.fresh_until=0
                if scenario=='stale' and self.polls==2:
                    if self.enabled:
                        raise AssertionError('stale motor still enabled')
                if self.polls==4:
                    worker.closing.set()

        port=SimpleNamespace(__enter__=lambda self:self,__exit__=lambda *args:None)
        class Port:
            def __enter__(self):
                return port
            def __exit__(self,*args):
                pass
        with patch('rc_chassis_control.lift_control.SocketCanBus',return_value=Port()), \
             patch('rc_chassis_control.lift_control.GuardedNode.read', return_value=0x4231), \
             patch('rc_chassis_control.lift_control.PositionMotor',Motor), \
             patch('rc_chassis_control.lift_control.setup_logging'):
            worker.run()
        self.assertIsNone(worker.failed)
        self.assertEqual(motors[0].commands,[1])
        self.assertGreaterEqual(motors[0].stops,1)
        self.assertFalse(motors[0].enabled)


if __name__ == '__main__':
    unittest.main()
