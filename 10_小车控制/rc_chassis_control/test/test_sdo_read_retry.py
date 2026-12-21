"""Exercise real SDO exchanges with dropped replies and a virtual clock."""
import unittest
from collections import Counter
from unittest.mock import patch
from rc_chassis_control.lift_driver.canopen_node7 import Node, SdoError
from rc_chassis_control.lift_driver.position_control import PositionMotor, Settings
from rc_chassis_control.lift_control import GuardedNode, Cancelled

class Bus:
    emergency = None
    def __init__(self, clock):
        self.clock=clock; self.frames=[]; self.pending=[]; self.drops=Counter()
        self.values={0x6040:15,0x6041:0x4237,0x6060:1,0x6061:1,0x6063:500,0x606C:0}
        self.abort=False; self.invalid=False; self.drop_download=False
    def poll(self):
        self.clock[0]+=.01
        replies,self.pending=self.pending,[]
        return replies
    def send(self,identifier,data):
        self.frames.append((identifier,data))
        index=int.from_bytes(data[1:3],'little')
        if data[0]==0x40:
            if self.drops[index]:self.drops[index]-=1;return
            if self.abort:reply=b'\x80'+data[1:4]+(0x06020000).to_bytes(4,'little')
            else:reply=bytes((0x42 if self.invalid else 0x43,))+data[1:4]+self.values.get(index,0).to_bytes(4,'little',signed=True)
        else:
            self.values[index]=int.from_bytes(data[4:],'little',signed=True)
            if self.drop_download:return
            reply=b'\x60'+data[1:4]+bytes(4)
        self.pending.append((0x587,reply))

class SdoReadRetryTests(unittest.TestCase):
    def setUp(self):
        self.clock=[1000.]
        def sleep(seconds):self.clock[0]+=seconds
        for name,effect in [('monotonic',lambda:self.clock[0]),('sleep',sleep)]:
            p=patch('rc_chassis_control.lift_driver.canopen_node7.time.'+name,side_effect=effect)
            p.start();self.addCleanup(p.stop)
        self.bus=Bus(self.clock);self.node=Node(self.bus,7)
    def requests(self,index):
        return [d for _,d in self.bus.frames if d[0]==0x40 and int.from_bytes(d[1:3],'little')==index]
    def test_first_reply_lost_then_read_recovers(self):
        self.bus.drops[0x6061]=1
        self.assertEqual(self.node.read(0x6061),1)
        self.assertEqual(len(self.requests(0x6061)),2)
        self.assertTrue(all(d[0]==0x40 for _,d in self.bus.frames))
    def test_two_lost_replies_recover_on_third_attempt_with_signed_value(self):
        self.bus.drops[0x6063]=2;self.bus.values[0x6063]=-123
        self.assertEqual(self.node.read(0x6063,signed=True),-123)
        self.assertEqual(len(self.requests(0x6063)),3)
    def test_permanent_loss_is_bounded_and_reports_attempt_count(self):
        self.bus.drops[0x6061]=100;start=self.clock[0]
        with self.assertRaisesRegex(TimeoutError,'read timeout after 3 attempts'):
            self.node.read(0x6061)
        self.assertEqual(len(self.requests(0x6061)),3)
        self.assertLess(self.clock[0]-start,.7)
    def test_cancellation_blocks_a_retry_before_transmission(self):
        self.bus.drops[0x6061]=1
        node=GuardedNode(self.bus,7,lambda:None)
        def guard():
            if self.bus.frames:raise Cancelled('CH7 returned to neutral')
        node.read_guard=guard
        with self.assertRaises(Cancelled):node.read(0x6061)
        self.assertEqual(len(self.requests(0x6061)),1)
    def test_abort_is_not_retried(self):
        self.bus.abort=True
        with self.assertRaises(SdoError):self.node.read(0x6061)
        self.assertEqual(len(self.requests(0x6061)),1)
    def test_invalid_response_is_not_retried(self):
        self.bus.invalid=True
        with self.assertRaises(SdoError):self.node.read(0x6061)
        self.assertEqual(len(self.requests(0x6061)),1)
    def test_lost_trigger_ack_never_repeats_trigger(self):
        self.bus.drop_download=True
        with self.assertRaises(TimeoutError):self.node.checked_write(0x6040,0x005F,2)
        self.assertEqual(len(self.bus.frames),1)
        self.assertEqual(self.bus.frames[0][1][4:6],b'\x5f\x00')
    def test_lost_trigger_readback_retries_only_readback(self):
        self.bus.drops[0x6040]=100
        with self.assertRaises(TimeoutError):self.node.checked_write(0x6040,0x005F,2)
        writes=[d for _,d in self.bus.frames if d[0]!=0x40]
        self.assertEqual(len(writes),1)
        self.assertEqual(len(self.requests(0x6040)),3)
    def test_motion_monitor_survives_a_lost_6061_reply_without_writes(self):
        self.bus.drops[0x6061]=1
        node=GuardedNode(self.bus,7,lambda:None);node.read_guard=lambda:None
        motor=PositionMotor(node,Settings());motor.enabled=True;motor.active=True
        motor.expected=100000;motor.deadline=1010
        motor.monitor()
        self.assertTrue(motor.enabled and motor.active)
        self.assertEqual(len(self.requests(0x6061)),2)
        self.assertTrue(all(d[0]==0x40 for _,d in self.bus.frames))
