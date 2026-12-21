"""Exercise the latest-state sampler without any physical devices."""
import json
import threading
import time
import unittest
from unittest.mock import Mock

from observations import Live
from registry import ROLES
from sensor_input import DirectSensors, JOINT_PACKET


class LiveTiming(unittest.TestCase):
    def stream(self,positions):
        s=Live()
        s.ws=object()
        s.state_lock=threading.Lock()
        s.reader_error=None
        s.latest={}
        s.sub=Mock()
        now=time.time_ns()-5_000_000
        arms={side+"_arm":dict(position=positions, joint_stamp_ns=[now]*8) for side in ("left","right")}
        s.latest_state=dict(data=arms)
        frame=Mock(buffer=memoryview(bytes(921600)))
        queue=[(f"rgb/{r}".encode(),json.dumps(dict(role=r,rgb_format="rgb8",width=640,height=480,
               frame_sequence=1,rgb_device_timestamp_us=10,host_realtime_ns=now)).encode(),frame)
               for r in ROLES]
        s.sub.poll.side_effect=lambda ms: bool(queue)
        s.sub.recv_multipart.side_effect=lambda copy:queue.pop(0)
        return s,now

    def test_keeps_source_time_and_requires_new_camera_and_joint_samples(self):
        s,stamp=self.stream([0.]*8)
        row=s.sample(timeout=.02)
        self.assertEqual(row["oldest_ns"],stamp)
        self.assertEqual(len(row["state"]),16)
        self.assertEqual(row["images"]["chest"].shape,(480,640,3))
        with self.assertRaisesRegex(ValueError,"重复"):s.sample(timeout=.01)

    def test_stale_observation_is_counted_before_sampling_times_out(self):
        s,now=self.stream([0.]*8)
        for arm in s.latest_state["data"].values():
            arm["joint_stamp_ns"]=[now-90_000_000]*8
        with self.assertRaisesRegex(ValueError,"策略输入未配对"):
            s.sample(timeout=.025,policy=True)
        self.assertEqual(s.rejected_input_samples,1)

    def test_connected_bridge_without_joint_source(self):
        s,_=self.stream([])
        with self.assertRaisesRegex(ValueError,"左臂位置 0/8，右臂位置 0/8"):
            s.sample(timeout=.01)

    def test_reader_failure_invalidates_cached_state(self):
        s,_=self.stream([0.]*8)
        s.reader_error=OSError("disconnected")
        with self.assertRaisesRegex(ValueError,"读取中断"):s.sample(timeout=.02)

    def test_direct_joint_source_preserves_stamp_order_and_gripper_units(self):
        old,stamp=self.stream([0.]*8)
        s=DirectSensors("unused")
        s.sub=old.sub
        s.latest={}
        s.latest_state=None
        s.reader=Mock()
        s.reader.poll.return_value=None
        s.poller=Mock()
        s.joints=Mock()
        positions=[.1]*7+[.022]+[-.2]*7+[.011]
        s.joints.recv.side_effect=[JOINT_PACKET.pack(stamp-200, *positions),
                                   JOINT_PACKET.pack(stamp, *positions), BlockingIOError()]
        row=s.sample(timeout=.02,policy=True)
        self.assertEqual(row["state_ns"],[stamp]*16)
        self.assertEqual(row["oldest_ns"],stamp)
        self.assertEqual(row["state"],[.1]*7+[.5]+[-.2]*7+[.25])


if __name__=="__main__":unittest.main()
