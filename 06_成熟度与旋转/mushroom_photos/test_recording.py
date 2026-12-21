"""Local regression tests. No camera, SSH, ROS, robot or external disk access."""
import json
from pathlib import Path
from tempfile import TemporaryDirectory
import time
import unittest
from unittest.mock import patch

import cv2
import numpy as np

from depth_codec import read_depth
from photos import Station
from recording import FPS, GAP_NS
from rgbd_inputs import RGBD, ROLES, SIDES


def load(path):
    return json.loads(path.read_text())


class RecorderTest(unittest.TestCase):
    def setUp(self):
        cv2.setNumThreads(1)
        dest = TemporaryDirectory()
        self.addCleanup(dest.cleanup)
        self.root = Path(dest.name)
        self.now = 10_000_000_000
        clock = patch("time.monotonic_ns", side_effect=lambda: self.now)
        clock.start()
        self.addCleanup(clock.stop)
        self.station = Station(self.root, "测试")
        self.addCleanup(self.station.close, "测试收尾")

    def frames(self, roles=ROLES, level=50):
        return {r: RGBD({"role": r, "host_monotonic_ns": self.now, "serial": r, "width": 640, "height": 480,
                         "depth_scale_mm_per_unit": 1, "rgb_depth_pair_delta_us": 460},
                        np.full((480, 640, 3), level, np.uint8),
                        np.full((480, 640), 256 + level, np.uint16)) for r in roles}

    def joints(self, value=0.1):
        return {s: [{"host_monotonic_ns": self.now, "side": s, "position": [value] * 7 + [.01]}] for s in SIDES}

    def start(self, view="chest"):
        return self.station.action("start", {"shutter_ms": 1796908857000, "view": view})["session"]

    def wait_index(self, index):
        deadline = time.monotonic() + 6
        while time.monotonic() < deadline:
            count, row = self.station.clip.preview()
            if row and row.index == index:
                return self.station.preview()["token"]
            time.sleep(.01)
        self.fail(f"frame {index} unavailable, written {count} · " + self.station.clip.error)

    def test_freeze_and_mark_displayed_frame(self):
        frames, feedback = self.frames(), self.joints()
        self.station.update(frames, feedback)
        session = self.start("all")
        token = self.wait_index(0)
        feedback["left"][0]["position"][0] = 5
        self.now += 100_000_000
        self.station.update(self.frames(level=120), self.joints(.7))
        self.wait_index(3)
        data = dict(session=session, token=token, shutter_ms=1796908857123)
        self.station.action("mark", data)
        with self.assertRaisesRegex(ValueError, "已经保存"):
            self.station.action("mark", data)
        self.now += 100_000_000
        self.station.update(self.frames(level=180), {}, joint_error="反馈已中断")
        data["token"] = self.wait_index(6)
        self.station.action("mark", data)
        self.station.action("stop", data)
        path = self.root / session
        info = load(path / "session.json")
        self.assertEqual(info["status"], "complete")
        self.assertEqual(info["video_frames"], 7)
        self.assertEqual(info["repeated_frames"], 4)
        rows = [json.loads(line) for line in (path / "frames.jsonl").read_text().splitlines()]
        self.assertEqual([row["repeated_from"] for row in rows], [None, 0, 0, None, 3, 3, None])
        self.assertEqual([k["video_frame_index"] for k in info["keyframes"]], [0, 6])
        pose = load(path / "initial_joints.json")
        self.assertEqual(pose["arms"]["left"]["position"][0], .1)
        for key in info["keyframes"]:
            folder = path / key["path"]
            self.assertEqual(load(folder / "joints.json"), pose)
            i = key["video_frame_index"]
            for role in ROLES:
                image = cv2.imread(str(folder / f"{role}_rgb.png"))
                self.assertEqual(int(image[0, 0, 0]), 50 if i == 0 else 180)
                depth = cv2.imread(str(folder / f"{role}_depth_mm.png"), -1)
                self.assertEqual(depth.dtype, np.uint16)
                np.testing.assert_array_equal(depth, read_depth(path, rows[i]["cameras"][role]))
        for role in ROLES:
            for kind in ("rgb", "rgbd"):
                video = cv2.VideoCapture(str(path / f"{role}_{kind}.avi"))
                try:
                    self.assertEqual(video.get(cv2.CAP_PROP_FPS), FPS)
                    for i in range(7):
                        self.assertTrue(video.read()[0])
                    self.assertFalse(video.read()[0])
                finally:
                    video.release()

    def test_chest_only_and_new_clip(self):
        self.station.update(self.frames(["chest"]), self.joints(.25))
        with self.assertRaisesRegex(ValueError, "左腕"):
            self.start("all")
        previous = self.start()
        with self.assertRaises(ValueError):
            self.start()
        self.station.action("stop", {"session": previous})
        self.assertEqual(len(list((self.root / previous).glob("*.avi"))), 2)
        self.now += 5_000_000_000
        self.station.update(self.frames(), self.joints(.52))
        session = self.start()
        with self.assertRaises(ValueError):
            self.station.action("stop", {"session": previous})
        self.station.action("stop", {"session": session})
        self.assertNotEqual(previous, session)
        self.assertEqual(load(self.root / session / "initial_joints.json")["arms"]["right"]["position"][0], .52)

    def test_reject_invalid_start(self):
        for invalid in ({}, {"right": []}, self.joints(float("nan"))):
            self.station.update(self.frames(), invalid)
            with self.assertRaisesRegex(ValueError, "关节"):
                self.start()
        old = self.joints()
        self.now += 170_000_000
        self.station.update(self.frames(), old)
        with self.assertRaisesRegex(ValueError, "关节"):
            self.start()
        frames = self.frames()
        frames["chest"].depth[:] = 0
        self.station.update(frames, self.joints())
        with self.assertRaisesRegex(ValueError, "RGB-D"):
            self.start()
        self.station.update(self.frames(), self.joints())
        with patch("recording.MIN_FREE", 2**63), self.assertRaises(OSError):
            self.start()
        self.assertEqual(list(self.root.iterdir()), [])

    def test_slow_encoder_preserves_order_and_drains_on_stop(self):
        import recording
        encode = recording.encode_frame

        def stagger(frame):
            if int(frame.rgb[0, 0, 0]) % 4 == 0:
                time.sleep(.02)
            return encode(frame)

        with patch("recording.encode_frame", side_effect=stagger):
            initial = self.now
            self.station.update(self.frames(["chest"], 0), self.joints())
            session = self.start()
            for index in range(1, 24):
                self.now = initial + round(index * 1e9 / FPS)
                self.station.update(self.frames(["chest"], index), {})
            self.station.action("stop", {"session": session})
        folder = self.root / session
        meta = load(folder / "session.json")
        self.assertEqual((meta["status"], meta["video_frames"], meta["repeated_frames"]), ("complete", 24, 0))
        rows = [json.loads(line) for line in (folder / "frames.jsonl").read_text().splitlines()]
        self.assertEqual(len(rows), 24)
        for i, row in enumerate(rows):
            self.assertEqual(row["frame_index"], i)
            self.assertEqual(int(read_depth(folder, row["cameras"]["chest"])[0, 0]), 256 + i)

    def test_device_clock_with_jitter_and_real_gap(self):
        start = self.now
        for i, (host_ms, sensor_us) in enumerate([(0, 0), (59, 33396), (67, 66792), (135, 133584)]):
            self.now = start + host_ms * 1_000_000
            frames = self.frames(["chest"], i)
            frames["chest"].header["rgb_device_timestamp_us"] = sensor_us
            self.station.update(frames, self.joints())
            if i == 0:
                session = self.start()
        self.station.action("stop", {"session": session})
        info = load(self.root / session / "session.json")
        self.assertEqual((info["captured_groups"], info["video_frames"], info["repeated_frames"]), (4, 5, 1))
        self.assertEqual(info["camera_timing"]["chest"]["intervals_over_50ms"], 1)

    def test_async_wrist_uses_each_frame_once(self):
        current = self.frames()
        self.station.update(current, self.joints())
        session = self.start("all")
        for role in ("chest", "left_wrist", "chest", "right_wrist", "left_wrist", "right_wrist"):
            self.now += 10_000_000
            current.update(self.frames([role]))
            self.station.update(current, {})
        self.station.action("stop", {"session": session})
        rows = [json.loads(row) for row in (self.root / session / "frames.jsonl").read_text().splitlines()]
        self.assertEqual(len(rows), 3)
        for role in ROLES:
            stamps = [r["cameras"][role]["host_monotonic_ns"] for r in rows]
            self.assertEqual(len(set(stamps)), 3)

    def test_preview_keeps_capture_size(self):
        import base64
        frames = self.frames()
        self.station.update(frames, self.joints())
        for role, data in self.station.preview()["images"].items():
            image = cv2.imdecode(np.frombuffer(base64.b64decode(data), np.uint8), cv2.IMREAD_COLOR)
            self.assertEqual(image.shape[:2], (180, 240) if role == "chest" else (90, 120))
            self.assertEqual(frames[role].rgb.shape, (480, 640, 3))

    def test_native_overlay_matches_reference(self):
        import recording
        if recording._blend is None:
            self.skipTest("未安装可选的 blend.so")
        bgr = np.random.default_rng(3).integers(0, 256, (256, 256, 3), dtype=np.uint8)
        depth = np.arange(65536, dtype=np.uint16).reshape(256, 256)
        actual = recording.overlay(bgr, depth)
        with patch("recording._blend", None):
            np.testing.assert_array_equal(actual, recording.overlay(bgr, depth))

    def test_camera_gap_is_not_success(self):
        self.station.update(self.frames(), self.joints())
        session = self.start()
        token = self.wait_index(0)
        self.now += 450_000_000
        with self.assertRaises(ValueError):
            self.station.action("mark", dict(shutter_ms=1796908857999, token=token, session=session))
        self.now += GAP_NS
        self.station.update({}, {})
        self.assertIsNone(self.station.clip)
        self.assertEqual(load(self.root / session / "session.json")["status"], "interrupted")
        self.assertTrue(self.station.preview()["failed"])


if __name__ == "__main__":
    unittest.main()
