"""Offline route tests. No camera, ROS or mounted drive required."""
from collections import deque
import csv
import json
from pathlib import Path
import tempfile
import threading
import unittest

import cv2
import numpy as np

from rgbd_inputs import OdomReader
import route
from visual_route import calibration, motion


class RouteTest(unittest.TestCase):
    def setUp(self):
        self.meta = dict(id="sample", status="complete", fps=30, duration_s=10.2,
                         first_frame_host_monotonic_ns=100, keyframes=[
                             dict(video_frame_index=i * 30, video_time_s=i) for i in (1, 5, 9)])
        self.rows = []
        for i in range(51):
            dx = -.02 if 10 < i <= 20 else (.02 if 30 < i <= 40 else 0.)
            self.rows.append(dict(ns=i*200_000_000+100, index=6*i,
                                  motion=dict(delta=[dx, 0., 0.], rot=[0., 0., 0.], n=60) if i else None))

    def test_out_and_back(self):
        r, track = route.analyse(self.meta, self.rows)
        self.assertEqual(r["position_m"], 0.)
        self.assertEqual(r["distance_m"], .4)
        self.assertEqual([m["position_m"] for m in r["marks"]], [0., .2, 0.])
        self.assertEqual([m["stop"] for m in r["marks"]], [1, 2, 3])
        self.assertEqual(len(track), 51)

    def test_bad_tracking(self):
        self.rows[12]["motion"] = None
        with self.assertRaisesRegex(ValueError, "跟踪失败"):
            route.analyse(self.meta, self.rows)

    def test_clock_gap(self):
        self.rows[10]["ns"] = self.rows[9]["ns"]
        with self.assertRaisesRegex(ValueError, "时间索引"):
            route.analyse(self.meta, self.rows)

    def test_exports_do_not_overwrite(self):
        with tempfile.TemporaryDirectory() as d:
            p = Path(d)/"sample"
            p.mkdir()
            r = route.save(p, self.meta, self.rows)
            self.assertEqual(json.loads((p/"route/summary.json").read_text()), r)
            with (p/"route/keyframes.csv").open(encoding="utf-8-sig") as f:
                self.assertEqual(len(list(csv.reader(f))), 4)
            self.assertNotIn("/*REPORTS*/[]", (p/"route/report.html").read_text())
            with self.assertRaises(FileExistsError):
                route.save(p, self.meta, self.rows)

    def test_odom_stale_and_future(self):
        reader = OdomReader.__new__(OdomReader)
        reader.lock = threading.Lock()
        reader.rows = deque([{"received_ns":10}, {"received_ns":500_000_000}])
        self.assertIsNone(reader.at(9))
        self.assertEqual(reader.at(10_000_010)["age_ms"], 10.)
        self.assertIsNone(reader.at(250_000_000))

    def test_translation_and_no_features(self):
        K, dist = calibration({"cameras":{"chest":{"serial":"CHEST_SERIAL_EXAMPLE"}}, "width":640,"height":480})
        img = np.random.default_rng(423).integers(0,256,(240,320),dtype=np.uint8)
        moved = cv2.warpAffine(img, np.float32([[1,0,-5],[0,1,0]]), (320,240))
        depth = np.full((480,640), 750, np.uint16)
        m = motion(img, moved, depth, K, dist)
        self.assertAlmostEqual(m["delta"][0], .75*10/K[0,0], delta=.003)
        self.assertIsNone(motion(img*0, moved*0, depth, K, dist))
