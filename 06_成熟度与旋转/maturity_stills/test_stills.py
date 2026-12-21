"""Offline tests. Only synthetic pixels and joint rows are used."""
import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import Mock, patch

import cv2
import numpy as np

from inputs import RGBD, ROLES
from photos import Station, images


NOW = 9_000_000_000


def frame(stamp, red):
    rgb = np.full((480, 640, 3), (red, 75, 120), np.uint8)
    depth = np.full((480, 640), 520, np.uint16)
    depth[:8] = 0
    header = dict(host_monotonic_ns=stamp, host_realtime_ns=stamp + 42,
                  rgb_device_timestamp_us=2333, depth_device_timestamp_us=2334,
                  rgb_depth_pair_delta_us=1, depth_scale_mm_per_unit=1)
    return RGBD(header, rgb, depth)


class TestPhoto(unittest.TestCase):
    def setUp(self):
        cv2.setNumThreads(1)
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.output = Path(temp.name)
        clock = patch('photos.time.monotonic_ns', return_value=NOW)
        self.clock = clock.start()
        self.addCleanup(clock.stop)
        self.reader = Mock()
        self.reader.process.poll.return_value = None
        self.update(NOW - 30_000_000, 4)
        self.station = Station(lambda: self.frames, self.reader, {r: r for r in ROLES}, "测试", self.output)

    def update(self, t, value):
        self.frames = {r: frame(t - i * 10_000_000, value) for i, r in enumerate(ROLES)}
        self.rows = {side: [dict(drive_sample_ns=t, host_monotonic_ns=t+500, position=[value]*8)]
                     for side in ('left', 'right')}
        self.reader.history.return_value = self.rows

    def shoot(self, preview, view="all"):
        return self.station.capture(dict(view=view, token=preview['token'], shutter_ms=1797651002000,
                                         stick_id=preview["stick"]["id"]))

    def test_grouping_switch_and_restart(self):
        legacy = self.output / "2026-12-11_095932_839000_c49d4cd4"
        legacy.mkdir()
        self.assertEqual(self.station.preview()['stick'], dict(id=1, groups=0))
        for index, view in enumerate(('chest', 'all'), 1):
            result = self.shoot(self.station.preview(), view)
            path = Path(result['saved'])
            self.assertEqual(path.parent.name, '菌棒_0001')
            self.assertTrue(path.name.startswith(f'第{index:03d}组_'))
            self.assertEqual(result['stick'], dict(id=1, groups=index))
            record = json.loads((path / 'joints.json').read_text())
            self.assertEqual((record['stick_id'], record['group_index']), (1,index))
        previous = self.station.preview()
        self.assertEqual(self.station.next_stick(previous)['stick'], dict(id=2, groups=0))
        with self.assertRaises(ValueError):
            self.station.next_stick(previous)
        with self.assertRaises(ValueError):
            self.shoot(previous)
        self.station = Station(lambda: self.frames, self.reader, {r: r for r in ROLES}, "测试", self.output)
        self.assertEqual(self.station.preview()['stick'], dict(id=2, groups=0))
        path = Path(self.shoot(self.station.preview())['saved'])
        self.assertEqual(path.parent.name, '菌棒_0002')
        self.assertTrue(path.name.startswith('第001组_'))
        self.assertEqual(len(list((self.output/'菌棒_0001').iterdir())),2)
        self.assertFalse(list(legacy.iterdir()))
        reopened = Station(lambda: self.frames, self.reader, {}, "测试", self.output)
        self.assertEqual(reopened.preview()['stick'], dict(id=2, groups=1))

    def test_failed_switch_keeps_current_stick(self):
        p = self.station.preview()
        with patch('photos.advance_stick', side_effect=OSError('写盘失败')):
            with self.assertRaises(OSError):
                self.station.next_stick(p)
        self.assertEqual(self.station.preview()['stick'], p['stick'])
        self.assertFalse(list(self.output.iterdir()))

    def test_switch_while_capturing_rejects_old_frame(self):
        p = self.station.preview()
        def change_stick():
            self.station.next_stick(p)
            return self.frames
        self.station.latest = change_stick
        with self.assertRaisesRegex(ValueError, '已切换'):
            self.shoot(p)
        self.assertFalse(list(self.output.rglob('joints.json')))

    def test_exact_view_and_fresh_pose(self):
        first = self.station.preview()
        self.assertEqual(first['issues'], {})
        self.assertEqual(set(first['images']), set(ROLES))
        self.assertTrue(all(set(p) == {'rgb', 'rgbd'} for p in first['images'].values()))
        self.update(NOW - 1_000_000, 8)
        second = self.station.preview()
        for p, val, view, count in [(first, 4, 'all', 3), (second, 8, 'chest', 1)]:
            result = self.shoot(p, view)
            path = Path(result['saved'])
            self.assertEqual(len(list(path.iterdir())), count * 3 + 1)
            data = json.loads((path / 'joints.json').read_text())
            self.assertEqual(data['position_units'], ['rad'] * 7 + ['m'])
            for side in ('left','right'):
                self.assertEqual(data['arms'][side]['position'], [val] * 8)
            for role in data['cameras']:
                pair = images(frame(NOW, val))
                for kind, pixels in pair.items():
                    saved = cv2.imread(str(path / f'{role}_{kind}.png'), -1)
                    self.assertEqual(saved.dtype, pixels.dtype)
                    self.assertTrue(np.array_equal(saved, pixels))
                self.assertTrue(np.array_equal(pair['rgbd'][:8], pair['rgb'][:8]))
            with self.assertRaises(ValueError):
                self.shoot(p, view)

    def test_missing_depth_or_out_of_sync(self):
        self.frames['left_wrist'].depth.fill(0)
        self.assertEqual(set(self.station.preview()['issues']), {'all'})
        self.frames['left_wrist'] = frame(NOW - 139_000_000, 5)
        self.assertIn('同步', self.station.preview()['issues']['all'])

    def test_missing_stale_or_invalid_joints(self):
        for rows in ([], [dict(host_monotonic_ns=NOW-190_000_000, position=[1]*8)],
                     [dict(host_monotonic_ns=NOW, position=[float('nan')]*8)]):
            self.rows['right'] = rows
            p = self.station.preview()
            self.assertEqual(set(p['issues']), {'chest','all'})
            with self.assertRaises(ValueError):
                self.shoot(p)
        self.assertFalse(list(self.output.iterdir()))

    def test_stale_preview(self):
        p = self.station.preview()
        self.clock.return_value += 2_000_000_000
        self.update(self.clock.return_value, 2)
        with self.assertRaisesRegex(ValueError, '过期'):
            self.shoot(p)

    def test_reader_exit_while_shooting(self):
        p = self.station.preview()
        self.reader.process.poll.return_value = 1
        with self.assertRaisesRegex(ValueError, '中断'):
            self.shoot(p)

    def test_failed_write_is_not_published(self):
        with patch('storage.write_bytes', side_effect=[None, OSError('测试写盘失败')]):
            with self.assertRaises(OSError):
                self.shoot(self.station.preview())
        self.assertFalse(list(self.output.iterdir()))
        self.assertEqual(self.station.preview()['stick'], dict(id=1, groups=0))


if __name__ == '__main__':
    unittest.main()
