"""Synthetic capture-container regression checks. No hardware connections."""
import json
import tempfile
import unittest
from pathlib import Path

import numpy as np

from model import ROLES
from observations import episode


def fixture(root, golden=None):
    import pyarrow as pa
    import pyarrow.parquet as pq

    for name in ("meta","data/chunk-000","depth_raw","rgb_raw"):
        (root/name).mkdir(parents=True)
    t0 = 1700000000000000000
    times = [t0+i*33333333 for i in range(4)]
    state = golden["state"].tolist() if golden is not None else [[.05]*16]*4
    human = golden["recorded_action_chunk"][:,0].tolist() if golden is not None else state
    pq.write_table(pa.table({"joint_unix_ns":times, "joint_stamp_ns":[[t]*16 for t in times],
                             "action_stamp_ns":[[t]*2 for t in times],"observation.state":state,"action":human}),
                   root/"data/chunk-000/file-000.parquet")
    (root/"meta/info.json").write_text(json.dumps(dict(started_unix_ns=t0,total_frames=4,
        format="openarm_rgbd_staging_v1",task="RIGHT_PULL_LOG",pairing_version=1)))
    pairs = [dict(raw_row=i,joint_unix_ns=t,camera_index={},camera_unix_ns={},camera_sequence={}) for i,t in enumerate(times)]
    for r in ROLES:
        with (root/"depth_raw"/f"{r}.jsonl").open("w") as out, (root/"rgb_raw"/f"{r}.rgb24").open("wb") as pixels:
            images = golden[r] if golden is not None else np.zeros((4,480,640,3),dtype=np.uint8)
            for i,t in enumerate(times):
                pairs[i]["camera_index"][r],pairs[i]["camera_unix_ns"][r],pairs[i]["camera_sequence"][r]=i,t,i
                print(json.dumps(dict(role=r,width=640,height=480,rgb_nbytes=921600,rgb_offset_bytes=i*921600,
                                      host_realtime_ns=t,frame_sequence=i)),file=out)
                pixels.write(images[i].tobytes())
    (root/"rgbd-complete.json").write_text('{"complete":true}')
    (root/"frame-pairs.json").write_text(json.dumps(dict(rows=pairs)))


class Inputs(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.root = Path(self.temp.name)
        fixture(self.root)

    def test_raw(self):
        rows = list(episode(self.root))
        self.assertEqual(len(rows),4)
        self.assertTrue(all(r["scored"] and not r["rejected"] for r in rows))
        self.assertEqual(rows[2]["images"]["chest"].shape,(480,640,3))

    def test_mismatched_pair(self):
        p=self.root/"frame-pairs.json"
        plan=json.loads(p.read_text())
        plan["rows"][1]["camera_sequence"]["chest"]=8
        p.write_text(json.dumps(plan))
        with self.assertRaisesRegex(ValueError,"配对表"):
            list(episode(self.root))

    def test_old_action_timestamp(self):
        import pyarrow as pa
        import pyarrow.parquet as pq
        p=self.root/"data/chunk-000/file-000.parquet"
        tab=pq.read_table(p)
        stamps=tab["action_stamp_ns"].to_pylist()
        stamps[1]=stamps[0]
        pq.write_table(tab.set_column(tab.schema.get_field_index("action_stamp_ns"),"action_stamp_ns",pa.array(stamps)),p)
        self.assertFalse(list(episode(self.root))[1]["scored"])

    def test_no_partial_rgb(self):
        (self.root/"rgb_raw/chest.rgb24").write_bytes(b"")
        with self.assertRaisesRegex(ValueError,"长度"):
            list(episode(self.root))

    def test_no_eight_axis(self):
        import pyarrow as pa
        import pyarrow.parquet as pq
        p=self.root/"data/chunk-000/file-000.parquet"
        tab=pq.read_table(p)
        pq.write_table(tab.set_column(tab.schema.get_field_index("action"),"action",pa.array([[0]*8]*4)),p)
        with self.assertRaisesRegex(ValueError,"16 维"):
            list(episode(self.root))


if __name__=="__main__":
    unittest.main()
