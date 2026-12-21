"""Offline regression on the Jetson Python runtime; no device or robot connection."""
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import threading
import time
from unittest.mock import patch

import numpy as np
import pyarrow as pa
import pyarrow.parquet as pq

SCRIPTS = Path(__file__).resolve().parent
if SCRIPTS.name == "tests":
    SCRIPTS = SCRIPTS.parent / "scripts"
sys.path.insert(0, str(SCRIPTS))

from episode_sync import PAIR_FILE, ROLES, publish, read
import jetson_orbbec_rgbd_service as camera
from jetson_record_manager import Recorder

INTERVAL = 33_333_333
T = 1_800_000_000_000_000_000


def fixture(root, case):
    (root/"data/chunk-000").mkdir(parents=True)
    for name in ("meta", "rgb_raw", "depth_raw"):
        (root/name).mkdir()
    counts = {}
    stamps = [T+i*INTERVAL for i in range(90)]
    if case == "joint_gap":
        del stamps[30:41]
    pq.write_table(pa.table({"joint_unix_ns": stamps, "timestamp": [(t-T)/1e9 for t in stamps],
                             "observation.state": [[0.]*16]*len(stamps),
                             "action": [[0.]*16]*len(stamps)}), root/"data/chunk-000/file-000.parquet")
    publish(root/"meta/info.json", dict(format="openarm_rgbd_staging_v1", pairing_version=1,
                                        total_frames=len(stamps), started_unix_ns=T))
    publish(root/"capture-ready.json", {"unix_ns":T})
    for r in ROLES:
        ids = list(range(90))
        if case == "late" and r == "chest":
            ids = ids[15:]
        if case == "gap" and r == "right_wrist":
            del ids[30:46]
        counts[r] = len(ids)
        with (root/"depth_raw"/f"{r}.jsonl").open("w") as f:
            for j,i in enumerate(ids):
                e = dict(role=r, frame_sequence=i, host_realtime_ns=T+i*INTERVAL, width=640, height=480,
                         aligned_depth_to_rgb=True, rgb_offset_bytes=j*921600, offset_bytes=j*614400,
                         nbytes=614400, rgb_nbytes=921600)
                f.write(json.dumps(e)+"\n")
        for path,nbytes in ((root/"rgb_raw"/f"{r}.rgb24",921600), (root/"depth_raw"/f"{r}.u16le",614400)):
            with path.open("wb") as f:
                f.truncate(nbytes*len(ids))
                for j,i in enumerate(ids):
                    f.seek(j*nbytes)
                    f.write(bytes([i]))
    publish(root/"rgbd-complete.json",dict(dataset_root=str(root), complete=True, written=counts,
                                          dropped=dict.fromkeys(ROLES,0)))


def gate(parent):
    temp = parent/"gate"
    dataset = temp/"lerobot"
    dataset.mkdir(parents=True)
    m = Recorder(temp, runtime_dir=temp/"runtime", storage_root=temp)
    m.active_marker = temp/"active"
    m.error_marker = temp/"error"
    class Alive:
        def poll(self):
            return None
    m.process = Alive()
    m.phase = "starting"
    worker = threading.Thread(target=m._activate_depth_spool, args=(dataset, 0), daemon=True)
    worker.start()
    def until(predicate):
        deadline = time.monotonic()+3
        while not predicate():
            assert time.monotonic()<deadline, "readiness transition timed out"
            time.sleep(.01)
    until(m.active_marker.exists)
    spool = camera.DepthSpooler(ROLES)
    def frame(r, sequence, mono):
        return (dict(role=r, frame_sequence=sequence, host_monotonic_ns=mono, host_realtime_ns=time.time_ns()),
                np.zeros((480,640,3),np.uint8),np.zeros((480,640,1),np.uint16))
    with patch.object(camera,"ACTIVE_MARKER",m.active_marker), patch.object(camera,"ERROR_MARKER",m.error_marker):
        spool.update({r:frame(r,1,0) for r in ROLES})
        assert not any(spool.written.values())
        until(lambda: "关节状态" in m.waiting)
        start = time.monotonic()
        seq = 1
        waiting = False
        while time.monotonic()-start < .52:
            seq += 1
            publish(dataset/"joint-progress.json", dict.fromkeys(("关节状态","遥操指令"),time.time_ns()))
            spool.update({r:frame(r,seq,time.monotonic_ns()) for r in ROLES[:2]})
            waiting |= m.waiting == ["胸前"]
            assert m.phase == "starting"
            time.sleep(.03)
        assert waiting
        for _ in range(12):
            seq += 1
            publish(dataset/"joint-progress.json", dict.fromkeys(("关节状态","遥操指令"),time.time_ns()))
            spool.update({r:frame(r,seq,time.monotonic_ns()) for r in ROLES})
            if m.phase == "recording":
                break
            time.sleep(.03)
        until(lambda:m.phase == "recording")
        m.active_marker.unlink()
        spool.update({})
        assert read(dataset/"rgbd-complete.json")["complete"]
        worker.join(2)


def export(root, output, depth=False, ok=True):
    args = [sys.executable, str(SCRIPTS/"convert_recording_to_openarm_dataset.py"), str(root), str(output)]
    if depth:
        args.append("--with-depth")
    run = subprocess.run(args,capture_output=True,text=True)
    assert (run.returncode == 0) == ok, run.stderr
    assert output.exists() == ok


def check_case(parent, case):
    ep = parent/case
    root = ep/"lerobot"
    fixture(root,case)
    m = Recorder(ep, runtime_dir=ep/"runtime", storage_root=parent)
    m.camera_status_path = ep/"unused-status"
    m.active_episode = dict(episode_id="test_episode_0001", episode_number=1, task_group="test",
                            episode_root=str(ep),lerobot_root=str(root),camera_roles=list(ROLES),
                            requested_result="success", started_unix_s=T/1e9, stop_unix_ns=T+89*INTERVAL)
    m._finalize_episode(0)
    episode = read(ep/"episode.json")
    plan = read(root/PAIR_FILE)
    q = episode["data_quality"]
    assert q == plan["quality"] and episode["result"]=="success"
    assert q["usable"] == episode["valid"] == (case in {"normal","late"})
    assert q["raw_rows"] == (79 if case == "joint_gap" else 90)
    assert q["trim_head"] == (15 if case=="late" else 0) and q["trim_tail"] == 0
    assert all(c["checked"]==q["retained"] for c in q["cameras"].values())
    if case=="gap":
        assert len(q["anomalies"])==1 and q["anomalies"][0]["frames"]==10 and q["anomalies"][0]["role"]=="right_wrist"
    if case=="joint_gap":
        assert q["anomalies"][0]["role"]=="joint"
    if case=="late":
        import cv2
        for depth in (False,True):
            output = ep/("RGBD" if depth else "RGB")
            export(root,output,depth)
            assert read(output/PAIR_FILE)==plan
        j = plan["rows"][0]
        for role, name in zip(ROLES,("wrist_left","wrist_right","chest")):
            img = cv2.imread(str(ep/"RGBD/aligned_depth"/name/f"{j['joint_unix_ns']}.png"),cv2.IMREAD_UNCHANGED)
            assert img.dtype==np.uint16 and img[0,0]==15
            files = [ep/d/"episodes/0/cameras"/name/f"{j['joint_unix_ns']}.jpeg" for d in ("RGB","RGBD")]
            assert files[0].read_bytes()==files[1].read_bytes()
    if case=="gap":
        export(root,ep/"RGB",ok=False)
        export(root,ep/"RGBD",depth=True,ok=False)
    print(case, q["message"], flush=True)



def joint_recorder(parent):
    import pty
    from websockets.sync.server import serve
    from websockets.exceptions import ConnectionClosed
    root = parent/"live-joints"
    start = threading.Event()
    connected = threading.Event()
    stale = time.time_ns()
    sent = set()
    def peer(ws):
        connected.set()
        try:
            while True:
                t = time.time_ns() if start.is_set() else stale
                sent.add(t)
                side = {"position":[0.]*8, "joint_stamp_ns":[t]*8}
                action = {"left":[0.]*8,"right":[0.]*8,"valid":True,"recv_time":t/1e9,
                          "side_recv_time":dict.fromkeys(("left","right"),t/1e9),
                          "side_stamp_ns":dict.fromkeys(("left","right"),t)}
                ws.send(json.dumps({"type":"state","data":{"left_arm":side,"right_arm":side,"teleop_action":action}}))
                time.sleep(.015)
        except ConnectionClosed:
            pass
    with serve(peer,"127.0.0.1",0) as server:
        endpoint = "ws://127.0.0.1:" + str(server.socket.getsockname()[1])
        thread = threading.Thread(target=server.serve_forever,daemon=True)
        thread.start()
        master, slave = pty.openpty()
        proc = subprocess.Popen([sys.executable,str(SCRIPTS/"record_openarm_fast_staging.py"),
                                 "--root",str(root),"--task","RIGHT_PULL_LOG","--ws-url",endpoint],
                                stdin=slave,stdout=subprocess.PIPE,stderr=subprocess.STDOUT)
        os.close(slave)
        try:
            assert connected.wait(10)
            time.sleep(.35)
            assert read(root/"joint-progress.json") == {"关节状态":0,"遥操指令":0}
            start.set()
            time.sleep(1.6)
            os.write(master,b"q")
            log = proc.communicate(timeout=8)[0]
            assert proc.returncode==0, log
        finally:
            if proc.poll() is None:
                proc.kill()
                proc.wait()
            os.close(master)
            server.shutdown()
        tab = pq.read_table(root/"data/chunk-000/file-000.parquet")
        stamps = tab["joint_unix_ns"].to_pylist()
        assert 30 <= len(stamps) <= 58 and len(stamps)==len(set(stamps))
        assert stale not in stamps and set(stamps) <= sent
        assert tab["joint_stamp_ns"][0].as_py()==[stamps[0]]*16
        assert tab["action_stamp_ns"][0].as_py()==[stamps[0]]*2
        print("模拟只读桥：旧状态被拒绝，关节及动作源时间戳逐行一致",flush=True)



def wait_for_receipt(parent):
    ep = parent/"slow-close"
    root = ep/"lerobot"
    fixture(root,"normal")
    receipt = root/"rgbd-complete.json"
    saved = receipt.read_bytes()
    receipt.unlink()
    m = Recorder(ep,runtime_dir=ep/"private",storage_root=parent)
    m.active_marker = ep/"test.active"
    m.active_marker.write_text(str(root))
    m.camera_status_path = ep/"unused-status"
    m.dataset_root = str(root)
    m._finalizing = m.spool_requested = True
    m.active_episode = dict(episode_id="test_episode_0001", episode_number=1,task_group="test",
                            episode_root=str(ep),lerobot_root=str(root),camera_roles=list(ROLES),
                            requested_result="failure",started_unix_s=T/1e9,stop_unix_ns=T+89*INTERVAL)
    joint_finished = threading.Event()
    class JointWriter:
        def wait(self):
            assert joint_finished.wait(2)
            return 0
    worker = threading.Thread(target=m._clear_marker_when_recording_exits,args=(JointWriter(),0))
    worker.start()
    assert m.active_marker.exists() and not (ep/"episode.json").exists()
    joint_finished.set()
    time.sleep(.25)
    assert m.phase=="stopping" and not (ep/"episode.json").exists()
    receipt.write_bytes(saved)
    worker.join(5)
    result=read(ep/"episode.json")
    assert result["result"]=="failure" and result["data_quality"]["usable"] and not result["valid"]
    print("关节退出且相机回执到达后才封口；任务失败和质量通过可同时保存",flush=True)


if __name__ == "__main__":
    with tempfile.TemporaryDirectory(prefix="openarm-sync-test-") as tmp:
        parent = Path(tmp)
        joint_recorder(parent)
        gate(parent)
        wait_for_receipt(parent)
        for case in ("normal","late","gap","joint_gap"):
            check_case(parent,case)
