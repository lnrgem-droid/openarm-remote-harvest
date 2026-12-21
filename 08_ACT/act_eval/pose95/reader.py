"""Read-only Jetson probe. The bridge subscription sends no commands."""
import hashlib
import json
from pathlib import Path
import time
from websockets.sync.client import connect

def send(**data):
    print(json.dumps(data, allow_nan=False), flush=True)

def main():
    root = Path('/media/nvidia/DATA_DISK1/OpenArm采集数据/openarm_harvest_sessions/mushroom_harvest_20261119_194219/episodes/right_pull')
    old = (root/'episode_0095/episode.json').read_bytes()
    if hashlib.sha256(old).hexdigest() != 'e18edcae0f608ceaf0d966ef235069b286393a3873a803989c269b0ac7d2d9ed':
        raise ValueError('第 95 条记录摘要已变化')
    target = json.loads(old)['collection_motion_at_start']['saved']
    ref = (Path.home()/'openarm-act-eval/library/14f960993fe901b820057d759c26d56f33467cf1f3502a62fa5f58abe7eaa935/reference/right_pull_100000_ranges.json').read_bytes()
    if hashlib.sha256(ref).hexdigest() != '7e79871f9a8f889524694f1a333df0f3c7baef2aafc0f6b92fcf6102f378931d':
        raise ValueError('模型参考摘要已变化')
    ref = json.loads(ref)
    if target['robot'] != 'OpenArm-v10-right' or len(target['actual']) != 8:
        raise ValueError('第 95 条不是完整的右臂记录')
    send(snapshot=target, median=ref['start_state_median'][8:15],
         grip=[ref['start_state_min'][15], ref['start_state_max'][15]])
    with connect('ws://127.0.0.1:9000', open_timeout=3, close_timeout=1) as ws:
        next_report = 0
        while True:
            packet = json.loads(ws.recv(timeout=2))
            if packet.get('type') != 'state' or time.monotonic() < next_report:
                continue
            next_report = time.monotonic() + .25
            right = packet['data']['right_arm']
            stamps = right['joint_stamp_ns']
            q = right['position']
            now = time.time_ns()
            if len(stamps)!=8 or len(q)!=8 or not all(0 <= now-t < 100_000_000 for t in stamps):
                send(error='反馈缺失或过期')
                continue
            saved = json.loads((Path.home()/'openarm-rgbd-runtime/right-start-pose.json').read_bytes())
            saved_left=json.loads((Path.home()/'openarm-rgbd-runtime/left-start-pose.json').read_bytes())
            matched=(saved==target and saved_left==json.loads(old)['collection_motion_at_start']['saved_left'])
            # The optional local diagnostic uses both arms from this same frame.
            left = packet['data'].get('left_arm') or {}
            stamps_left = left.get('joint_stamp_ns') or []
            left_q = left.get('position') or []
            if (len(stamps_left)!=8 or len(left_q)!=8
                    or not all(0 <= now-t < 100_000_000 for t in stamps_left)):
                left_q = None
            send(q=q, left=left_q, source='第 95 条' if matched else '非第 95 条',
                 age=round((now-min(stamps))/1e6,1))

if __name__=='__main__':
    try:
        main()
    except (BrokenPipeError,KeyboardInterrupt):
        pass
    except Exception as exc:
        send(error=str(exc)[:100])
