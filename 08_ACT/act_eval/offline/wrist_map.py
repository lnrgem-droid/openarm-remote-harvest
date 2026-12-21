"""Generate distance samples for the read-only wrist diagnostic. No control interface."""
import argparse
import hashlib
import json
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np

if __package__:
    from . import wrist_review
else:
    import wrist_review

APP = Path(__file__).resolve().parents[1]
FIXTURE = '51b461cec284579cb9a972fcd1fd672a23abd9aaea02cc3b4e708881a355f25c'


def grid(low, high, shape):
    low, high = np.asarray(low), np.asarray(high)
    step = (high-low)/shape
    axes = [a + (np.arange(n)+.5)*h for a,n,h in zip(low, shape, step)]
    return np.stack(np.meshgrid(*axes,indexing="ij"),axis=-1)


def generate(pack, output):
    fixture = json.loads(wrist_review.verified(APP/'pose95/review_fixture.json', FIXTURE))
    urdf = pack/'运行参数/follower-running.urdf'
    meshes = pack/'openarm-remote-harvest/ros2_robot/src/openarm_description/meshes/arm/v10/collision'
    files, radius = wrist_review.check_meshes(urdf, meshes)
    tree = ET.parse(urdf)
    # The pinned URDF mirrors link5/link7 on the left across Y. Reflection
    # changes the sign of both rotation angles in right-wrist coordinates.
    for side in ['right','left']:
        for k in [5,7]:
            mesh=tree.find(f"link[@name='openarm_{side}_link{k}']/collision/geometry/mesh")
            scale = np.fromstring(mesh.get('scale'),sep=' ')
            if not np.array_equal(scale, [.001,.001 if side=='right' else -.001,.001]):
                raise ValueError("腕部镜像不匹配")
    limits=[tree.find(f"joint[@name='openarm_right_joint{k}']/limit") for k in (6,7)]
    lo, hi = [np.array([float(v.get(attr)) for v in limits]) for attr in ('lower','upper')]
    s = fixture['scene']['right']
    if not np.array_equal(lo,s['lower_rad'][-2:]) or not np.array_equal(hi,s['upper_rad'][-2:]):
        raise ValueError('模型关节范围不一致')
    q = np.array([fixture['archived'][13:15],fixture['measured'][5:7],fixture['command'][5:7]])
    # A denser grid over the entire Cartesian product of the archived wrist
    # ranges (all pairings, not only equal-progress interpolation).
    low = np.floor(q.min(0)*1000)/1000
    high = np.ceil(q.max(0)*1000)/1000
    full = grid(lo,hi,(64,128))
    detail = grid(low,high,(64,64))
    left = -np.array(fixture['archived'][5:7])
    # Points on joint limits are diagnostic witnesses, never suggested targets.
    corners = np.array([[i,j] for i in (lo[0],hi[0]) for j in (lo[1],hi[1])])
    data = np.vstack((full.reshape(-1,2),detail.reshape(-1,2),q,left,corners))
    values = wrist_review.distances(files,data)
    if values.shape != (len(data),) or np.any(values>1e4):
        raise ValueError('网格距离结果异常')
    a, b = full.size//2, (full.size+detail.size)//2
    with output.open('xb') as f:
        np.savez_compressed(f, lo=lo,hi=hi,low=low,high=high,radius=radius,
            full=values[:a].reshape(full.shape[:2]),detail=values[a:b].reshape(detail.shape[:2]),
            right_q=q, left_q=-left, right_d=values[b:b+3],left_d=values[b+3],
            corners=values[b+4:], urdf=wrist_review.URDF, fixture=FIXTURE)
    print('SHA256',hashlib.sha256(output.read_bytes()).hexdigest())
    print('grid samples',a,b-a,'full max',values[:a].max(),'detail min',values[a:b].min())
    print('archived / measured / command / left / corners',values[b:])


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('pack',type=Path)
    parser.add_argument('output',type=Path)
    args = parser.parse_args()
    generate(args.pack,args.output)
