"""Offline right wrist analysis. Never called from the command path."""
import hashlib
from pathlib import Path
import subprocess
import tempfile
import numpy as np

URDF = 'a6cc839c6aec8b3702f7c3e8fea1d11cebc85d159980b4ea76dc2d81f6a9783f'
MESHES = {
    'link5_symp.stl': '678a2802906eff7b45a836d2f34a2d8e51def50b6599376968f888e05c72739e',
    'link7_symp.stl': '434f207f21f75f5f0bd604e390b8e5bc7b62b619265222846770e06b3f9b5cfb',
}


def verified(path, expected):
    data = Path(path).read_bytes()
    if hashlib.sha256(data).hexdigest() != expected:
        raise ValueError(f'未匹配的几何文件 {path}')
    return data


def check_meshes(urdf, mesh_dir):
    verified(urdf, URDF)
    files = [Path(mesh_dir) / name for name in MESHES]
    for path in files:
        data = verified(path, MESHES[path.name])
    # In link5 coordinates J6 and J7 intersect at (0,0,120.5).
    # Rotation about either axis moves any link7 point by at most R * |dq|.
    triangles = np.frombuffer(data, offset=84, dtype=[('normal','<3f4'),
                              ('points','<9f4'), ('attribute','<u2')])
    vertices = triangles['points'].reshape(-1, 3).astype(float)
    radius = np.linalg.norm(vertices - [0, 0, 558.5], axis=1).max()
    return files, float(np.ceil(radius * 1000) / 1000)


def distances(files, q):
    """Deduplicate across episodes, but never interpolate across their boundaries."""
    q = np.asarray(q, dtype=float)
    if q.ndim < 2 or q.shape[-1] != 2 or not q.size or not np.isfinite(q).all():
        raise ValueError('需要有限的 J6、J7 角度对')
    unique, inv = np.unique(q.reshape(-1, 2), axis=0, return_inverse=True)
    source = Path(__file__).with_name('wrist_distance.cpp')
    with tempfile.TemporaryDirectory() as directory:
        program = Path(directory) / 'wrist'
        flags = subprocess.check_output(['pkg-config','--cflags','--libs','fcl'], text=True)
        subprocess.run(['g++', '-O2', source, *flags.split(), '-o', program], check=True)
        result = subprocess.check_output([program, *files], text=True,
            input=''.join(f'{x:.17g} {y:.17g}\n' for x, y in unique))
    values = np.array([float(line) for line in result.splitlines()])
    if len(values) != len(unique) or not np.isfinite(values).all():
        raise ValueError('网格距离计算不完整')
    # FCL may report -1 for intersection. It is not a penetration depth.
    return np.maximum(values[inv], 0.).reshape(q.shape[:-1])


def linear_bounds(q, distances_mm, radius_mm):
    """Lower bounds per segment under joint-linear interpolation only."""
    q = np.asarray(q, float)
    d = np.asarray(distances_mm, float)
    if (q.shape != d.shape + (2,) or d.ndim == 0 or d.shape[-1] < 2
            or not np.isfinite(q).all() or not np.isfinite(d).all()
            or not np.isfinite(radius_mm) or radius_mm <= 0):
        raise ValueError('轨迹、距离或半径无效')
    loss = np.abs(np.diff(q, axis=-2)).sum(axis=-1) * radius_mm / 2
    return np.minimum(d[..., 1:], d[..., :-1]) - loss


def check_box(center_distance_mm, radius_mm, half_width_rad):
    """Upper bound, never a lower bound or a clearance approval."""
    widths = np.asarray(half_width_rad, float)
    if (widths.shape != (2,) or not np.isfinite(widths).all() or np.any(widths < 0)
            or not np.isfinite(radius_mm) or radius_mm <= 0
            or not np.isfinite(center_distance_mm) or center_distance_mm <= 0):
        raise ValueError('起姿范围或几何参数无效')
    return float(center_distance_mm + radius_mm * widths.sum())


if __name__ == '__main__':
    import argparse
    import json
    cli = argparse.ArgumentParser(description='右腕 link5/link7 离线复核，不读取或控制实机')
    cli.add_argument('urdf', type=Path)
    cli.add_argument('mesh_dir', type=Path)
    cli.add_argument('site', type=Path)
    cli.add_argument('episodes', type=Path, help='右拉起姿复核.npz')
    args = cli.parse_args()
    files, radius = check_meshes(args.urdf, args.mesh_dir)
    start = json.loads(args.site.read_text())['_draft']['live_start_review']
    live = start['right_arm_rad'][5:7]
    median = start['training_median_rad'][5:7]
    with np.load(args.episodes, allow_pickle=False) as z:
        q = np.concatenate([z['wrist_171'], z['wrist_129']]).transpose(0, 2, 1, 3)
        cut = len(z['wrist_171'])
    d = distances(files, np.vstack([[live, median], q.reshape(-1, 2)]))
    lower = linear_bounds(q, d[2:].reshape(q.shape[:-1]), radius)
    print(json.dumps(dict(live_mm=d[0], median_mm=d[1],
                          start_box_upper_mm=check_box(d[1], radius, [start['tolerance_rad']]*2),
                          first_batch_state_action_lower_mm=lower[:cut].min((0, 2)).tolist(),
                          second_batch_state_action_lower_mm=lower[cut:].min((0, 2)).tolist()),
                     allow_nan=False, indent=2))
