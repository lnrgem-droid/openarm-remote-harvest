"""Read-only, offline review of the pinned episode and archived V10 collision models."""
import argparse
import gzip
import hashlib
import io
import itertools
import json
from pathlib import Path
import shlex
import subprocess
import sys
import tempfile
import xml.etree.ElementTree as ET

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
from geometry import Scene, finite, rotation


def require(ok, message):
    if not ok:
        raise ValueError(message)


def vec(st):
    return finite(list(map(float, st.split())), (3,))


def transform(rot=np.eye(3), delta=np.zeros(3)):
    t = np.eye(4)
    t[:3, :3] = rot
    t[:3, 3] = delta
    return t


def origin(x):
    n = x.find('origin')
    if n is None:
        return np.eye(4)
    mat = np.eye(3)
    for a, b in zip(np.eye(3), vec(n.get('rpy', '0 0 0'))):
        mat = rotation(a, b) @ mat
    return transform(mat, vec(n.get('xyz', '0 0 0')) * 1000)


def load_model(urdf, src):
    names = ['openarm_body_link0'] + [
        'openarm_' + side + '_' + ln for side in ('left', 'right')
        for ln in [*['link'+str(i) for i in range(8)], 'hand', 'right_finger', 'left_finger']]
    r = ET.parse(urdf)
    require({x.get('name') for x in r.findall('link') if x.findall('collision')} == set(names),
            '碰撞部件清单变化')
    vertices = []
    for name in names:
        link = r.find(f".//link[@name='{name}']")
        require(len(link.findall('collision')) == 1, name)
        c = link.find('collision')
        stl = c.find('geometry/mesh')
        data = (src/stl.get('filename').replace('package://', '')).read_bytes()
        v = np.frombuffer(data, offset=84, dtype=[
            ('normal','<3f4'), ('p','<9f4'), ('attr','<u2')])['p'].astype(float).reshape(-1,3)
        require(len(v) == int.from_bytes(data[80:84], 'little')*3 and np.isfinite(v).all(), name)
        v *= vec(stl.get('scale'))*1000
        m = origin(c)
        vertices.append(v @ m[:3,:3].T + m[:3,3])
    joints = {}
    for j in r.findall('joint'):
        child = j.find('child').get('link')
        if child not in names[1:]:
            continue
        parent = j.find('parent').get('link')
        kind = j.get('type')
        idx, axis = -1, None
        if kind != 'fixed':
            axis = vec(j.find('axis').get('xyz'))
            require(kind in ('prismatic','revolute') and np.linalg.norm(axis) == 1, child)
            idx = (0 if child.startswith('openarm_left') else 8) + (
                7 if kind == 'prismatic' else int(child[-1])-1)
        joints[names.index(child)] = (names.index(parent), kind, origin(j), axis, idx)
    require(len(joints) == len(names)-1, '关节树不全')
    return names, vertices, joints


def pose(q, joints):
    transforms = {0: np.eye(4)}
    for j, (i, kind, t, axis, k) in joints.items():
        a = transforms[i] @ t
        if kind == 'prismatic':
            a = a @ transform(delta=axis*q[k]*1000)
        if kind == 'revolute':
            a = a @ transform(rotation(axis, q[k]))
        transforms[j] = a
    return np.array([transforms[i] for i in range(len(transforms))])


def travel_weights(vertices, joints, qs):
    """Per-mesh point travel in mm per rad or metre. Include the two mimic fingers."""
    weights = np.zeros((len(vertices), 16))
    for body, v in enumerate(vertices):
        radius = np.linalg.norm(v, axis=1).max()
        child = body
        while child:
            child, kind, t, axis, k = joints[child]
            if kind == 'revolute':
                weights[body, k] = radius
            if kind == 'prismatic':
                weights[body, k] = 1000
                radius += 1000*np.abs(qs[:, k]).max()
            radius += np.linalg.norm(t[:3,3])
    return weights


def segment_bounds(qs, weights, pairs, distances):
    # Rigid transforms upstream of BOTH meshes cancel. A mimic gripper has opposite
    # translations even though its fingers share a scalar, so keep both travels.
    a, b = weights[np.array(pairs).T]
    common = (a > 0) & (b > 0)
    common[:, [7,15]] = False
    relative = np.where(common, 0, a+b)
    half = np.abs(np.diff(qs, axis=0))/2
    loss = half @ relative.T
    # Any point of a linear joint interval is at most half an interval from a sample.
    require(np.isfinite(distances).all() and len(distances) == len(qs) >= 2, '网格距离无效')
    lower = np.minimum(distances[1:], distances[:-1]) - loss - 1e-6
    return lower, half @ weights.T


def mesh_distances(vertices, pairs, poses, scene, rack_count, *, both_arms=False):
    require(both_arms or np.all(poses[:,:12] == poses[0,:12]), '左臂未固定，不能复用静态结果')
    with io.StringIO() as buf:
        print(len(vertices), len(pairs), len(poses), rack_count, len(scene.radii), file=buf)
        np.savetxt(buf, np.column_stack([scene.centres, scene.radii])*1000, fmt='%.17g')
        for v in vertices:
            print(len(v)//3, file=buf)
            np.savetxt(buf, v, fmt='%.17g')
        np.savetxt(buf, pairs, fmt='%d')
        np.savetxt(buf, poses[:,:,:3,:].reshape(-1,12), fmt='%.17g')
        data = buf.getvalue()
    with tempfile.TemporaryDirectory() as tmp:
        exe = Path(tmp)/'distance'
        flags = subprocess.check_output(['pkg-config','--cflags','--libs','fcl'], text=True)
        subprocess.run(['g++','-O2', HERE/'return95_distance.cpp', *shlex.split(flags),
                        '-std=c++17','-o',exe], check=True, timeout=180)
        args = [exe, "--both-arms"] if both_arms else [exe]
        res = subprocess.check_output(args, input=data, text=True, timeout=900)
    d = np.loadtxt(io.StringIO(res), ndmin=2)
    require(d.shape == (len(poses),len(pairs)+4*(len(vertices)-1)) and np.isfinite(d).all() and (d < 1e5).all(),
            'FCL 未返回完整的有限距离')
    ext = d[:,len(pairs):].reshape(len(poses),2,len(vertices)-1,2)
    return d[:,:len(pairs)], ext


def group(i, j):
    if i == 0:
        return 'body_mount' if j in (1,12) else 'body_movable'
    if i < 12 <= j:
        return 'between_arms'
    return 'left_self' if j < 12 else 'right_self'


def review(site, pack, raw, n):
    require(2 <= n <= 500, '每条路径采样数须在 2 至 500 之间')
    assets = json.loads((HERE/'return95_assets.json').read_text())
    for key, digest in assets.items():
        require(hashlib.sha256((pack/key).read_bytes()).hexdigest() == digest, '归档校验失败 '+key)
    config = site.read_bytes()
    s = json.loads(config)
    m = s['models']['14f960993fe901b820057d759c26d56f33467cf1f3502a62fa5f58abe7eaa935']
    limits = m['policy']['empty']
    margin = 1000*(limits['stop_distance_m']+limits['clearance_margin_m'])
    sphere_review = s['evidence']['障碍物与现场坐标']['sphere_review']
    placement = sphere_review['placement_mm']
    compact = json.dumps(s['scene']['obstacle_spheres'], separators=(',',':')).encode()
    require(hashlib.sha256(compact).hexdigest() == sphere_review['obstacle_spheres_sha256_compact_json'],
            '障碍球与现场资料不匹配')
    source = s['evidence']['双人空载验收']['field_review']['rest_rad']['sources'][0]
    raw_bytes = (raw or Path(source['file'])).read_bytes()
    require(hashlib.sha256(raw_bytes).hexdigest() == source['sha256'], '反馈文件摘要不一致')
    q0 = finite(json.loads(gzip.decompress(raw_bytes))['ros'][-1]['position'], (16,))
    episode = 'episodes/episode_0095/episode.json'
    require(assets[episode] == m['return95']['episode_sha256'], '第95条版本不一致')
    saved = json.loads((pack/episode).read_text())['collection_motion_at_start']['saved']
    src = pack/'openarm-remote-harvest/ros2_robot/src'
    names, vertices, joints = load_model(pack/'运行参数/follower-running.urdf', src)
    scene = Scene(s['scene'])
    require(scene.frame == names[0], '现场与机身坐标系不同')
    srdf = src/'openarm_ros2/openarm_bimanual_moveit_config/config/openarm_bimanual.srdf'
    disabled = {frozenset([p.get('link1'), p.get('link2')]): p.get('reason')
                for p in ET.parse(srdf).findall('disable_collisions')}
    pairs = [(i,j) for i,j in itertools.combinations(range(len(names)),2)
             if i == 0 or joints[j][0] != i]
    require(len(pairs) == 233, '网格对数量异常')
    paths = {}
    normalized = q0.copy()
    normalized[[7,15]] /= .044
    out = dict(offline_only=True, approved=False, scope='仅归档姿态与名义关节插值，未核验现场附件、制动及跟踪误差',
               assets=assets, site_sha256=hashlib.sha256(config).hexdigest(), feedback_sha256=source['sha256'],
               samples_per_branch=n, margin_mm=margin, path_review={}, mesh_pairs_mm=[])
    for label, key in [('stationary',None), ('command','target'), ('measured','actual')]:
        end = q0.copy()
        if key:
            end[8:] = finite(saved[key], (8,))
            end[15] *= .044/(-1.0472)
            paths[label] = np.linspace(q0, end, n)
        require(np.all((end[[7,15]] >= 0) & (end[[7,15]] <= .044)), '夹爪超界')
        row = scene.workspace_review(normalized, end[8:15], limits)
        try:
            scene.sweep(normalized, end[8:15], limits)
        except ValueError as exc:
            row['sweep_error'] = str(exc)
        else:
            row['sweep_error'] = None
        out['path_review'][label] = row
    qs = np.vstack([paths['command'], paths['measured'][1:]])
    poses = np.array([pose(q, joints) for q in qs])
    for idx,q in enumerate(qs):
        for o,b,chain in [(0,1,scene.left),(8,12,scene.right)]:
            np.testing.assert_allclose(poses[idx,b:b+8,:3,3], 1000*chain.points(q[o:o+7])[:8],
                                       atol=1e-6, rtol=0)
    d, ext = mesh_distances(vertices, pairs, poses, scene, sphere_review['rack_count'])
    out['sphere_groups'] = sphere_review['groups']
    out['sphere_surface_mm'] = {}
    weights = travel_weights(vertices, joints, qs)
    for i,j in pairs:
        pair = [names[i], names[j]]
        out['mesh_pairs_mm'].append(dict(pair=pair, group=group(i,j),
                                       srdf=disabled.get(frozenset(pair),'checked')))
    peaks = np.array([(poses[:,i,0,:3] @ v.T + poses[:,i,0,3:4]).max(1)
                      for i,v in enumerate(vertices)]).T
    out['forward_bound_mm'] = {}
    for label, idx in [('command',np.arange(n)), ('measured',np.r_[0,n:len(qs)])]:
        lower, half_travel = segment_bounds(qs[idx], weights, pairs, d[idx])
        out['sphere_surface_mm'][label] = {}
        for group_idx, name in enumerate(['rack','body']):
            gaps = ext[idx,group_idx,:,0]
            interval = np.minimum(gaps[1:],gaps[:-1])-half_travel[:,1:]-1e-6
            per_mesh = {}
            for j, part in enumerate(names[1:]):
                k = int(interval[:,j].argmin())
                nearest = k + int(gaps[k+1,j] < gaps[k,j])
                per_mesh[part] = dict(lower=float(interval[k,j]), interval=k,
                                      obstacle_index=int(ext[idx[nearest],group_idx,j,1]),
                                      sample_min=float(gaps[:,j].min()))
            out['sphere_surface_mm'][label][name] = per_mesh
        for k,row in enumerate(out['mesh_pairs_mm']):
            row[label] = dict(sample_min=float(d[idx,k].min()), lower=float(lower[:,k].min()),
                              interval=int(lower[:,k].argmin()))
        forward = np.maximum(peaks[idx[:-1]], peaks[idx[1:]]) + half_travel + 1e-6
        plane = placement['outer_band_x'][0]
        out['forward_bound_mm'][label] = {}
        for side, sl in [('left',slice(1,12)), ('right',slice(12,23))]:
            upper = float(forward[:,sl].max())
            out['forward_bound_mm'][label][side] = dict(x_upper=upper, plane_x=plane,
                                                        x_gap_lower=plane-upper)
    rows = out['mesh_pairs_mm']
    for row in rows:
        row['lower'] = min(row[x]['lower'] for x in paths)
    out['groups'] = {}
    for key in sorted(set(r['group'] for r in rows)):
        data = [r for r in rows if r['group'] == key]
        worst = min(data, key=lambda r:r['lower'])
        out['groups'][key] = dict(count=len(data), above_zero=sum(r['lower']>0 for r in data),
                                  above_margin=sum(r['lower']>margin for r in data),
                                  limiting_pair=worst['pair'], lower=worst['lower'])
    return out


if __name__ == '__main__':
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument('site', type=Path)
    cli.add_argument('pack', type=Path)
    cli.add_argument('output', type=Path, help='新建诊断 JSON，拒绝覆盖原文件')
    cli.add_argument('--feedback', type=Path)
    cli.add_argument('--samples', type=int, default=51)
    args = cli.parse_args()
    require(not args.output.exists(), '请指定新的诊断输出文件')
    result = review(args.site, args.pack, args.feedback, args.samples)
    with args.output.open('x') as f:
        f.write(json.dumps(result, indent=2, ensure_ascii=False, allow_nan=False)+'\n')
    print('已完成离线复核，未授权运动。', args.output)
    for key, row in result['path_review'].items():
        print(key, row['outside_axes'], row['sweep_error'])
