"""Read-only diagnostic for V10 link5/link7. Never authorizes or issues motion."""
from pathlib import Path
import hashlib
import io
import math

import numpy as np

GRID = Path(__file__).with_name("wrist_grid.npz")
GRID_HASH = "d342f78dacf23de0d725bde99379fc4f9883328ad705040d05d5d0808e7ab23a"
# Outward pad for numeric rounding only. No allowance for physical uncertainties.
PAD_MM = .0001


def cell_range(samples, lo, hi, angles, radius):
    """Bound distance on every cell touching the inclusive joint-angle rectangle."""
    angles = np.asarray(angles, dtype=float)
    if (angles.ndim != 2 or not len(angles) or angles.shape[1] != 2
            or not np.isfinite(angles).all() or np.any(angles < lo) or np.any(angles > hi)):
        raise ValueError("腕部角度无效或超出网格范围")
    if (samples.ndim != 2 or not samples.size or not np.isfinite(samples).all()
            or np.any(samples < 0) or not math.isfinite(radius) or radius <= 0
            or not np.isfinite([lo, hi]).all() or np.any(hi <= lo)):
        raise ValueError("腕部距离表无效")
    step = (hi-lo)/samples.shape
    # Use both touching cells at a bin edge, including near floating-point ties.
    first = np.maximum(0, np.floor((angles.min(0)-lo)/step - 1e-9).astype(int))
    last = np.minimum(samples.shape, np.floor((angles.max(0)-lo)/step + 1e-9).astype(int)+1)
    block = samples[first[0]:last[0],first[1]:last[1]]
    if not block.size:
        raise ValueError("查不到对应的腕部网格")
    # In link5's frame, the two revolute axes intersect. Distance to a fixed
    # surface changes by at most the largest displacement of any link7 point.
    loss = float(radius * step.sum()/2 + PAD_MM)
    lower = max(0., float(block.min())-loss)
    upper = float(block.max())+loss
    return dict(cells=int(block.size), allowance_mm=loss, lower_mm=lower, upper_mm=upper,
                positive_surface_gap=lower>0)


def evaluate(positions, fixture, digest):
    data = GRID.read_bytes()
    if hashlib.sha256(data).hexdigest() != GRID_HASH:
        raise ValueError("腕部网格资料摘要不符")
    q = np.asarray(positions, dtype=float)
    if q.shape != (16,) or not np.isfinite(q).all():
        raise ValueError("需要双臂 16 路有限反馈")
    limits = fixture['limits']
    required = 1000*(limits['stop_distance_m']+limits['clearance_margin_m'])
    if not math.isfinite(required) or required<=0:
        raise ValueError("现场净空参数无效")
    with np.load(io.BytesIO(data), allow_pickle=False) as z:
        if str(z['fixture']) != digest:
            raise ValueError("腕部复核与场景版本不匹配")
        low, high = z['low'], z['high']
        lo, hi = z['lo'], z['hi']
        radius = float(z['radius'])
        full = z['full']
        domain = cell_range(full,lo,hi,[lo,hi],radius)
        right = np.array([q[13:15],fixture['measured'][5:7],fixture['command'][5:7]])
        if np.all((right>=low)&(right<=high)):
            r = cell_range(z['detail'], low, high, right, radius)
        else:
            r = cell_range(full, lo, hi, right, radius)
        # Left wrist is held fixed. The pinned URDF mirrors both wrist meshes.
        left = cell_range(full,lo,hi,[-q[5:7]],radius)
        if np.array_equal(q[5:7],z['left_q']):
            value = float(z['left_d'])
            left = dict(cells=0,allowance_mm=PAD_MM,lower_mm=max(0.,value-PAD_MM),
                        upper_mm=value+PAD_MM,positive_surface_gap=value>PAD_MM)
        report = dict(scope="link5/link7 only", motion_authorized=False, grid_sha256=GRID_HASH,
                      urdf_sha256=str(z['urdf']),required_mm=required, right_rectangle=r,
                      left_fixed=left, full_domain=domain,
                      below_requirement_everywhere=domain['upper_mm']<=required,
                      limit_corners_without_positive_gap=int(np.sum(z['corners']<=PAD_MM)))
        if np.array_equal(right,z['right_q']):
            report['right_sample_mm'] = dict(zip(('start','measured','command'),z['right_d'].tolist()))
        for row in (r,left):
            row['margin_status'] = ('below' if row['upper_mm']<=required else
                                    'above' if row['lower_mm']>required else 'unresolved')
        return report


def lines(report):
    def side(name, row):
        if not row['positive_surface_gap']:
            return name+" · 不能确认网格分离"
        # Round down a lower bound. Do not label any result a motion clearance.
        mm = math.floor(row['lower_mm']*100)/100
        return name + (f" · 网格间距下界 {mm:.2f} mm" if mm else " · 网格间距为正，低于显示精度")
    status = f"要求大于 {report['required_mm']:.2f} mm"
    if report['below_requirement_everywhere']:
        upper = math.ceil(report['full_domain']['upper_mm']*100)/100
        status = f"净空未通过 · 全角度范围上界 {upper:.2f} mm，" + status
    else:
        sides = [name for name,key in (("右腕","right_rectangle"),("左腕","left_fixed"))
                 if report[key]["margin_status"]=="below"]
        if sides:
            status = "、".join(sides) + "净空未通过 · " + status
        elif any(report[key]["margin_status"]=="unresolved" for key in ("right_rectangle","left_fixed")):
            status = "腕部净空未能确认 · " + status
        else:
            status = "两对网格满足只读比较值 · " + status
    return ["腕部网格复核 · 仅 link5 与 link7",
            side("右腕至第 95 条",report['right_rectangle']),
            side("左腕保持",report['left_fixed']),status]
