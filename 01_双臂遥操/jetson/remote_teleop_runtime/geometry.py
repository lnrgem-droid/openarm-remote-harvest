"""Conservative whole-link swept sphere covers in the commissioned site frame."""
import math
import numpy as np


def finite(value, shape):
    a = np.asarray(value, dtype=float)
    if a.shape != shape or not np.isfinite(a).all():
        raise ValueError(f"现场几何数据维度或数值错误，要求 {shape}")
    return a


def rotation(axis, angle):
    x, y, z = axis
    k = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])
    return np.eye(3) + math.sin(angle)*k + (1-math.cos(angle))*(k@k)


class Chain:
    def __init__(self, spec):
        self.base = finite(spec["base_xyz_m"], (3,))
        self.basis = finite(spec["base_rotation"], (3, 3))
        if not np.allclose(self.basis.T@self.basis, np.eye(3), atol=1e-7) or abs(np.linalg.det(self.basis)-1)>1e-7:
            raise ValueError("现场基座旋转无效")
        self.offset = finite(spec["joint_xyz_m"], (7, 3))
        self.bases = finite(spec["joint_rpy_rad"], (7, 3))
        self.axes = finite(spec["joint_axis"], (7, 3))
        if not np.allclose(np.linalg.norm(self.axes, axis=1), 1, atol=1e-7):
            raise ValueError("转轴未归一化")
        self.tip = finite(spec["tip_xyz_m"], (3,))
        self.radii = finite(spec["cover_radius_m"], (8,)) if "cover_radius_m" in spec else None
        self.lower = finite(spec["lower_rad"], (7,))
        self.upper = finite(spec["upper_rad"], (7,))
        if (self.radii is not None and np.any(self.radii<=0)) or np.any(self.lower>=self.upper):
            raise ValueError("连杆包络或关节限位无效")
        self.frames = [rotation((0,0,1),z) @ rotation((0,1,0),y) @ rotation((1,0,0),x)
                       for x,y,z in self.bases]
        self.reach = sum(np.linalg.norm(v) for v in (*self.offset, self.tip))

    def points(self, q):
        if np.any(q<self.lower) or np.any(q>self.upper):
            raise ValueError("超出现场硬件关节限位")
        p, r = self.base, self.basis
        points = [p]
        for offset, fixed, axis, a in zip(self.offset, self.frames, self.axes, q):
            p = p + r@offset
            points.append(p)
            r = r@fixed@rotation(axis, a)
        return np.array([*points, p+r@self.tip])

    def cover(self, points):
        # Five enclosing balls per capsule. Inflate for spacing between centres.
        segments = np.diff(points, axis=0)
        xyz = points[:-1,None,:] + np.linspace(0,1,5)[None,:,None]*segments[:,None,:]
        radius = self.radii + np.linalg.norm(segments,axis=1)/8
        return xyz.reshape(-1,3), np.repeat(radius,5)


class Scene:
    def __init__(self, spec):
        self.left, self.right = (Chain(spec[s]) for s in ("left","right"))
        if self.left.radii is None or self.right.radii is None:
            raise ValueError("缺少经核实的整臂包络半径")
        self.objects = spec["obstacle_spheres"]
        if not self.objects or not spec["frame"]:
            raise ValueError("缺少现场坐标或工作区障碍包络")
        self.centres = finite([x["xyz_m"] for x in self.objects], (len(self.objects),3))
        self.radii = finite([x["radius_m"] for x in self.objects], (len(self.objects),))
        if np.any(self.radii<=0):
            raise ValueError("障碍包络半径无效")
        self.frame = spec["frame"]

    def sweep(self, state, goal, limits):
        q = finite(state, (16,))
        target = finite(goal, (7,))
        left = self.left.points(q[:7])
        fixed, radii = self.left.cover(left)
        groups=np.repeat(np.arange(8),5)
        non_adjacent=groups[:,None]>groups[None,:]+1
        static_self=np.linalg.norm(fixed[:,None]-fixed,axis=2)-radii[:,None]-radii
        static_obstacles=np.linalg.norm(fixed[:,None]-self.centres,axis=2)-radii[:,None]-self.radii
        static_clearance=min(static_self[non_adjacent].min(),static_obstacles.min())
        fixed = np.vstack([fixed,self.centres])
        radii = np.r_[radii,self.radii]
        delta = target-q[8:15]
        n = max(1, math.ceil(np.max(abs(delta))/min(.02,limits["step_rad"])))
        if n>128:
            raise ValueError("路径超过单次点动验证预算")
        # Maximum motion of any link point from nearest sampled pose. Subtract
        # twice for two moving links in a self-collision pair.
        sweep_error = self.right.reach*np.sum(abs(delta))/(2*n)
        minimum = static_clearance
        path = []
        for j in range(n+1):
            p = self.right.points(q[8:15]+delta*(j/n))
            xyz, r = self.right.cover(p)
            external = np.linalg.norm(xyz[:,None]-fixed,axis=2)-r[:,None]-radii
            internal = np.linalg.norm(xyz[:,None]-xyz,axis=2)-r[:,None]-r
            minimum = min(minimum, external.min()-sweep_error, internal[non_adjacent].min()-2*sweep_error)
            path.append(p)
        path = np.array(path)
        tool_travel = np.linalg.norm(path[:,-1]-path[0,-1],axis=1).max()+sweep_error
        margin = limits["stop_distance_m"]+limits["clearance_margin_m"]
        if minimum<=margin or tool_travel>limits["tool_m"]:
            raise ValueError(f"路径净空 {minimum*1000:.1f} mm，要求大于 {margin*1000:.1f} mm；末端位移上界 {tool_travel*1000:.1f} mm")
        return dict(links_xyz_m=path.tolist(),left_xyz_m=left.tolist(),obstacles=self.objects,
                    frame=self.frame, min_clearance_m=float(minimum), required_margin_m=margin,
                    delta_mm=((path[-1,-1]-path[0,-1])*1000).tolist())


def nominal_path(state, goal):
    import json
    from pathlib import Path
    spec = json.loads(Path(__file__).with_name("nominal_v10.json").read_text())
    right = Chain(spec["right"])
    q = finite(state,(16,))
    path = np.array([right.points(v) for v in np.linspace(q[8:15],finite(goal,(7,)),9)])
    return dict(links_xyz_m=path.tolist(),left_xyz_m=Chain(spec["left"]).points(q[:7]).tolist(),
                obstacles=[],frame="机器人设计坐标（现场未标定）",delta_mm=((path[-1,-1]-path[0,-1])*1000).tolist())
