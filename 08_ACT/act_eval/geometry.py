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

    def fixed_overlaps(self):
        """Endpoint spheres i and i+2 are separated by the length of link i+1.

        Test the original radii, even before adding sampling inflation. A
        nonpositive gap rules out every pose under the current cover only.
        """
        lengths = np.linalg.norm(self.offset, axis=1)
        gaps = lengths[1:] - self.radii[:-2] - self.radii[2:]
        return [dict(segments=[i+1, i+3], center_distance_mm=float(lengths[i+1]*1000),
                     radii_sum_mm=float((self.radii[i]+self.radii[i+2])*1000),
                     gap_mm=float(gap*1000)) for i,gap in enumerate(gaps) if gap <= 0]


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
        self.chains={k:spec[k] for k in ("left","right")}
        self.cell = None

    def validate_cell(self, limits):
        import hashlib, json
        c=limits['commissioning']
        cell=limits['geometry_cell']
        digest=hashlib.sha256(json.dumps(cell,sort_keys=True,separators=(',',':'),allow_nan=False).encode()).hexdigest()
        if (cell.get("condition_sha256")!=c["condition_sha256"] or cell.get("scene_sha256")!=c["scene_sha256"]
                or cell.get("approved") is not True or cell.get('whole_box_and_stopping_verified') is not True
                or c.get('cell_sha256')!=digest or cell.get('obstacle_count')!=len(self.objects)):
            raise ValueError("装配、附件、停止域或障碍物验证不匹配")
        low,high=(finite(cell[k],(16,)) for k in ('low','high'))
        if (np.any(low>=high) or np.any(low[[7,15]]<0) or np.any(high[[7,15]]>1)):
            raise ValueError("净距证据关节域无效")
        for x in (low,high):
            self.left.points(x[:7])
            self.right.points(x[8:15])
        bounds=nominal_bounds(low,high,self.chains)
        clearance=cell_clearance(cell,limits,bounds)
        # Compute the broad phase ONCE over the entire validated box, including
        # all original balls. A point on each link can travel at most reach
        # times the L1 sum of its joint changes from the midpoint. Inflate BOTH
        # moving covers, also for self pairs. Fingered meshes, attachments,
        # stops and uncertainties are assessed independently by cell_clearance.
        mid=(low+high)/2
        covers=[]
        for chain,k in ((self.left,0),(self.right,8)):
            xyz,r=chain.cover(chain.points(mid[k:k+7]))
            radius=r+chain.reach*np.sum(high[k:k+7]-low[k:k+7])/2
            covers.append((xyz,radius))
        idx=np.repeat(np.arange(8),5)
        mask=idx[:,None]>idx[None,:]+1
        minimum=math.inf
        fixed,fr=self.centres,self.radii
        for xyz,r in covers:
            own=np.linalg.norm(xyz[:,None]-xyz,axis=2)-r[:,None]-r
            ext=np.linalg.norm(xyz[:,None]-fixed,axis=2)-r[:,None]-fr
            minimum=min(minimum,float(own[mask].min()),float(ext.min()))
            fixed,fr=np.vstack([fixed,xyz]),np.r_[fr,r]
        if not math.isfinite(minimum):
            raise ValueError("整域球包络结果无效")
        self.cell=(low,high,clearance,digest,minimum)

    def in_cell(self, q, limits):
        if self.cell is None or self.cell[3]!=limits['commissioning']['cell_sha256']:
            raise ValueError("无匹配的净距证据")
        x=finite(q,(16,))
        if np.any(x<self.cell[0]) or np.any(x>self.cell[1]):
            raise ValueError("超出实装包络验收域")
        return self.cell[2]

    def _sampling(self, delta, limits):
        if not math.isfinite(limits["step_rad"]) or limits["step_rad"] <= 0:
            raise ValueError("点动步长无效")
        n = max(1, math.ceil(np.max(abs(delta))/min(.02,limits["step_rad"])))
        if n>128:
            raise ValueError("路径超过单次点动验证预算")
        # Maximum motion of any link point from nearest sampled pose. Subtract
        # twice for two moving links in a self-collision pair.
        sweep_error = self.right.reach*np.sum(abs(delta))/(2*n)
        return n, sweep_error

    def workspace_review(self, state, goal, limits):
        """Same interpolation and stopping allowance as JogAuthority.policy_path."""
        start = finite(state, (16,))[8:15]
        delta = finite(goal, (7,)) - start
        n, error = self._sampling(delta, limits)
        lo = finite(limits["tcp_min_m"], (3,))
        hi = finite(limits["tcp_max_m"], (3,))
        pads = finite([limits["stop_distance_m"], limits["clearance_margin_m"]], (2,))
        if np.any(pads < 0) or np.any(hi <= lo):
            raise ValueError("工作区边界或停止余量无效")
        pad = pads.sum() + error
        tips = np.array([self.right.points(start + delta*(j/n))[-1] for j in range(n+1)])
        low = tips.min(axis=0) - pad
        high = tips.max(axis=0) + pad
        def axes(mask):
            return "".join(a for a, bad in zip("XYZ", mask) if bad)
        return dict(steps=n, interpolation_mm=1000*error,
                    available_mm=((hi-lo-2*pads.sum())*1000).tolist(),
                    empty_axes=axes(lo+pad > hi-pad),
                    outside_axes=axes(((tips < lo+pad) | (tips > hi-pad)).any(axis=0)),
                    start_mm=(tips[0]*1000).tolist(), end_mm=(tips[-1]*1000).tolist(),
                    required_extent_mm=[(low*1000).tolist(), (high*1000).tolist()],
                    shortfall_low_mm=(np.maximum(lo-low, 0)*1000).tolist(),
                    shortfall_high_mm=(np.maximum(high-hi, 0)*1000).tolist())

    def sweep(self, state, goal, limits):
        q = finite(state, (16,))
        target = finite(goal, (7,))
        left = self.left.points(q[:7])
        if limits.get('_v6'):
            # Convex joint box. Check both ends, then recompute the TCP travel
            # and interpolation error on the actual segment at every tick.
            end=q.copy()
            end[8:15]=target
            residual=min(self.in_cell(q,limits),self.in_cell(end,limits))
            delta=target-q[8:15]
            n,error=self._sampling(delta,limits)
            path=np.array([self.right.points(q[8:15]+delta*(j/n)) for j in range(n+1)])
            if np.linalg.norm(path[:,-1]-path[0,-1],axis=1).max()+error>limits['tool_m']:
                raise ValueError('末端位移上界超过现场范围')
            return dict(links_xyz_m=path.tolist(),left_xyz_m=left.tolist(),obstacles=self.objects,
                        frame=self.frame,min_clearance_m=self.cell[4],coarse_scope="full_joint_box",
                        required_margin_m=limits["stop_distance_m"]+limits["clearance_margin_m"],
                        certified_residual_m=residual,delta_mm=((path[-1,-1]-path[0,-1])*1000).tolist())
        fixed, radii = self.left.cover(left)
        groups=np.repeat(np.arange(8),5)
        non_adjacent=groups[:,None]>groups[None,:]+1
        static_self=np.linalg.norm(fixed[:,None]-fixed,axis=2)-radii[:,None]-radii
        static_obstacles=np.linalg.norm(fixed[:,None]-self.centres,axis=2)-radii[:,None]-self.radii
        static_clearance=min(static_self[non_adjacent].min(),static_obstacles.min())
        fixed = np.vstack([fixed,self.centres])
        radii = np.r_[radii,self.radii]
        delta = target-q[8:15]
        n, sweep_error = self._sampling(delta, limits)
        critical_index = None
        minimum = static_clearance
        path = []
        for j in range(n+1):
            p = self.right.points(q[8:15]+delta*(j/n))
            xyz, r = self.right.cover(p)
            external = np.linalg.norm(xyz[:,None]-fixed,axis=2)-r[:,None]-radii
            internal = np.linalg.norm(xyz[:,None]-xyz,axis=2)-r[:,None]-r
            ext = external.min()-sweep_error
            own = internal[non_adjacent].min()-2*sweep_error
            if min(ext, own) < minimum:
                critical_index = j
                critical_self = own <= ext
                minimum = min(ext, own)
            path.append(p)
        path = np.array(path)
        tool_travel = np.linalg.norm(path[:,-1]-path[0,-1],axis=1).max()+sweep_error
        margin = limits["stop_distance_m"]+limits["clearance_margin_m"]
        coarse_minimum=float(minimum)
        residual=None
        if (minimum<=margin and residual is None) or tool_travel>limits["tool_m"]:
            detail = ""
            if minimum <= margin and residual is None:
                # Locate the limiting pair only on rejection. Obstacle index is zero-based.
                if critical_index is None:
                    if static_obstacles.min() <= static_self[non_adjacent].min():
                        i, k = np.unravel_index(static_obstacles.argmin(), static_obstacles.shape)
                        pair = f"左臂第{groups[i]+1}段与障碍球[{k}]"
                    else:
                        static_self[~non_adjacent] = np.inf
                        i, k = np.unravel_index(static_self.argmin(), static_self.shape)
                        pair = f"左臂自身第{groups[k]+1}、{groups[i]+1}段"
                    detail = "左侧静止，" + pair
                else:
                    xyz, r = self.right.cover(path[critical_index])
                    if critical_self:
                        gap = np.linalg.norm(xyz[:,None]-xyz,axis=2)-r[:,None]-r
                        gap[~non_adjacent] = np.inf
                        i, k = np.unravel_index(gap.argmin(), gap.shape)
                        where = "起点" if critical_index == 0 else ("终点" if critical_index == n else "途中")
                        pair = f"右臂{where}自身第{groups[k]+1}、{groups[i]+1}段"
                    else:
                        gap = np.linalg.norm(xyz[:,None]-fixed,axis=2)-r[:,None]-radii
                        i, k = np.unravel_index(gap.argmin(), gap.shape)
                        other = f"左臂第{groups[k]+1}段" if k < len(groups) else f"障碍球[{k-len(groups)}]"
                        pair = f"右臂第{groups[i]+1}段与{other}"
                    detail = f"采样{critical_index}/{n}，{pair}"
                detail += f"球形包络净空下界 {minimum*1000:.1f} mm，须大于 {margin*1000:.1f} mm"
            if tool_travel > limits["tool_m"]:
                detail += f" 末端位移上界 {tool_travel*1000:.1f} mm 超过 {limits['tool_m']*1000:.1f} mm"
            raise ValueError(detail.strip())
        return dict(links_xyz_m=path.tolist(),left_xyz_m=left.tolist(),obstacles=self.objects,
                    frame=self.frame, min_clearance_m=coarse_minimum, required_margin_m=margin,
                    certified_residual_m=residual,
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

# Joint-space box certification for the short, restricted trial only. Distances
# are worst-case minima OVER THE BOX measured/recomputed offline, not point samples.
BODIES = ('body',) + tuple(side+'_'+link for side in ('left','right') for link in
    (*['link'+str(i) for i in range(8)],'hand','right_finger','left_finger'))
ATTACHMENTS = ('left_camera','left_bracket','left_cable','right_camera','right_bracket',
               'right_cable','right_four_bar')
PARTS = BODIES + ATTACHMENTS
MOUNTS = {(0,1),(0,12)}
for base in (1,12):
    MOUNTS.update((base+i,base+i+1) for i in range(8))
    MOUNTS.update((base+8,base+i) for i in (9,10))
# Attachment-to-parent fixed interfaces still require a reviewed mechanical record.
MOUNTS.update({(9,24),(23,24),(9,25),(20,27),(26,27),(20,28),(20,29)})


def coverage_keys():
    for j,b in enumerate(PARTS):
        for i,a in enumerate(PARTS[:j]):
            yield a+'|'+b,(i,j) in MOUNTS
        yield b+'|all_external',False


def cell_clearance(cell, limits, bounds):
    """No global exemption for self or wrist. Each pair needs its own evidence."""
    if not isinstance(cell,dict) or cell.get('frame')!='openarm_body_link0':
        raise ValueError('缺少实装全覆盖证据')
    minimum=math.inf
    rows=cell['pairs']
    if set(rows)!=dict(coverage_keys()).keys():
        raise ValueError("部件、附件或外部障碍净距覆盖不全")
    for key,mount in coverage_keys():
        row=rows[key]
        source=row.get('source_sha256')
        if (not isinstance(source,str) or len(source)!=64 or len(set(source))<2 or
            any(c not in '0123456789abcdef' for c in source)):
            raise ValueError('缺少净距测量或装配依据 '+key)
        if mount and (row.get("mechanical_review") is not True or row.get("interface") is not True):
            raise ValueError("缺装配或关节接触面复核 "+key)
        if row.get('interface') is True:
            if not mount or row.get('mechanical_review') is not True:
                raise ValueError("装配关系不符 "+key)
            # Distance is to the nearest forbidden contact OUTSIDE the verified
            # mating surfaces, also for an articulated joint or cable attachment.
        values=[row[k] for k in ('minimum_m','relative_stop_m','uncertainty_m','extra_m')]
        if any(type(v) not in (int,float) or not np.isfinite(v) or v<=0 for v in values):
            raise ValueError('净距、相对停止或误差缺项 '+key)
        gap,stop,error,extra=values
        if key.endswith('|all_external'):
            stop=max(stop,limits['stop_distance_m'])
            extra=max(extra,limits['clearance_margin_m'])
        if key in bounds:
            gap=min(bounds[key],gap)
        remaining=gap-stop-error-extra
        if remaining<=0:
            raise ValueError('全包络净距不足 '+key)
        minimum=min(minimum,remaining)
    return minimum


def nominal_bounds(low,high,chains):
    """Conservative self-clearance lower bound throughout the certified box."""
    import json, hashlib
    from pathlib import Path
    raw=Path(__file__).with_name('cell95.json').read_bytes()
    if hashlib.sha256(raw).hexdigest()!='0d05ded951b14217e05f91a5140ebb8792872dd090f10189e93eebb9e525ad54':
        raise ValueError('第95条装配网格基线不符')
    model=json.loads(raw)
    for side,base in model['chains'].items():
        for k,v in base.items():
            actual=chains[side][k]
            if k=='cover_radius_m':
                if np.any(np.array(actual)<v): raise ValueError('禁止缩小初筛包络')
            elif not np.array_equal(v,actual):
                raise ValueError('基座、连杆、限位或TCP改变，需要重新计算网格')
    x=finite(model['anchor'],(16,))
    change=np.maximum(np.abs(low-x),np.abs(high-x))
    a,b=finite(model['weights_mm'],(23,16))[np.array(model['pairs']).T]
    common=(a>0)&(b>0)
    common[:,[7,15]]=False
    weight=np.where(common,0,a+b)
    point=np.array(model['separation_mm'])-weight@change
    # Clamp any point into the independently subdivided target/actual hull;
    # subtract worst-case relative mesh travel for the part outside that hull.
    box=model['refined_box']
    excess=np.maximum(0,np.maximum(np.array(box['low'])-low,high-np.array(box['high'])))
    refined=np.array(box['separation_mm'])-weight@excess
    bound=np.maximum(point,refined)/1000
    return {BODIES[i]+'|'+BODIES[j]:float(d) for (i,j),group,d in
            zip(model['pairs'],model['groups'],bound) if group!='direct'}
