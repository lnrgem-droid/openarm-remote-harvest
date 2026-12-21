"""Read-only workcell diagnostics in the body frame. No controller interfaces."""
from pathlib import Path
import gzip, json, sys
import numpy as np
from current_mesh import mesh, digest, NAMES


def clipped_vertices(triangles, axis, lo, hi):
    """Vertices of triangles clipped by a slab, including edge-plane crossings."""
    tri = np.asarray(triangles,float).reshape(-1,3,3)
    if lo > hi or not np.isfinite(tri).all():
        raise ValueError("截取区间或网格无效")
    a = tri.reshape(-1,3)
    b = np.roll(tri,-1,axis=1).reshape(-1,3)
    z = a[:,axis]
    out = [a[(z>=lo)&(z<=hi)]]
    for edge in (lo,hi):
        if not np.isfinite(edge):
            continue
        hits = ((z<edge)&(b[:,axis]>edge))|((z>edge)&(b[:,axis]<edge))
        if hits.any():
            d = b[hits]-a[hits]
            out.append(a[hits]+d*((edge-z[hits])/d[:,axis])[:,None])
    return np.vstack(out)


def sections(raw, draft, pack):
    src=raw.read_bytes()
    cfg=draft.read_bytes()
    data=json.loads(gzip.decompress(src))
    site=json.loads(cfg)
    r=site['evidence']['障碍物与现场坐标']
    frame=r['sphere_review']['placement_mm']
    scene=mesh.Scene(site['scene'])
    h=frame['body_origin_floor_height_estimate']
    expected=json.loads((mesh.HERE/'return95_assets.json').read_text())
    for name,sha in expected.items():
        mesh.require(digest((pack/name).read_bytes())==sha, "归档文件不匹配 "+name)
    urdf="运行参数/follower-running.urdf"
    mesh.require(expected[urdf]==data['parameters']['urdf_path_sha256'], "URDF 与实测记录不符")
    mesh.require(NAMES==data["channels"], "实测关节顺序错误")
    names,geo,joints=mesh.load_model(pack/urdf,pack/'openarm-remote-harvest/ros2_robot/src')
    mesh.require(names[0]==scene.frame,"坐标系错误")
    l=site['models'][site['empty_trial_report']['revision']]['policy']['empty']
    pad=1000*(l["stop_distance_m"]+l["clearance_margin_m"])
    front=np.array(frame['rack_front_x_range'])
    log=front[0]-r['rack']['G_max_log_protrusion_from_beam_mm']
    q=mesh.finite(data['ros'][-1]['position'],(16,))
    saved=q.copy()
    for side,k in [('left',0),('right',8)]:
        saved[k:k+8]=mesh.finite(data["saved_starts"][side]["actual"],(8,))
        saved[k+7]*=.044/data['parameters']['gripper_max_rad']
    out=dict(offline_only=True,motion_authorized=False,units="mm",feedback_sha256=digest(src),
             draft_sha256=digest(cfg),frame=scene.frame,origin_height_estimate=h,reference_pad=pad,
             rack_front_x=front.tolist(),assumed_max_protrusion_plane_x=log,poses={})
    for key,angles in [('sample',q),('saved',saved)]:
        tf=mesh.pose(angles,joints)
        points=[v@t[:3,:3].T+t[:3,3] for v,t in zip(geo,tf)]
        checks={}
        for side,base,chain,k in [('left',1,scene.left,0),('right',12,scene.right,8)]:
            np.testing.assert_allclose(tf[base:base+8,:3,3],1000*chain.points(angles[k:k+7])[:8],rtol=0,atol=1e-6)
            idx=range(base,base+11)
            plane=max(idx,key=lambda j:points[j][:,0].max())
            tip=points[plane][points[plane][:,0].argmax()]
            surface=np.vstack([points[j] for j in idx])
            near=clipped_vertices(surface,0,log-pad,np.inf)
            rect=None
            if len(near):
                # Superset of all Y/Z locations within pad of a triangle
                # which could also approach the assumed protrusion plane.
                yz=near[:,1:]+[0,h]
                rect=[(yz.min(0)-pad).tolist(),(yz.max(0)+pad).tolist()]
            layers={}
            for group in r['sphere_review']['groups']:
                if group['first_index']>=r['sphere_review']['rack_count']:continue
                low,high=group['bounds_mm']
                vertices=clipped_vertices(surface,2,low[2],high[2])
                if len(vertices):
                    x=float(vertices[:,0].max())
                    layers[group['name']]=dict(mesh_front_x=x,delta_to_beam_plane=front[0]-x,
                                                  delta_to_protrusion_plane=log-x)
            checks[side]=dict(part=names[plane],most_forward_xyz_body=tip.tolist(),
                most_forward_z_floor=float(tip[2]+h),delta_to_protrusion_plane=float(log-tip[0]),
                delta_to_beam_plane=float(front[0]-tip[0]),review_rect_y_floor_z=rect,
                layers=layers)
        out['poses'][key]=checks
    tcp=1000*scene.right.points(q[8:15])[-1]
    lo=np.array(l['tcp_min_m'])*1000
    hi=np.array(l['tcp_max_m'])*1000
    teach=site["inspection_records"]["empty_motion_review"]["tcp"]
    out["tcp"]=dict(current_mm=tcp.tolist(),draft_span_mm=(hi-lo).tolist(),
        demo_span_mm=teach["trace_span_mm"],draft_span_matches_demo=bool(np.allclose(hi-lo,teach["trace_span_mm"],atol=1e-4,rtol=0)),
        outside_raw_mm=(np.maximum(tcp-hi,0)+np.maximum(lo-tcp,0)).tolist(),
        remaining_after_reference_pad_mm=(hi-lo-2*pad).tolist(),
        demo_span_including_old_pad_and_interpolation_mm=teach["sampled_path_span_including_interpolation_mm"])
    return out

if __name__=='__main__':
    print(json.dumps(sections(*map(Path,sys.argv[1:])),ensure_ascii=False,allow_nan=False,indent=2))
