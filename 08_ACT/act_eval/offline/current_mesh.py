"""Offline mesh comparison. Read archived files only, never dispatch robot commands."""
import gzip, hashlib, itertools, json, sys
from pathlib import Path
import numpy as np
import return95_review as mesh
from autoread.probe import NAMES


def digest(raw):
    return hashlib.sha256(raw).hexdigest()


def rack_bounds(geom, pose, names, obstacles):
    # A common separating plane is a rigorous lower bound on triangle-to-box
    # distance when positive. A nonpositive value says nothing about contact.
    rack = [g for g in obstacles["groups"] if g["first_index"] < obstacles["rack_count"]]
    mesh.require(sum(g["count"] for g in rack) == obstacles["rack_count"], "货架分组不完整")
    front = min(mesh.finite(g["bounds_mm"], (2,3))[0,0] for g in rack)
    result = {}
    for side,base in (("left",1),("right",12)):
        x,i = max((float((geom[j] @ pose[j,0,:3]).max()+pose[j,0,3]),j)
                  for j in range(base,base+11))
        result[side] = dict(part=names[i], mesh_max_x_mm=x, rack_min_x_mm=float(front),
                            separation_x_mm=float(front-x))
    return result


def compare(raw, draft, pack):
    snapshot = raw.read_bytes()
    data = json.loads(gzip.decompress(snapshot))
    config = draft.read_bytes()
    s = json.loads(config)
    assets = json.loads((mesh.HERE / "return95_assets.json").read_text())
    for key, h in assets.items():
        mesh.require(digest((pack/key).read_bytes()) == h, "几何副本不匹配 " + key)
    urdf = "运行参数/follower-running.urdf"
    mesh.require(data["parameters"]["urdf_path_sha256"] == assets[urdf], "驱动 URDF 不匹配")
    mesh.require(data["channels"] == NAMES, "关节顺序不匹配")
    names, geom, joints = mesh.load_model(pack/urdf, pack/"openarm-remote-harvest/ros2_robot/src")
    scene = mesh.Scene(s["scene"])
    obstacles = s["evidence"]["障碍物与现场坐标"]["sphere_review"]
    balls = json.dumps(s["scene"]["obstacle_spheres"], separators=(",",":")).encode()
    mesh.require(digest(balls) == obstacles["obstacle_spheres_sha256_compact_json"], "现场障碍球已变化")
    mesh.require(names[0] == scene.frame, "坐标不匹配")
    limits = s["models"][s["empty_trial_report"]["revision"]]["policy"]["empty"]
    now = mesh.finite(data["ros"][-1]["position"], (16,))
    left = mesh.finite(data["saved_starts"]["left"]["actual"], (8,))
    right = mesh.finite(data["saved_starts"]["right"]["actual"], (8,))
    adjusted = now.copy()
    adjusted[[0,6]] = left[[0,6]]
    saved = np.r_[left,right]
    max_rad = data["parameters"]["gripper_max_rad"]
    mesh.require(np.isfinite(max_rad) and max_rad < 0,"夹爪行程无效")
    saved[[7,15]] *= .044 / max_rad
    samples = dict(measured=now, hypothetical_left_J1_J7=adjusted, saved_both=saved)
    poses = []
    for q in samples.values():
        mesh.require(np.all((q[[7,15]]>=0)&(q[[7,15]]<=.044)), "夹爪越界")
        pose = mesh.pose(q,joints)
        for k,base,chain in [(0,1,scene.left),(8,12,scene.right)]:
            np.testing.assert_allclose(pose[base:base+8,:3,3],1000*chain.points(q[k:k+7])[:8],rtol=0,atol=1e-6)
        poses.append(pose)
    pairs = list(itertools.combinations(range(len(names)),2))
    distances, ext = mesh.mesh_distances(geom,pairs,np.array(poses),scene,obstacles["rack_count"],both_arms=True)
    result = dict(offline_only=True, motion_authorized=False, feedback_sha256=digest(snapshot),
                  draft_sha256=digest(config), urdf_sha256=assets[urdf], units="mm",
                  scope="三处静态姿态。包含直接连接部件。未验证路径、实装附件、停距及现场偏差。非正值只标示接触或相交可能。",
                  parts=names, pairs_per_pose=len(pairs), results={})
    for n,(key,q) in enumerate(samples.items()):
        out = result["results"][key] = dict(mesh_pairs=[], fixed_pairs={}, nearest={})
        out["rack_box_bound"] = rack_bounds(geom,poses[n],names,obstacles)
        for (i,j),dist in zip(pairs,distances[n]):
            kind = "direct" if joints[j][0]==i else mesh.group(i,j)
            row = dict(pair=[names[i],names[j]],group=kind,distance_mm=float(dist))
            out["mesh_pairs"].append(row)
            if kind not in out["nearest"] or dist<out["nearest"][kind]["distance_mm"]:
                out["nearest"][kind]=row
        for base,side in [(1,"left"),(12,"right")]:
            matches=[]
            for overlap in getattr(scene,side).fixed_overlaps():
                a,b=overlap["segments"]
                i,j=base+a-1,base+b-1
                # The terminal segment also carries the hand and both fingers.
                candidates=range(j,base+11) if b==8 else [j]
                closest=min((float(distances[n,pairs.index((i,k))]),k) for k in candidates)
                matches.append({**overlap,"mesh_mm":closest[0],"links":[names[i],names[closest[1]]]})
            out["fixed_pairs"][side]=matches
            for g,group in enumerate(("rack","body_spheres")):
                idx=min(range(base,base+11),key=lambda i:ext[n,g,i-1,0])
                gap,ball=ext[n,g,idx-1]
                out["nearest"][side+"_"+group]=dict(link=names[idx],sphere=int(ball),distance_mm=float(gap))
        out["workspace"]=scene.workspace_review(q,q[8:15],limits)
    return result


if __name__=="__main__":
    print(json.dumps(compare(*map(Path,sys.argv[1:])),ensure_ascii=False,allow_nan=False,indent=2))
