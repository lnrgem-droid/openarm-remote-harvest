"""Import a measured, explicitly scoped clearance report into a NEW unsigned draft.
No ROS, transport, actuator, approval or installation entry point.
"""
import argparse,copy,hashlib,json,sys
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1]
APP=ROOT if (ROOT/"site_config.py").is_file() else ROOT/"app"
sys.path.insert(0,str(APP))
import geometry as gm
import site_config as sc
import numpy as np

def kind(key,mount):
    if mount:return "mounts"
    return "external" if key.endswith("|all_external") else "internal"

def template():
    groups=[]
    for cat in ('mounts','internal','external'):
        groups.append(dict(category=cat,members=[k for k,m in gm.coverage_keys() if kind(k,m)==cat],
            verified_for_every_member=False,mechanical_review=False,
            forbidden_clearance_lower_m=None,relative_stop_upper_m=None,
            uncertainty_upper_m=None,additional_margin_m=None))
    return dict(episode_sha256=sc.PULL95_SHA256,version=sc.EMPTY_GUARD,approved=False,
                frame="openarm_body_link0",source_record=None,condition_sha256=None,scene_sha256=None,
                low=None,high=None,whole_box_and_stopping_verified=False,groups=groups)

def unique(items):
    row={}
    for k,v in items:
        if k in row:raise ValueError("报告包含重复字段 "+k)
        row[k]=v
    return row

def assemble(doc,raw):
    data=copy.deepcopy(doc)
    p=data['models'][sc.RIGHT_PULL_REVISION]['policy']['empty']
    c=p['commissioning']
    cell=p['geometry_cell']
    r=json.loads(raw,object_pairs_hook=unique)
    if (data['empty_trial_report'].get('approved') is not False or c.get('approved') is not False
        or cell.get('approved') is not False or cell.get('whole_box_and_stopping_verified') is not False
        or data['empty_trial_report'].get('revision')!=sc.RIGHT_PULL_REVISION
        or data['empty_trial_report'].get('right_start_rule')!=sc.START95_RULE
        or cell.get('pairs')!={} or c.get('settings_sha256') or c.get('cell_sha256')):
        raise ValueError('仅接受未签核且无既有净距结果的新草稿')
    if (r.get('version')!=sc.EMPTY_GUARD or c.get('version')!=sc.EMPTY_GUARD
        or r.get('episode_sha256')!=sc.PULL95_SHA256 or c.get('episode_sha256')!=sc.PULL95_SHA256
        or r.get('approved') is not True or r.get('whole_box_and_stopping_verified') is not True
        or not isinstance(r.get('source_record'),str) or not r['source_record'].strip()
        or not sc.is_digest(c.get('condition_sha256')) or r.get('condition_sha256')!=c['condition_sha256']
        or r.get('scene_sha256')!=sc.canonical_hash(data['scene'])
        or any(x!='openarm_body_link0' for x in (r.get('frame'),cell.get('frame'),data['scene'].get('frame')))):
        raise ValueError('净距报告未核定或不属于本次工况、版本及场景')
    scene=gm.Scene(data['scene'])
    sc.check_tcp_workspace(p)
    for k in ['condition_sha256','scene_sha256','low','high']:
        old=cell.get(k)
        if old is not None and old!=[None]*16 and old!=r[k]:raise ValueError('验收域或绑定已改变 '+k)
        cell[k]=r[k]
    if c.get("scene_sha256") not in (None,r["scene_sha256"]):raise ValueError('现场版本冲突')
    if cell.get("obstacle_count") not in (None,len(scene.objects)):raise ValueError("障碍物数量冲突")
    c['scene_sha256']=r['scene_sha256']
    cell['obstacle_count']=len(scene.objects)
    lo,hi=[gm.finite(cell[k],(16,)) for k in ('low','high')]
    anchor=np.r_[sc.LEFT95_STATE,sc.PULL95_STATE]
    if (np.any(lo>=hi) or np.any(lo>anchor) or np.any(hi<anchor)
            or np.any(lo[[7,15]]<0) or np.any(hi[[7,15]]>1)):
        raise ValueError('未覆盖第95条双臂实测基准或关节范围无效')
    for x in (lo,hi):
        scene.left.points(x[:7])
        scene.right.points(x[8:15])
    expected=dict(gm.coverage_keys())
    digest=hashlib.sha256(raw).hexdigest()
    for group in r['groups']:
        members=group['members']
        if (not isinstance(members,list) or not members or group.get('verified_for_every_member') is not True):
            raise ValueError('分组缺少明确覆盖范围或逐对有效的保守界')
        for k in members:
            if not isinstance(k,str) or k not in expected or k in cell['pairs']:
                raise ValueError('未知或重复的碰撞对')
            mount=expected[k]
            if group['category']!=kind(k,mount) or group.get('mechanical_review') is not mount:
                raise ValueError('装配面归类或界面审核不符 '+k)
            # Same or more conservative than individual limits if the source
            # explicitly certifies these extrema over every named pair.
            cell['pairs'][k]=dict(interface=mount,mechanical_review=group["mechanical_review"],
                minimum_m=group['forbidden_clearance_lower_m'],relative_stop_m=group['relative_stop_upper_m'],
                uncertainty_m=group['uncertainty_upper_m'],extra_m=group['additional_margin_m'],source_sha256=digest)
    residual=gm.cell_clearance(cell,p,gm.nominal_bounds(lo,hi,data['scene']))
    # Leave BOTH cell approval fields false. No human, commissioning or config approval is inferred.
    return data,dict(approved=False,motion_authorized=False,pairs=len(cell['pairs']),
                     report_sha256=digest,minimum_residual_m=residual)

if __name__=='__main__':
    ap=argparse.ArgumentParser(description='单份实装净距报告导入未签核副本')
    for field in ('source_draft','report','new_draft'):ap.add_argument(field,type=Path)
    opt=ap.parse_args()
    data,status=assemble(json.loads(opt.source_draft.read_bytes(),object_pairs_hook=unique),opt.report.read_bytes())
    payload=json.dumps(data,ensure_ascii=False,allow_nan=False,indent=2)
    with opt.new_draft.open('x',encoding='utf-8') as dst:dst.write(payload+'\n')
    print(json.dumps(status,ensure_ascii=False,indent=2))
