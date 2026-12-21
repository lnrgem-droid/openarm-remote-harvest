"""Unsigned, non-actuating input to the joint right-pull review."""
import json
from pathlib import Path
import site_config as sc


def draft95(arms=None, report=None):
    rv = sc.RIGHT_PULL_REVISION
    scene = json.loads(Path(__file__).with_name("cell95.json").read_bytes())["chains"]
    if arms is not None:
        if set(arms)!={"left","right"}:
            raise ValueError("设备关节信息不完整")
        for side, arm in arms.items():
            for k in ("joint_xyz_m","joint_rpy_rad","joint_axis","lower_rad","upper_rad"):
                if k in ("lower_rad","upper_rad"):
                    fn=max if k=="lower_rad" else min
                    if len(arm[k])!=7 or any(fn(a,b)!=a for a,b in zip(scene[side][k],arm[k])):
                        raise ValueError("候选范围超出本机硬限位 "+side+"."+k)
                elif arm[k]!=scene[side][k]:
                    raise ValueError("设备与第95条几何基准不符 "+side+"."+k)
    scene.update(frame='openarm_body_link0',obstacle_spheres=[])
    l=dict.fromkeys(sc.SCALARS+('tracking_rad','effort_abs_max','prediction_jump_rad',
        'grip_tracking','tcp_min_m','tcp_max_m','handover_grip_fraction'))
    # The trial duration is specified. Site limits need evidence for this setup.
    l.update(duration_s=1.,
             live_report=report if report is not None else {},evidence={k:None for k in sc.POLICY_EVIDENCE if k not in sc.JOINT_POLICY})
    l['commissioning']=dict(version=sc.EMPTY_GUARD,episode_sha256=sc.PULL95_SHA256,condition_sha256=None,drive_epoch=[None,None],approved=False,
                settings_sha256=None,cell_sha256=None,scene_sha256=None,proofs=dict.fromkeys(sc.PROOFS),
                drive_torque_abs_nm=[None]*14,switch_feedforward_nm=[None]*14,grip_rest_span=[None,None],stop_kp_scale=None)
    l['commissioning']['gripper_empty']=dict(condition_sha256=None,trace_sha256=None,
            empty_min_nm=[None,None],empty_max_nm=[None,None],uncertainty_nm=[None,None],
            lower_challenge_max_nm=[None,None],upper_challenge_min_nm=[None,None])
    l['geometry_cell']=dict(approved=False,whole_box_and_stopping_verified=False,frame=scene['frame'],
        condition_sha256=None,scene_sha256=None,obstacle_count=None,low=[None]*16,high=[None]*16,pairs={})
    doc=dict(valid_until_unix_s=None,witnesses=[None,None],empty_trial_report=dict(revision=rv,record_id=None,
             right_start_rule=sc.START95_RULE,covered_checks=list(sc.EMPTY_SCOPE),approved=False),
             evidence={k:None for k in sc.EVIDENCE if k not in sc.JOINT_GLOBAL},
             scene=scene,models={rv:dict(policy=dict(empty=l))})
    # Without a measured tolerance, the runtime requires identical positions.
    l.pop("rest_rad")
    return doc
