"""Local files only. --capture accepts probe JSON.gz. No RPC, ROS or control import."""
from pathlib import Path
import sys,json,gzip,argparse,hashlib
V=Path(__file__).resolve().parents[1]
APP=V if (V/"site_config.py").is_file() else V/"app"
sys.path.insert(0,str(APP))
import numpy as np
import site_config as sc
import geometry as gm

def master_idle(snapshot):
    # Readiness for both masters at a pre-return snapshot, not proof of a safe path.
    # decode_collection_ack allows 0x10, or 0x30 with static-hold capability,
    # when both reported modes are released. Legacy right-only ACK 0 is ambiguous.
    if not isinstance(snapshot,dict):return False
    def released(d):
        return (isinstance(d,dict) and type(d.get('leader_ack')) is int
                and d['leader_ack'] in (0x10,0x30) and d.get('servo_released') is True
                and all(type(d.get(k)) is int and d[k]==0 for k in ('leader_left_mode','leader_right_mode')))
    a,b=[snapshot.get(k+'_master_align_detail') for k in ('left','right')]
    home=snapshot.get('home')
    return (released(a) and released(b) and a['leader_ack']==b['leader_ack']
        and snapshot.get('aligned') is True and snapshot.get('reaction_verified') is True
        and isinstance(home,dict) and home.get('busy') is False and home.get('phase')=='idle'
        and snapshot.get('right_return_phase')=='idle' and snapshot.get('left_static_hold_phase')=='idle'
        and snapshot.get('transitioning_arms')==[] and snapshot.get('recording',True) is None
        and all(snapshot.get(k) is False for k in ('left_master_align_active','right_master_align_active',
            'left_align_active','right_servo_release_required','right_servo_release_pending')))

def inspect(doc,capture=None,pair=None):
    rev=sc.RIGHT_PULL_REVISION
    l=doc['models'][rev]['policy']['empty']
    errors={}
    diagnostics={}
    def check(k,fn,*args):
        try:
            x=fn(*args)
            if x is False:raise ValueError('未满足')
            return x
        except (KeyError,ValueError,TypeError,IndexError,OSError,OverflowError) as exc:
            errors[k]=str(exc)
    check('workspace',sc.check_tcp_workspace,l)
    check('scene',gm.Scene,doc['scene'])
    check('tracking',lambda: bool((gm.finite(l['tracking_rad'],(7,))>0).all() and max(l['tracking_rad'])<=.18))
    check('gripper_calibration',sc.grip_bands,l)
    check('timing',sc.check_live_timing,l.get('live_report',{}),l)
    check('boot',lambda:l['live_report']['boot_id']==sc._current_boot())
    verified=check('config',lambda:sc.SiteParameters(doc).limits(rev,'empty'))
    check('identity',lambda:sc.require_pair(*pair) if pair else False)
    c=l.get('commissioning',{})
    for k in sc.PROOFS:check('proof/'+k,lambda:sc.is_digest(c['proofs'][k]))
    for k in sc.SCALARS:
        if k!='rest_rad' or l.get(k)!=None:check('scalar/'+k,sc.positive,l.get(k),k)
    check('geometry',lambda:gm.Scene(doc['scene']).validate_cell(l))
    if capture is not None:
        if capture.get('diagnostic_only'):
            errors['scope']='停稳专项诊断不能替代正式验收'
        if capture.get('warnings'):errors['capture_warnings']='有采样告警，仅供复核'
        r=capture['ros']
        if not r:raise ValueError('无采样')
        names=['openarm_'+s+'_'+j for s in ('left','right') for j in
              [*(f'joint{i}' for i in range(1,8)),'finger_joint1']]
        if capture['channels']!=names or capture['parameters']['gripper_max_rad']!=-1.0472:
            raise ValueError('通道或标定错误')
        check('boot_capture',lambda:capture['boot_id']==sc._current_boot())
        check('drive_epoch',lambda:r[-1]['drive_epoch']==c['drive_epoch'])
        check('saved_capture',lambda:all(capture['saved_starts'][side]['actual']==pose['actual']
            and capture['saved_starts'][side].get('object_sha256')==sc.canonical_hash(pose)
            for side,pose in zip(('left','right'),pair)))
        check('stop_scale',lambda:0<capture['parameters']['act_stop_kp_scale']==c['stop_kp_scale']<1)
        check('protocol',lambda:all(x.get('drive_frame','').startswith('act-v6/') for x in r))
        snapshots=[capture["controller_before"],*capture.get("rest_checks",[]),capture["controller_after"]]
        check('controller',lambda:all(s['modes']==['FOLLOW','FOLLOW'] and
            s['state']=='RUNNING' and s['fault_bits']==0 and s['feedback_fresh_for_control'] is True
            for s in snapshots) and all(row.get("fault_bits",0)==0 for row in r))
        check('master_idle',lambda:all(master_idle(s) for s in snapshots))
        check('session',lambda:all(snapshots[0].get(k) and snapshots[0][k]==s[k] for s in snapshots for k in ('leader_session_id','watchdog_session_id','applied_axes')))
        q=gm.finite(r[-1]['position'],(16,)).copy();q[[7,15]]/=.044
        check('model',sc.model_start,q[8:],'记录末帧')
        check('range',sc.model_range,q)
        if 'right_start_rule' in doc.get('empty_trial_report',{}) and verified is None:
            errors['95']='联合报告或现场域尚未核定，无法判定95起姿'
        else:
            check('95',sc.check_pull95,q[8:],verified or l,'记录末帧')
        check('left',lambda: not sc.mixed_exceeds(np.r_[q[:8]-sc.LEFT95_STATE,np.zeros(8)],dict(l,_v6=True),'pose_rad'))
        old=gm.finite(capture['controller_after']['applied_axes'],(16,)).copy()
        old[[7,15]]/=-1.0472
        def residual():
            b=sc.empty_budget(gm.Chain(doc['scene']['right']))
            diagnostics['right_static_gap_rad']=(old-q)[8:15].tolist()
            diagnostics['budget_rad']=b
            diagnostics['remaining_rad']=sc.transfer_allowance(q,old,dict(l,_v6=True),b)
        check('handover',residual)
        def rest():
            history=[]
            for x in r:
                f=x['drive_frame'].split('/')
                if (x.get('velocity_unit')!='motor_rad_s' or tuple(map(int,f[1:7]))!=tuple(
                    x['drive_sample_ns']+x['modes']+x['drive_epoch']) or x['drive_epoch']!=r[-1]['drive_epoch']):
                    raise ValueError('源时间、单位或驱动版本不符')
                if x['modes']!=[0,0]:history.clear();continue
                a=gm.finite(x['position'],(16,)).copy();a[[7,15]]/=.044
                tr=sc.drive_trace(f)
                for side,k in zip(tr,(7,15)):
                    if abs(side['motor_q']/-1.0472-a[k])>1e-9 or abs(side['motor_dq']-x['velocity'][k])>1e-9:
                        raise ValueError('夹爪单位或反馈不一致')
                history.append((x['drive_sample_ns'],x['received_monotonic_ns'],a,x['velocity'],x['effort'],tr))
            measured=dict(l,_v6=True)
            if measured.get('rest_rad') in (None,''):measured['rest_rad']=0.
            tail=sc.rest_window(history,measured,r[-1]['received_monotonic_ns'])
            diagnostics['tail']=tail
            if l.get('static_release'):
                for row in history[-tail['rows']:]:
                    sc.risk_reserve(row[2],old,measured,diagnostics['budget_rad'])
        check('rest_tail',rest)
        def sampled():
            e=gm.finite([x['effort'] for x in r],(len(r),16))[:,[7,15]]
            diagnostics.update(drive_epoch=r[-1]['drive_epoch'],boot_id=capture['boot_id'],
                stop_kp_scale=capture['parameters']['act_stop_kp_scale'],
                observed_grip_min_nm=e.min(0).tolist(),observed_grip_max_nm=e.max(0).tolist(),
                observed_grip_fraction=q[[7,15]].tolist(),source_frames=len(r))
        check('feedback',sampled)
        def geometry():
            scene=gm.Scene(doc['scene']);scene.validate_cell(l);scene.in_cell(q,l)
            scene.in_cell(old,l)
            return scene.workspace_review(q,old[8:15],l)['outside_axes']==''
        check('pose_geometry',geometry)
    else:errors['capture']='无双侧现场反馈'
    # Present one relevant action. Keep all independent findings available for diagnosis.
    next_step="资料复核结束，未签发运动许可"
    for keys,action in (
            (("controller","master_idle","session","scope"),"只使用无故障、双臂跟随且主臂已释放的当前记录"),
            (("identity","saved_capture","95","model","left"),"核对第 95 条双侧保存文件与当前实测"),
            (("workspace","scene","geometry","pose_geometry"),"核对本场地工作区、停止余量与全臂净距"),
            (("gripper_calibration","rest_tail","handover","capture"),"核对同工况停稳、双爪受力及交接记录"),
            (("timing","boot"),"复用本次启动的影子时序或检查当前输入链"),
            (("config",),"核对现有联合验收记录")):
        if any(k in errors for k in keys):
            next_step=action
            break
    if errors and next_step=="资料复核结束，未签发运动许可":
        next_step="请核对未通过的资料项"
    return dict(motion_authorized=False,read_only=True,next_step=next_step,diagnostics=diagnostics,status='BLOCKED' if errors else 'DOCUMENT_CHECK_ONLY',
                issues=errors,settings_digest=sc.binding(l,doc) if c else None,scene_digest=sc.canonical_hash(doc['scene']),
                cell_digest=sc.canonical_hash(l.get('geometry_cell')))
def brief(result):
    """Each issue appears once. Diagnostics never grant a motion permit."""
    groups=[
        ('控制与反馈','确认双侧通信、无故障和停止保护，使用本次开机的反馈。'),
        ('第95条与现场路径','核对保存位和实际起姿，核对新场地净距与停车空间，需回位时另查路径。'),
        ('受力与接管','同一次记录核对停稳、夹爪和 J4/J7 保持及释放。'),
        ('模型与现场验收','核对三相机、预测和现场配置，完成联合验收。')]
    def category(k):
        if k in {'input','capture','capture_warnings','scope','controller','master_idle','drive_epoch',
                'protocol','session','boot_capture','stop_scale','proof/estop_fall','proof/watchdogs','proof/wiring'}:return 0
        if k.startswith('capture_identity/') or k in {'identity','saved_capture','model','range','95','left',
                'workspace','geometry','pose_geometry','scene','proof/return_path','proof/payload','proof/stop',
                'scalar/stop_distance_m','scalar/clearance_margin_m','scalar/pose_rad','scalar/grip_fraction'}:return 1
        if k in {'effort','gripper_calibration','rest_tail','handover','tracking','proof/handover',
                'proof/standstill','proof/tracking','proof/effort','scalar/rest_rad','scalar/rest_rad_s','scalar/handover_rad'}:return 2
        return 3
    counts=[0]*len(groups)
    for key in result["issues"]:counts[category(key)]+=1
    return dict(status=result["status"],motion_authorized=False,read_only=True,next_step=result.get("next_step"),
                pending=[dict(area=label,check=hint,details=n)
                         for (label,hint),n in zip(groups,counts) if n],
                detail_count=len(result["issues"]))

if __name__=='__main__':
    ap=argparse.ArgumentParser()
    ap.add_argument('--brief',action='store_true',help='只显示四组待核事项，省略本参数可看明细')
    ap.add_argument('--site',type=Path,default=V/'review/site.draft.json')
    ap.add_argument('--capture',type=Path)
    ap.add_argument('--pair',type=Path)
    args=ap.parse_args()
    try:
        capture=None
        if args.capture:
            buf=args.capture.read_bytes()
            if buf.startswith(b'\x1f\x8b'):buf=gzip.decompress(buf)
            if b'ACT_READ=' in buf:
                rows=[s for s in buf.splitlines() if s.startswith(b'ACT_READ=')]
                if len(rows)!=1:raise ValueError('要求单次完整只读采样')
                buf=rows[0].split(b'=',1)[1]
            capture=json.loads(buf)
        pair=[json.loads((args.pair/(s+'-start-pose.json')).read_bytes()) for s in ('left','right')] if args.pair else None
        doc=json.loads(args.site.read_bytes())
        r=inspect(doc,capture,pair)
        if pair and capture:
            for side in ['left','right']:
                digest=hashlib.sha256((args.pair/(side+'-start-pose.json')).read_bytes()).hexdigest()
                if digest!=capture.get('saved_starts',{}).get(side,{}).get('sha256'):
                    r['issues']['capture_identity/'+side]='采样与当前保存位文件不一致'
        if args.site==sc.CONFIG:
            try:sc.Commission().limits(sc.RIGHT_PULL_REVISION,'empty')
            except Exception as exc:r['issues']['evidence_files']=str(exc)
        else:
            r['issues']['not_installed']='仅草稿或副本，未核验正式文件权限及证据原件'
        if r['issues']:
            r['status']='BLOCKED'
            if r["next_step"]=="资料复核结束，未签发运动许可":r["next_step"]="核对保存位、正式记录与证据原件"
    except Exception as e:r=dict(status='BLOCKED',issues={'input':str(e)},motion_authorized=False)
    print(json.dumps(brief(r) if args.brief else r,ensure_ascii=False,indent=2,allow_nan=False))
    sys.exit(2 if r['issues'] else 0)
