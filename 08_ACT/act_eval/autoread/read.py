"""Read-only ACT telemetry. Never imports the motion UI or changes site.json."""
import datetime,gzip,json,math,os,queue,shlex,subprocess,sys,threading,uuid
from pathlib import Path
import numpy as np
if __package__:
    from .probe import NAMES
else:
    from probe import NAMES

ROOT=Path(__file__).resolve().parent
if not __package__:sys.path.insert(0,str(ROOT.parent))
REF=json.loads((ROOT/'reference.json').read_text())
OUT=ROOT.parent/'验收记录'/'自动读取'
ROLES=('left_wrist','right_wrist','chest')
AXES=[*range(7),*range(8,15)]

def fetch():
    shell='source /opt/ros/humble/setup.bash && exec env ROS_LOCALHOST_ONLY=1 /usr/bin/python3 -B -'
    args=['ssh','-T','-o','BatchMode=yes','-o','StrictHostKeyChecking=yes','-o','ConnectTimeout=4',
          '-o','ServerAliveInterval=2','-o','ServerAliveCountMax=2','openarm-jetson',shlex.join(['bash','-c',shell])]
    try:
        result=subprocess.run(args,input=(ROOT/'probe.py').read_text(),capture_output=True,text=True,timeout=23)
    except subprocess.TimeoutExpired:raise ValueError('读取超时，未取得完整结果')
    for line in result.stdout.splitlines():
        if line.startswith('ACT_ERROR='):raise ValueError(line[10:])
        if line.startswith('ACT_READ=') and result.returncode==0:return json.loads(line[9:])
    reason=(result.stderr.strip() or '未取得数据')[-220:]
    if result.returncode==255:
        link=Path('/sys/class/net/enp59s0/carrier')
        if link.exists() and link.read_text().strip()=='0':
            raise ValueError('有线网口 enp59s0 没有链路。请确认笔记本和 Jetson 的直连网线，连接后重新读取。')
        raise ValueError('无法连接 Jetson（192.0.2.2）\n'+reason)
    raise ValueError('远端读取未完成\n'+reason)

def controller_lines(data):
    before, after = [data.get("controller_" + k) or {} for k in ("before", "after")]
    if not after.get("state"):
        return ["控制器状态未知，不能判断是否可回位"]
    flags = []
    for item in (before, after):
        if item.get("state") != "RUNNING" or item.get("fault_bits") != 0:
            reason = item.get("reason", "")
            if reason == "leader action receive timeout":
                reason = "主臂动作包超时"
            flags.append(f"{item.get('state') or '未知'} · {reason or '控制状态不可用'}")
        if item.get("aligned") is not True or item.get("feedback_fresh_for_control") is not True:
            flags.append("对齐或反馈未确认")
    if any(not before.get(k) or before[k] != after.get(k)
           for k in ("leader_session_id", "watchdog_session_id")):
        flags.append("会话变化或未知，请重读")
    if before.get("modes") != after.get("modes"):
        flags.append("跟随模式变化，请重读")
    home = after.get("home") or {}
    if home.get("busy") or home.get("phase") == "failed" or after.get("right_return_phase") not in (None,"idle","hold"):
        flags.append("回位未完成，请查看控制台")
    modes = " / ".join(str(v or "?") for v in after.get("modes", []))
    result = ["控制器 · " + (" · ".join(dict.fromkeys(flags)) if flags else "采样前后 RUNNING")
              + "    左 / 右 " + modes]
    if flags:
        return result
    target = after.get("left_target_rad")
    if isinstance(target, list) and len(target) == 7 and type(target[6]) in (int, float):
        current = data["ros"][-1]["position"][6]
        text = f"左 J7  末帧 {math.degrees(current):.2f}°    采样后目标 {math.degrees(target[6]):.2f}°"
        held = home.get("handover_follower_rad")
        if (home.get("side") == "left" and home.get("phase") == "completed"
                and isinstance(held, list) and len(held) == 8 and type(held[6]) in (int, float)):
            text += f"    上次交接 {math.degrees(held[6]):.2f}°"
        result.append(text)
    return result


def summarize(data):
    rows=data['ros']
    if len(rows)<2 or data['channels']!=NAMES:raise ValueError('反馈不足或通道顺序异常')
    t=np.array([r['ros_stamp_ns'] for r in rows],dtype=np.int64)
    mono=np.array([r['received_monotonic_ns'] for r in rows],dtype=np.int64)
    if np.any(np.diff(t)<=0) or np.any(np.diff(mono)<=0):raise ValueError('反馈时间戳异常')
    q,v,f=[np.array([r[k] for r in rows],float) for k in ('position','velocity','effort')]
    if any(a.shape!=(len(rows),16) or not np.isfinite(a).all() for a in (q,v,f)):raise ValueError('通道缺失或读数异常')
    span=(mono[-1]-mono[0])/1e9
    age=(data['end_monotonic_ns']-mono[-1])/1e6
    gap=float(np.diff(mono).max()/1e6)
    if not 0<=age<=300 or span<5.8:raise ValueError('记录中断或末帧已过期，本次不用于起姿判断')
    warnings=list(data.get('warnings',[]))
    if gap>100:warnings.append('关节记录有超过 100 ms 的间隔')
    d=dict(boot_id=data['boot_id'],site_installed=data['site_installed'],parameters=data.get('parameters',{}),
           frames=len(rows),seconds=float(span),max_gap_ms=gap,channels=NAMES,episode_sha256=REF['episode_sha256'],
           last_position=q[-1].tolist(),position_span=np.ptp(q,axis=0).tolist(),velocity_abs_max=np.max(abs(v),axis=0).tolist(),
           effort_abs_max=np.max(abs(f),axis=0).tolist(),grip_fraction=(q[-1,[7,15]]/.044).tolist(),
           max_joint_span_rad=float(np.ptp(q[:,AXES],axis=0).max()),max_joint_speed_rad_s=float(abs(v[:,AXES]).max()),
           warnings=warnings,units='关节 rad、rad/s；夹爪位置 m；速度和力矩按驱动原始值记录。')
    d['controller'] = {k:data.get("controller_" + k) for k in ("before","after")}
    d['controller_lines'] = controller_lines(data)
    if all('drive_sample_ns' in r for r in rows):
        ts=np.array([r['drive_sample_ns'] for r in rows])
        if (len({tuple(r['drive_epoch']) for r in rows})!=1 or (np.diff(ts,axis=0)<0).any()
                or (np.diff(ts.min(axis=1))<0).any()):
            raise ValueError('驱动重启或采样时间异常')
        d['max_drive_age_ms']=float((mono[:,None]-ts).max()/1e6)
        if any(r.get('modes')!=rows[0].get('modes') for r in rows):warnings.append('记录期间驱动模式有变化')
    else:warnings.append('缺少独立驱动时间戳，只有 ROS 发布时刻')
    starts=data.get("saved_starts") or {}
    from site_config import SAVED_HASHES
    d["pair95"]=tuple(starts.get(s,{}).get("object_sha256") for s in ("left","right"))==SAVED_HASHES
    d["motion_authorized"]=False
    delta=q[-1,8:15]-REF['saved'][:7]
    d['right_minus_95_deg']=np.degrees(delta).tolist()
    d['right_grip_minus_95_pp']=float((d['grip_fraction'][1]-REF['saved'][7]/-1.0472)*100)
    d['start_offsets_deg']=np.degrees(q[-1,8:15]-REF['median']).tolist()
    d['outside_model']=[f'J{i+1}' for i,x in enumerate(q[-1,8:15]) if not REF['median'][i]-.05<=x<=REF['median'][i]+.05]
    if not REF['grip'][0]<=d['grip_fraction'][1]<=REF['grip'][1]:d['outside_model'].append('夹爪')
    d['gains_vs_deployment']={k:'缺失' if k not in d['parameters'] else '一致' if d['parameters'][k]==v else '变化' for k,v in REF['deployment'].items()}
    d['camera']={}
    for role in ROLES:
        stamps=[s for r,s,seq in data.get('camera',[]) if r==role and t[0]<=s<=t[-1]]
        m=dict(count=len(stamps))
        if len(stamps)>1 and min(np.diff(stamps))>0:
            idx=np.clip(np.searchsorted(t,stamps),1,len(t)-1)
            nearest=np.minimum(t[idx]-stamps,stamps-t[idx-1])/1e6
            m.update(nearest_ros_p95_ms=float(np.percentile(nearest,95)),nearest_ros_max_ms=float(nearest.max()))
        else:warnings.append(role+' 缺少可配对的相机时间戳')
        d['camera'][role]=m
    d['note']='本次观测未经签核。相机数据为各帧到最近 ROS 关节发布时刻之差，不能代替 ACT 同步输入、连续性及推理时效检查。'
    return d

def display(d):
    arm=('起姿超出训练要求：'+'、'.join(d['outside_model'])) if d['outside_model'] else '右七轴和右夹爪在训练起姿范围内'
    offsets='  '.join(f'{x:+.2f}°' for x in d['start_offsets_deg'])
    diff=max(abs(x) for x in d['right_minus_95_deg'])
    g=list(d['gains_vs_deployment'].values())
    config = "现场配置文件已找到，待校验" if d["site_installed"] else "缺少正式 site.json"
    identity="双侧保存位与第 95 条原件一致" if d.get("pair95") else "双侧第 95 条完整身份未核实"
    lines=[identity,f"双臂 16 路   ·   {d['frames']} 帧   ·   {d['seconds']:.2f} 秒   ·   {config}",arm,
       f"J1–J7 相对训练中位数（实机要求 ±0.05 rad） {offsets}",
       f"末帧与第 95 条的七轴最大偏差 {diff:.3f}°，右夹爪相差 {d['right_grip_minus_95_pp']:+.2f} 个百分点",
       f"左夹爪 {d['grip_fraction'][0]:.1%}    右夹爪 {d['grip_fraction'][1]:.1%}",
       f"双臂最大位置波动 {d['max_joint_span_rad']:.6f} rad    速度峰值 {d['max_joint_speed_rad_s']:.5f} rad/s",
       f"与部署存档对比，增益一致 {g.count('一致')}/{len(g)} 项，变化 {g.count('变化')} 项，未读到 {g.count('缺失')} 项",
       '相机时间戳帧数    '+'     '.join(f"{name} {d['camera'][r]['count']}" for name,r in zip(('左腕','右腕','胸前'),ROLES))]
    if 'max_drive_age_ms' in d:lines.append(f"驱动反馈最大年龄 {d['max_drive_age_ms']:.2f} ms")
    # Old teaching extrema and historical workspaces remain in the saved diagnostic only.
    return '\n'.join(d.get("controller_lines",[])+lines+d['warnings']+[d['note']])

def record(data,base=OUT):
    d=summarize(data)
    try:
        if __package__:
            from .empty_review import assess, lines, left_handover
        else:
            from empty_review import assess, lines, left_handover
        review=assess(data['ros'],data['channels'],d['parameters'].get('urdf_path_sha256'),
                      starts=data.get("saved_starts"), gripper_max_rad=d["parameters"].get("gripper_max_rad"))
        review['left_handover']=left_handover(data,review)
        d['empty_review_lines']=lines(review)
        d['empty_review']=review
    except Exception as exc:
        # A missing local model must never discard fresh telemetry.
        d['empty_review_lines']=['空载复核不可用 · '+str(exc)]
        d['empty_review']={'error':str(exc),'motion_authorized':False}
    dest=base/(datetime.datetime.now().strftime('%Y%m%d-%H%M%S')+'-'+uuid.uuid4().hex[:6])
    dest.mkdir(parents=True,exist_ok=False)
    with gzip.open(dest/'原始反馈.json.gz','wt',encoding='utf-8') as file:json.dump(data,file,ensure_ascii=False,allow_nan=False)
    (dest/'读取报告.json').write_text(json.dumps(d,ensure_ascii=False,indent=2,allow_nan=False))
    (dest/'核对结果.txt').write_text(display(d)+'\n')
    return dest,display(d)

def window():
    import tkinter as tk
    root=tk.Tk()
    root.title('ACT 自动读取（只读）')
    root.configure(bg='#edf2f6',padx=24,pady=20)
    opts=dict(bg='#edf2f6',anchor='w',justify='left',wraplength=670)
    tk.Label(root,text='ACT  /  双臂保存起始位与空载复核',font=('Noto Sans CJK SC',17,'bold'),fg='#132d40',**opts).pack(fill='x')
    tk.Label(root,text='只读采样约 6 秒    ·    不控制机械臂    ·    不修改 site.json',font=('Noto Sans CJK SC',11),fg='#006758',**opts).pack(fill='x')
    menu=tk.Frame(root,bg=opts['bg'])
    menu.pack(side='bottom',fill='x')
    body=tk.Frame(root,bg=opts['bg'])
    body.pack(fill='both',expand=True,pady=6)
    scroll=tk.Scrollbar(body)
    scroll.pack(side='right',fill='y')
    info=tk.Text(body,font=('Noto Sans CJK SC',11),width=76,wrap='char',borderwidth=0,
                 height=min(24,max(8,(root.winfo_screenheight()-260)//24)),
                 bg=opts['bg'],yscrollcommand=scroll.set)
    info.pack(fill='both',expand=True)
    scroll.configure(command=info.yview)
    def message(text,colour):
        info.configure(state='normal',fg=colour)
        info.delete('1.0','end')
        info.insert('1.0',text)
        info.yview_moveto(0)
        info.configure(state='disabled')
    events=queue.Queue()
    def task():
        try:events.put(record(fetch()))
        except Exception as exc:events.put((None,str(exc)))
    def poll():
        if events.empty():root.after(100,poll);return
        folder,text=events.get()
        message(text,'#132d40' if folder else '#a2391b')
        again.configure(state='normal')
        if folder:show.configure(state='normal',command=lambda:subprocess.Popen(['xdg-open',str(folder)]))
    def start():
        again.configure(state='disabled')
        show.configure(state='disabled')
        message('正在连接 Jetson 并读取双臂、夹爪与相机时间戳…','#486477')
        threading.Thread(target=task,daemon=True).start()
        root.after(100,poll)
    again=tk.Button(menu,text='重新读取',bg='#006758',fg='white',command=start,padx=14,pady=6)
    again.pack(side='left')
    show=tk.Button(menu,text='打开本次报告目录',state='disabled',padx=12,pady=6)
    show.pack(side='left',padx=10)
    tk.Button(menu,text='关闭',command=root.destroy,padx=12,pady=6).pack(side='right')
    start()
    root.mainloop()

if __name__=='__main__':
    if '--read' in sys.argv:
        try:
            directory,text=record(fetch())
            print(text,directory,sep='\n')
        except Exception as exc:sys.exit(str(exc))
    else:window()
