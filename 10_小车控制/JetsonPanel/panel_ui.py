import sys
from select import select as readable
import fcntl
import json
import os
import signal
import subprocess as sp
import tempfile
import time
from pathlib import Path

import rclpy
from std_msgs.msg import String
from ament_index_python.packages import get_package_share_directory
from rc_input import Input

clock = time.monotonic
share = Path(get_package_share_directory('rc_chassis_control'))
source = Input(share)
distance = float(source.lift['lift_distance_mm'])
rpm = float(source.lift['lift_rpm'])
lock = open(Path('.lock'),'a')
try:
    fcntl.flock(lock,fcntl.LOCK_EX | fcntl.LOCK_NB)
except BlockingIOError:
    print('@panel '+json.dumps([0,0,'busy'],ensure_ascii=False),flush=True)
    raise SystemExit('已有面板占用 Jetson，请先关闭原窗口')

# One SSH owner for the lifetime of the window. A new ROS process and a
# new PTY are created only on explicit activation, never on handover.
master = slave = None
lift = False
switch_at = draining = None
switch_error = ''
tmp = tempfile.TemporaryDirectory()
launch = Path(tmp.name)/'panel.launch.py'
original = (share/'launch/rc_chassis_control.launch.py').read_text()
marker = "{'enable_output': ParameterValue("
if original.count(marker) != 1:
    raise RuntimeError('启动文件版本不匹配')

def open_input():
    global master, slave
    master, slave = os.openpty()
    os.set_blocking(master,False)
    launch.write_text(original.replace(marker, "{'serial_port': "+repr(os.ttyname(slave))+", 'enable_output': ParameterValue("))

def close_input():
    global master, slave
    if master is not None:
        os.close(master)
        os.close(slave)
        master = slave = None

rclpy.init(args=[])
node = rclpy.create_node('rc_panel')
reports = {}
def receive(name, msg):
    reports[name] = (clock(), json.loads(msg.data))
for name in ('rc_chassis','rc_can1'):
    node.create_subscription(String,'/'+name+'/status',lambda msg,n=name: receive(n,msg),1)

parked_at = 0
rx_time, rx_value = 0, None
ch7 = {k: round(source.maps[7].points[label]) for k,label in
       [('上升','upper'), ('下降','lower'), ('','middle')]}
packets = {('驻车',''): source.packet('驻车')}
def turn_packet(direction):
    """Double the normalized steering input, keeping CH8 and all other axes intact."""
    from rc_chassis_control.rc_calibrate import crc16
    frame = bytearray(source.packet('行驶', direction))
    axis = source.maps[source.s]
    offset = 2 * source.s  # two-byte header, one-based channels
    raw = int.from_bytes(frame[offset:offset+2], 'big')
    value, _ = axis.evaluate(raw)
    target = min(1.0, 2 * abs(value))
    end = axis.points['positive' if direction == '向左' else 'negative']
    rest = axis.points['rest']
    span = abs(end - rest)
    travel = axis.deadzone + target * (span - axis.deadzone)
    adjusted = round(rest + (travel if end > rest else -travel))
    if value * axis.evaluate(adjusted)[0] <= 0:
        raise ValueError('转向校准异常，未启动底盘')
    frame[offset:offset+2] = adjusted.to_bytes(2, 'big')
    frame[35:37] = crc16(frame[:35]).to_bytes(2, 'little')
    return bytes(frame)

for direction in ('向左','向右'):
    packets['行驶', direction] = turn_packet(direction)
for name,value in ch7.items():
    frame = source.packet('升降',name)
    if int.from_bytes(frame[14:16],'big') != value:
        raise RuntimeError('CH7 映射与校准不符')
    packets['升降',name] = frame

def receiver(msg):
    global rx_time, rx_value
    data=json.loads(msg.data)
    if data.get('error') or data['flags'] & 12:
        rx_time, rx_value = 0, None
    else:
        rx_time, rx_value = data['timestamp'], data['channels'][6]

from yhs_can_interfaces.msg import ChassisInfoFb
feedback_time, feedback_gear = 0., None
def feedback(msg):
    global parked_at, feedback_time, feedback_gear
    fb, io = msg.ctrl_fb, msg.io_fb
    # Motor reports can republish the previous gear without a new header.
    # Compare the Jetson's own ROS clocks; no laptop clock is involved.
    stamp = msg.header.stamp
    age = (node.get_clock().now().nanoseconds - (stamp.sec*10**9 + stamp.nanosec))*1e-9
    valid = (0 <= age < .3 and not msg.error_fb.error_fb_level
             and not (io.io_fb_estop or io.io_fb_joypad_ctrl or io.io_fb_charge_state or io.io_fb_charger_sign))
    feedback_time = clock()-age if valid else 0.
    feedback_gear = fb.ctrl_fb_gear if valid else None
    stationary = (feedback_gear == 1 and abs(fb.ctrl_fb_x_linear)<.02
                  and abs(fb.ctrl_fb_y_linear)<.02 and abs(fb.ctrl_fb_z_angular)<2)
    parked_at = feedback_time if stationary else 0.

node.create_subscription(String,source.p.get('rc_frames_topic','/rc_receiver/frames'),receiver,1)
node.create_subscription(ChassisInfoFb,source.p['feedback_topic'],feedback,1)

mode, key = '驻车',''
last = changed = clock()
closing = None

note = ''
park_reason = ''
began = 0
observed = False
moving = False
disable_requested = None


def send_input():
    frame = packets.get((mode,key))
    if frame is None:
        frame = source.packet(mode,key)
    if os.write(master,frame)!=len(frame):
        raise IOError('串口写入不完整')

def select(m, reason='驻车'):
    global mode, changed, ready, park_reason, generation, held
    generation+=1
    held=""
    if m != '驻车':
        park_reason = ''
    elif mode != '驻车' or reason == '手动停止':
        park_reason = reason
        print('驻车请求 · '+reason, file=sys.stderr,flush=True)
    release(reason=reason)
    ready = False
    mode = m
    # Lift and park both send gear 1 and neutral CH7 when idle.
    # Reuse a fresh READY report instead of restarting the neutral wait.
    if not lift:
        changed = clock()

def release(event=None, reason='松开'):
    global key, changed, ready, note, disable_requested, generation
    if not key:
        return
    old = key
    key = ''
    generation+=1
    if not lift:
        # Neutral doesn't change gear. Recheck current feedback on every press.
        send_input()
        note = f'{old} · {reason}，已回中'
        return
    ready = False
    changed = clock()
    send_input()
    if lift:
        disable_requested = changed
        elapsed = changed-began
        result = '已确认到位' if reason=='到位' else '未确认到位'
        note = f'{old} {elapsed:.2f}s · {reason}回中 · {result}'
        print(note,file=sys.stderr,flush=True)

def disable_lift():
    global ready, changed, disable_requested, note
    if proc is None or closing or disable_requested is not None:
        return
    if key:
        release(reason='手动停止')
    else:
        ready = False
        changed = disable_requested = clock()
        send_input()
        note = '已请求升降电机失能'
def press(k):
    global key, began, observed, note, moving
    allowed = mode != '驻车' and ((k in ('上升','下降')) == (mode == '升降'))
    if allowed and not key and ready and not closing:
        key, began = k, clock()
        observed, moving, note = False, False, ''
        # Recheck feedback before writing, without waiting for the next GUI timer.
        update_input()
    return 'break'

ready = False
# Ask Linux to interrupt ROS launch even when the SSH session ends.
supervisor = """
import ctypes, os, signal, sys
parent = int(sys.argv[1])
if ctypes.CDLL(None).prctl(1, signal.SIGINT, 0, 0, 0) != 0 or os.getppid() != parent:
    sys.exit(1)
os.execvp(sys.argv[2], sys.argv[2:])
"""
proc = None
def activate(m):
    global proc, last, hint, lift, changed, switch_error
    if closing or key or switch_at is not None or draining is not None:
        return
    target_lift = m=='升降'
    if proc is not None:
        if target_lift == lift and disable_requested is None:
            switch_error = ''
            select(m)
        return
    if target_lift and distance != 230.0:
        hint='升降要求行程配置为 230 mm，已禁止启用升降'
        return
    try:
        state = sp.check_output(['systemctl','show','-p','ActiveState','--value','rc-chassis-control'],text=True).strip()
        if state not in ('inactive','failed'):
            publish('authorize')
            hint='请在终端完成授权，随后重新选择模式'
            return
        if not Path('/dev/ucan401').is_char_device() or sp.run(['fuser','-s','/dev/ucan401']).returncode != 1:
            hint='UCAN401 不可用或已被占用'
            return
        if any(node.count_publishers(t) for t in ('/rc_chassis/status','/rc_can1/status',source.p['feedback_topic'])):
            hint='检测到已有控制节点，请等待退出后重选'
            return
        lift = target_lift
        open_input()
        cmd = ['ros2','launch',str(launch),'start_can_driver:=true',
               'enable_output:=true','lift_enable_output:='+str(lift).lower()]
        proc = sp.Popen(['python3','-B','-c',supervisor,str(os.getpid()),*cmd],
                        start_new_session=True, pass_fds=(lock.fileno(),),
                        stdout=sp.DEVNULL, stdin=sp.DEVNULL)
    except (OSError,sp.CalledProcessError) as err:
        close_input()
        hint='启动失败，请检查终端'
        print(err,file=sys.stderr,flush=True)
        return
    select(m)
    last = changed = clock()


def update_input():
    global last, ready, observed, moving, disable_requested
    now = clock()
    if not lift and key and held!=key:
        release(reason='松开')
    for _ in range(8):
        rclpy.spin_once(node, timeout_sec=0)
    ct,c = reports.get('rc_chassis',(0,{}))
    lt,l = reports.get('rc_can1',(0,{}))
    now = clock()
    valid = (now-min(ct,lt)<1.6 and c.get('enable_output') is True and l.get('enable_output') is lift
             and not c.get('serial_error') and not c.get('publisher_conflict')
             and c.get('feedback')=='OK')
    if any(node.count_publishers(t)>1 for t in ('/rc_chassis/status','/rc_can1/status',source.p['feedback_topic'])):
        raise RuntimeError('发现重复控制节点，面板停止输出')
    now = clock()
    if mode!='驻车' and (now-last>LIMIT or now-last_ack>LIMIT):
        reason='刷新超时' if now-last>LIMIT else '通信超时'
        select('驻车',f'{reason} {round(1000*max(now-last,now-last_ack))} ms')
    last = now
    gear = c.get('command',{}).get('gear')
    if (lift and disable_requested is not None and not key and valid
            and lt > disable_requested and rx_time > disable_requested
            and 0 <= now-rx_time < .3 and rx_value == ch7['']
            and l.get('raw') == ch7[''] and l.get('direction') == 0
            and l.get('input_state') == 'READY' and not l.get('error')
            and l.get('motor_state') == 'DISABLED'):
        disable_requested = None
    ok = valid and gear == {'驻车':1,'升降':1,'横移':8,'行驶':6}[mode]
    if mode=='升降':
        ok = ok and 0 <= now-rx_time < .3
        if key:
            if rx_value == ch7[key] and rx_time >= began:
                observed = True
            elif rx_value != ch7[''] or observed or now-began > .3:
                select('驻车','方向反馈异常')
                ok = False
        else:
            ok = ok and rx_value == ch7[''] and disable_requested is None
        ok = ok and lift and 0<=now-parked_at<.3 and l.get('distance_mm')==distance and l.get('rpm')==rpm
        ok = ok and c.get('state')=='PARKED' and not l.get('error') and l.get('input_state') in (
            ('READY','DEBOUNCE','TRIGGERED','DIRECTION_HELD') if key else ('READY',))
        motor = l.get('motor_state')
        direction = l.get('direction')
        if key and ok:
            expected = 1 if key=='上升' else -1
            acknowledged = (lt > began and direction == expected and
                            l.get('raw') == ch7[key] and observed)
            if motor == 'HOLDING' and acknowledged:
                release(reason='到位')
                ok = False
            elif now-began >= 3:
                # End this stroke before send_input. Keep lift selected only
                # with valid parking, channel and matching motion feedback.
                if motor == 'MOVING' and acknowledged:
                    release(reason='3 秒限时')
                else:
                    select('驻车','运动反馈异常')
                ok = False
            elif motor == 'MOVING' and acknowledged:
                moving = True
            elif (moving or motor != 'DISABLED' or direction not in (0, expected)
                  or (lt > began + .6 and not acknowledged)):
                select('驻车','运动反馈异常')
                ok = False
        elif not key:
            ok = ok and motor=='DISABLED' and direction==0 and l.get('raw')==ch7['']
    else:
        ok = (ok and c.get('armed') and mode!='驻车'
              and 0 <= now-feedback_time < .3 and feedback_gear==gear)
    if key and not ok:
        select('驻车','反馈中断')
    ready = bool(ok and (lt if lift else min(ct,lt))>changed and not closing)
    if proc.poll() is not None:
        raise RuntimeError('ROS 启动进程退出')
    send_input()
    return now,c,l

def wait_reason(now,c,l):
    if c.get('feedback')!='OK':
        return '等待底盘反馈 · '+str(c.get('feedback',''))
    if c.get('enable_output') is not True or l.get('enable_output') is not lift:
        return '控制输出未就绪，请检查启动模式'
    target={'升降':1,'横移':8,'行驶':6}[mode]
    if c.get('command',{}).get('gear')!=target:
        return '等待换挡 · 当前 {} / 目标 {}'.format(c.get('command',{}).get('gear','?'),target)
    if not lift:
        if not (0 <= now-feedback_time < .3 and feedback_gear==target):
            return '等待实际挡位反馈与指令一致'
        if not c.get('armed'):
            return '底盘未就绪 · '+str(c.get('state',''))
    elif not 0 <= now-rx_time < .3:
        return '等待 CH7 反馈'
    elif rx_value!=ch7[''] or l.get('raw')!=ch7[''] or l.get('direction')!=0:
        return '等待 CH7 回中'
    elif c.get('state')!='PARKED' or now-parked_at>=.3:
        return '等待底盘静止和驻车反馈'
    elif l.get('input_state')!='READY':
        return '升降输入未就绪 · '+str(l.get('input_state',''))
    elif l.get('motor_state')!='DISABLED':
        return '等待电机失能反馈 · '+str(l.get('motor_state',''))
    return '等待模式切换后的新反馈'


def tick():
    now,c,l = update_input()
    action = key or ('就绪' if ready else '请选择模式' if mode=='驻车' else '等待状态更新')
    if key and mode=='行驶':
        action={'向左':'左转','向右':'右转'}.get(key,key)
    if key and mode=='横移':
        action={'向左':'左移','向右':'右移'}.get(key,key)
    if c.get('state')=='PARKED' and not (0 <= now-parked_at < .3):
        c = dict(c, state='PARK_PENDING')
    chassis = {'PARKED':'底盘已驻车','ACTIVE':'底盘运行','READY':'底盘就绪',
               'WAIT_FEEDBACK':'等待底盘反馈','WAIT_NEUTRAL':'等待回中',
               'MODE_CHANGE':'正在换挡','PARK_PENDING':'等待驻车'}.get(c.get('state'),c.get('state','等待底盘反馈'))
    motor = {'DISABLED':'已失能','MOVING':'定位中','HOLDING':'保持位置',
             'CONNECTING':'连接中','FAULT':'故障'}.get(l.get('motor_state'),l.get('motor_state','等待反馈'))
    detail = chassis + '   ·   ' + ('升降电机'+motor if lift else '当前模式  '+mode)
    fault = bool(c.get('serial_error') or c.get('publisher_conflict') or
                 c.get('feedback') not in (None,'OK','WAIT_FEEDBACK') or (lift and l.get('error')))
    if c.get('serial_error'):
        detail = '串口故障，已禁止操作'
    elif c.get('publisher_conflict'):
        detail = '控制来源冲突，请检查其他控制节点'
    elif lift and l.get('error'):
        detail = '升降故障：' + str(l['error'])[:42]
    elif lift and disable_requested is not None:
        detail = '正在回中 · 等待失能反馈' if now-disable_requested < 2 else '失能未确认 · 禁止升降'
    elif lift and l and (l.get('distance_mm') != distance or l.get('rpm') != rpm):
        fault = True
        detail = '升降参数与配置不一致，已禁止操作'
    elif lift and mode=='升降' and now-parked_at >= .3:
        detail = '等待底盘静止和驻车反馈 · ' + str(c.get('feedback',''))
    elif lift and ready and not key:
        detail = '升降已就绪 · 可直接单击上升或下降'
    extra = '持续行驶 · 松开回中' if key else note
    if lift:
        actual = rx_value if now-rx_time < .3 else '无反馈'
        phase = ('定位中' if moving else '等待定位') if key else '回中'
        extra = f'{phase} · CH7 发送 {ch7[key]} · 接收 {actual}' if key or not note else note
    if lift and disable_requested is not None and now-disable_requested >= 2:
        fault = True
    online = all(n in reports and 0 <= now-reports[n][0] < 1.6 for n in ('rc_chassis','rc_can1'))
    base = {'PARKED':'已驻车','READY':'就绪','ACTIVE':'控制中','MODE_CHANGE':'换挡中',
            'PARK_PENDING':'驻车中','WAIT_NEUTRAL':'待回中'}.get(c.get('state'),'待确认')
    if c.get('feedback')!='OK':
        base='待确认'
    if not online and not fault:
        detail,extra='等待控制节点反馈',''
    elif not fault and disable_requested is None and not key:
        if mode=='驻车' and park_reason:
            action='已请求驻车'
            detail=park_reason+' · '+chassis
            extra='请重新选择模式' if park_reason!='手动停止' else ''
        elif mode!='驻车' and not ready:
            detail=wait_reason(now,c,l)
        elif mode=='驻车' and c.get('feedback')!='OK':
            detail='等待底盘反馈'
    if switch_at is not None:
        if now-last_ack>LIMIT:
            cancel_switch('通信超时，切换已取消')
        elif now-switch_at > 8:
            cancel_switch('未确认驻车或失能，切换已取消')
        elif confirmed_stop(now,c,l):
            begin_drain()
            return
        else:
            publish('switching','正在确认驻车、静止与升降失能' if lift else '正在确认驻车和底盘静止')
            return
    if switch_error and mode=='驻车':
        action,extra,fault = '切换已取消',switch_error,True
    publish('state',mode,key,ready,'请检查设备' if fault else action,detail,extra,fault,
            online,base,motor if lift else None,disable_requested is not None)

def confirmed_stop(now,c,l):
    # A command for gear 1 alone is not a parking acknowledgement.
    if not (switch_at is not None and mode=='驻车' and not key and not closing
            and 0 <= now-last_ack < LIMIT and 0 <= now-parked_at < .3 and parked_at>switch_at
            and rx_time>switch_at and 0 <= now-rx_time < .3 and rx_value==ch7['']
            and all(n in reports and reports[n][0]>switch_at and 0 <= now-reports[n][0]<1.6
                    for n in ('rc_chassis','rc_can1'))
            and c.get('enable_output') is True and c.get('feedback')=='OK'
            and not c.get('publisher_conflict') and not c.get('serial_error')
            and c.get('state')=='PARKED' and c.get('command',{}).get('gear')==1
            and l.get('enable_output') is lift and l.get('direction')==0
            and l.get('raw')==ch7[''] and l.get('input_state')=='READY' and not l.get('error')):
        return False
    return l.get('motor_state') == ('DISABLED' if lift else 'PREVIEW') and disable_requested is None

def cancel_switch(reason):
    global switch_at, switch_error, generation
    if switch_at is not None:
        switch_at = None
        switch_error = reason
        generation += 1

def begin_drain():
    global draining, switch_at, generation
    draining, switch_at = clock(), None
    generation += 1
    proc.send_signal(signal.SIGINT)
    publish('switching','已收到驻车反馈，正在退出原驱动')

def drain():
    global draining, proc, generation, hint, rx_time, rx_value, feedback_time, feedback_gear
    global parked_at, disable_requested, note, park_reason, switch_error, moving, observed, lift
    if proc.poll() is None:
        publish('switching','正在退出原驱动，请稍候' if clock()-draining<10 else '驱动尚未退出，已禁止切换')
        return
    close_input()
    reports.clear()
    rx_time = parked_at = feedback_time = 0.
    rx_value = feedback_gear = disable_requested = None
    note = park_reason = switch_error = ''
    moving = observed = False
    hint = '已退出升降，请选择行驶或横移' if lift else '已退出底盘，请点击启用升降'
    lift = False
    proc = draining = None
    generation += 1
    publish('idle',distance,rpm,hint)


# SSH carries newline-delimited JSON. The timestamp originates here, so the
# watchdog never relies on synchronized clocks between Ubuntu and Jetson.
LIMIT=.180
generation=0
last_ack=0.
held=''
hint='请选择模式'
sent={}
seq=0
def publish(kind,*args):
    global seq
    seq+=1
    packet=b"@panel "+json.dumps([seq,generation,kind,*args],ensure_ascii=False,separators=(',',':')).encode()+b'\n'
    if os.write(1,packet)!=len(packet):
        raise ConnectionError('SSH 写入中断')
    sent[seq]=clock()
    sent.pop(seq-32,None)

def handle(event):
    global last_ack,held,closing,generation,switch_at,switch_error
    number,epoch,op,value,down=event
    stamp=sent.get(number,0.)
    if draining is not None:
        if op=='close':
            closing=closing or clock()
        return
    if op in ('park','close','focus'):
        held=''
        cancel_switch('已停止切换，请重新操作')
        select('驻车',{'park':'手动停止','close':'关闭窗口','focus':'失焦'}[op])
        if proc is not None:
            send_input()
        if op=='close':
            closing=closing or clock()
        return
    if op=='disable' and lift:
        cancel_switch('已请求升降失能')
        disable_lift()
        return
    if op=='release' and not lift:
        held=''
        release()
        return
    if closing or epoch!=generation or not stamp or not 0<=clock()-stamp<LIMIT:
        return
    if mode!='驻车' and clock()-last_ack>LIMIT:
        select('驻车','通信超时')
        send_input()
        return
    last_ack=max(last_ack,stamp)
    if switch_at is not None:
        return
    if op=='switch' and proc is not None and not key and disable_requested is None:
        select('驻车','切换控制')
        send_input()
        switch_error = ''
        switch_at = clock()
    elif op=='mode' and value in ('升降','行驶','横移'):
        activate(value)
    elif op=='press' and value in (('上升','下降') if lift else ('前进','后退','向左','向右')):
        if ready and not key and (lift or down==value):
            held=down
            press(value)
    elif op=='ack' and not lift and key and down!=key:
        held=''
        release(reason='松开')

def serve():
    buf=b''
    deadline=clock()
    while True:
        if readable([0],[],[],max(0,deadline-clock()))[0]:
            chunk=os.read(0,8192)
            if not chunk:
                if proc is not None and draining is None:
                    select('驻车','连接关闭')
                    send_input()
                    until=clock()+1.5
                    while clock()<until and proc.poll() is None:
                        time.sleep(.02)
                        send_input()
                return
            buf+=chunk
            if len(buf)>32768:
                raise ValueError('输入过长')
            while b'\n' in buf:
                line,buf=buf.split(b'\n',1)
                handle(json.loads(line))
        if closing and (proc is None or clock()-closing>1.5):
            return
        if clock()>=deadline:
            deadline=clock()+.020
            if draining is not None:
                drain()
            elif proc is None:
                publish('idle',distance,rpm,hint)
            else:
                tick()

try:
    os.set_blocking(1,False)
    serve()
finally:
    if proc is not None and draining is None and proc.poll() is None:
        try:
            mode,key='驻车',''
            send_input()
        except OSError:
            pass

    if proc is not None:
        if draining is None and proc.poll() is None:
            proc.send_signal(signal.SIGINT)
        proc.wait(timeout=30)
    close_input()
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()
    tmp.cleanup()
