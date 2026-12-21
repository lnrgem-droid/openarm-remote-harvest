"""One-shot Jetson bridge. No arbitrary joint target input or direct ROS writer."""
import hashlib
import json
from pathlib import Path
import secrets
import select
import socket
import sys
import time

EPISODE='e18edcae0f608ceaf0d966ef235069b286393a3873a803989c269b0ac7d2d9ed'
CONFIG=Path('/etc/openarm-act/site.json')
NS=1_000_000_000


def emit(**data):
    print(json.dumps(data,ensure_ascii=False,allow_nan=False),flush=True)


def receive(timeout):
    if timeout<=0 or not select.select([sys.stdin],[],[],timeout)[0]:
        raise ValueError('预览或按住确认超时')
    value=sys.stdin.readline(128).strip()
    if value in ('','stop'):
        raise ValueError('操作已取消')
    return value


def pulse(period):
    stamp=time.monotonic_ns()
    challenge=secrets.token_hex(16)
    emit(challenge=challenge)
    if receive(period)!=challenge:
        raise ValueError('确认失效')
    deadline=stamp+int(period*NS)
    if time.monotonic_ns()>=deadline:
        raise ValueError('确认延迟过大')
    return deadline


def run():
    if not CONFIG.is_file():
        raise ValueError('Jetson 缺少已验收的 /etc/openarm-act/site.json，回位锁定')
    config=hashlib.sha256(CONFIG.read_bytes()).hexdigest()
    def rpc(op,**kw):
        with socket.socket(socket.AF_UNIX,socket.SOCK_DGRAM) as s:
            s.bind('\0pose95-'+secrets.token_hex(12))
            s.settimeout(.12)
            s.connect('/tmp/openarm_remote_runtime.sock')
            s.send(json.dumps(dict(command='act_'+op,config=config,episode=EPISODE,**kw),allow_nan=False).encode())
            reply=json.loads(s.recv(8192))
        if 'error' in reply:
            raise ValueError(reply['error'])
        if reply.get('act_protocol')!=1:
            raise ValueError('跟随器协议不匹配')
        return reply

    status=rpc('status')
    if status.get('pose95_protocol')!=1:
        raise ValueError('Jetson 尚未安装第 95 条回位模块')
    if status['owner'] not in ('teleop','hold'):
        raise ValueError('控制权已被占用')
    preview=rpc('pose95_preview')
    period=min(.1,float(preview['heartbeat']))
    emit(ready=True,seconds=preview['seconds'],clearance=preview['clearance'])
    if receive(8)!='hold':
        raise ValueError('预览已失效')
    permit=pulse(period)
    lease=rpc('pose95_claim',nonce=preview['nonce'],permit_ns=permit)['lease']
    done=False
    try:
        seq=0
        while True:
            # One fresh operator response per step. The original deadline includes transport.
            permit=pulse(period)
            seq+=1
            state=rpc('pose95_tick',seq=seq,lease=lease,sent_ns=time.monotonic_ns(),permit_ns=permit)
            if state['done']:
                done=True
                break
    finally:
        if not done:
            rpc('stop',lease=lease)
    end=time.monotonic()+1.6
    while time.monotonic()<end:
        try:
            result=rpc('pose95_verify',lease=lease)
        except ValueError:
            time.sleep(.05)
        else:
            if result.get('verified'):
                emit(verified=True)
                return
    raise ValueError('未确认回位后双臂保持或起姿偏差，请查看反馈')


if __name__=='__main__':
    try:
        run()
    except Exception as exc:
        emit(error=str(exc)[:155] or '通信异常，请确认停稳')
