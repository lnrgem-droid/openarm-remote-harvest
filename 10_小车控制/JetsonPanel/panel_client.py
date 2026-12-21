"""One notebook window and one ordered SSH stream for both controls."""
import base64
import gzip
import json
import os
from pathlib import Path
import subprocess as sp
import sys
import tempfile
import time
import tkinter as tk
from panel_view import PanelView, LIFT_KEYS, DRIVE_KEYS

LIMIT = .180


class Client:
    def __init__(self, root, ssh, authorize):
        self.root, self.ssh = root, ssh
        self.authorize = authorize
        self.frame = (0, 0)
        self.view = None
        self.buf = b''
        self.held = ''
        self.last = time.monotonic()
        self.closing = self.stale = False
        self.allowed = ()
        self.auth = None
        self.auth_text = ''
        self.side = None
        self.switching = False
        self.last_state = None
        self.pointer_check = 0.
        self.wait_epoch = None
        self.wait_deadline = 0.
        os.set_blocking(ssh.stdout.fileno(),False)
        os.set_blocking(ssh.stdin.fileno(),False)
        root.protocol('WM_DELETE_WINDOW',self.close)
        root.bind('<FocusOut>',self.focus,add='+')
        root.bind('<Unmap>',self.focus,add='+')

    def send(self, op, value=''):
        if self.closing:
            return
        data=json.dumps([*self.frame,op,value,self.held]).encode()+b'\n'
        if os.write(self.ssh.stdin.fileno(),data)!=len(data):
            raise ConnectionError('控制连接中断')

    def lock(self):
        self.allowed=()
        self.last_state=None
        if self.view:
            self.view.lock()

    def stop(self, op='park'):
        self.held=''
        self.lock()
        self.send(op)
        if op not in ('disable','close') and self.side:
            self.wait_epoch=self.frame[1]
            self.wait_deadline=time.monotonic()+.55

    def close(self):
        try:
            self.stop('close')
        finally:
            self.closing=True
            self.root.quit()

    def focus(self,event):
        if event.widget==self.root and (self.side or self.wait_epoch is not None):
            self.stop('focus')

    def live(self):
        return (not self.stale and not self.switching and self.wait_epoch is None
                and not self.held and not self.auth and not self.closing
                and time.monotonic()-self.last < LIMIT)

    def mode(self,value):
        target='lift' if value=='升降' else 'drive'
        if not self.live() or self.side not in (None,target):
            return
        self.auth_text=''
        self.lock()
        self.wait_epoch=self.frame[1]
        self.wait_deadline=time.monotonic()+.55
        self.send('mode',value)

    def switch(self):
        if self.side and self.live():
            self.lock()
            self.wait_epoch=self.frame[1]
            self.wait_deadline=time.monotonic()+.55
            self.send('switch')

    def press(self,key):
        if self.live() and key in self.allowed:
            if key in DRIVE_KEYS:
                self.held=key
                self.pointer_check=0.
            else:
                self.lock()
            self.send('press',key)
        return 'break'

    def release(self):
        if self.held:
            self.held=''
            self.lock()
            self.send('release')

    def display(self,packet):
        seq,epoch,kind,*args=packet
        if epoch!=self.frame[1]:
            self.held=''
            self.wait_epoch=None
            if self.view:
                self.view.cancel()
        self.frame=seq,epoch
        if kind=='busy':
            raise ConnectionError('Jetson 已有控制面板运行，请先关闭原窗口')
        if kind=='idle':
            self.side=None
            self.switching=False
            self.wait_epoch=None
            self.allowed=()
            distance,rpm,hint=args
            if self.view is None:
                self.view=PanelView(self.root,self,distance,rpm)
                self.root.deiconify()
            if hint=='请选择模式':
                hint='选择行驶、横移或启用升降后，驱动将启动并请求解除驻车。'
            state=(kind,hint,self.auth_text,self.auth is not None)
            if state!=self.last_state:
                self.view.show(None,'','',(),'待启动',self.auth_text or hint,
                               blocked=self.auth is not None)
                self.last_state=state
            return
        if not self.view:
            raise ValueError('未收到初始化数据')
        if kind=='switching':
            self.wait_epoch=None
            self.switching=True
            self.allowed=()
            state=(kind,args)
            if state!=self.last_state:
                self.view.show(self.side,'','',(),'切换中',args[0],blocked=True,online=False)
                self.last_state=state
            return
        if kind!='state':
            raise ValueError('控制接口状态异常')
        self.switching=False
        mode,key,ready,action,detail,extra,fault,online,base,motor,changing=args
        self.side='lift' if motor is not None else 'drive'
        if self.wait_epoch==epoch:
            # A discarded, late request must not leave the controls locked
            # forever. Request parking, never retry an activation.
            if time.monotonic()>self.wait_deadline:
                self.stop()
            return
        state=(kind,epoch,*args)
        if state==self.last_state:
            return
        self.last_state=state
        allowed=()
        if online and ready and not fault and not changing:
            if mode=='升降' and self.side=='lift' and not key:
                allowed=LIFT_KEYS
            elif mode in ('行驶','横移') and self.side=='drive':
                allowed=DRIVE_KEYS
        self.allowed=allowed
        self.view.show(self.side,mode,key,allowed,action,detail,extra,fault,
                       base,motor or '未启用',blocked=changing,online=online)

    def poll(self):
        now=time.monotonic()
        if self.held and now>=self.pointer_check:
            self.pointer_check=now+.05
            button=self.view.buttons[self.held]
            if self.root.winfo_containing(*button.winfo_pointerxy())!=button:
                self.release()
        try:
            data=os.read(self.ssh.stdout.fileno(),65536)
        except BlockingIOError:
            data=None
        if data==b'':
            raise ConnectionError('SSH 已断开，请检查终端')
        if data:
            lines=(self.buf+data).split(b'\n')
            self.buf=lines.pop()
            if len(self.buf)>65536:
                raise ConnectionError('控制接口数据异常')
            latest=None
            for line in lines:
                if not line.startswith(b'@panel '):
                    print(line.decode(errors='replace'),file=sys.stderr)
                    continue
                packet=json.loads(line[7:])
                if packet[2]=='authorize':
                    if self.auth is None and not self.side:
                        self.auth=self.authorize()
                        self.auth_text='请在终端完成停止原服务的授权'
                else:
                    latest=packet
            if latest:
                self.last=now
                self.stale=False
                self.display(latest)
                self.send('ack')
        if self.auth is not None and self.auth.poll() is not None:
            self.auth_text='原服务已停止，请重新选择模式' if self.auth.returncode==0 else '授权失败，请检查终端'
            self.auth=None
        if self.view and now-self.last>LIMIT and not self.stale:
            self.stale=True
            self.stop()
            self.view.show(self.side,'','',(),'通信超时','驻车未确认，请检查连接',
                           fault=True,blocked=True,online=False,stale=True)
        self.root.after(5,self.poll)


def main():
    host,*opts = sys.argv[1:]
    root = tk.Tk()
    root.withdraw()
    data = Path('panel_ui.py').read_bytes()
    payload = base64.b64encode(gzip.compress(data)).decode()
    remote = ('cd ~/rc_panel && export PYTHONDONTWRITEBYTECODE=1 ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=88 && '
              'source /opt/ros/humble/setup.bash && source ~/nav_ws/install/setup.bash && '
              "exec python3 -B -c 'import gzip,base64,sys; exec(compile(gzip.decompress(base64.b64decode(sys.argv.pop())), \"panel_ui.py\", \"exec\"))' "
              + payload)
    with tempfile.TemporaryDirectory() as tmp:
        common = ['ssh',*opts,'-S',tmp+'/socket']
        def authorize():
            print('请在终端完成原遥控服务停止授权',flush=True)
            return sp.Popen([*common,'-tt',host,'sudo systemctl stop rc-chassis-control'])
        ssh = sp.Popen([*common,'-M','-T',host,remote],stdin=sp.PIPE,stdout=sp.PIPE)
        try:
            client = Client(root,ssh,authorize)
            errors = []
            def failed(kind,error,tb):
                errors.append(error)
                root.quit()
            root.report_callback_exception = failed
            root.after(1,client.poll)
            root.mainloop()
            if errors:
                raise SystemExit(str(errors[0]))
        finally:
            ssh.stdin.close()
            root.destroy()
            try:
                ssh.wait(timeout=5)
            except sp.TimeoutExpired:
                ssh.terminate()
                ssh.wait(timeout=3)


if __name__ == '__main__':
    main()

