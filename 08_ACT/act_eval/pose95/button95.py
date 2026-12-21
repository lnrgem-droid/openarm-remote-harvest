"""Tk controller for a single-use, hold-to-run, fixed-target preview."""
import json
from pathlib import Path
import queue
import shlex
import subprocess
import threading
import time
import tkinter as tk

GREEN,RED,GREY='#006758','#ad3f17','#486477'


class Button95:
    def __init__(self,app,buttons):
        self.app=app
        self.win=app.win
        self.inbox=queue.Queue()
        self.process=None
        self.mode='idle'
        self.button=tk.Button(buttons,text='恢复到第 95 条起姿',font=('Noto Sans CJK SC',11,'bold'),
                              bg=GREEN,fg='white',padx=12,pady=4,width=18,takefocus=False)
        self.button.pack(side='left',padx=(0,10))
        self.note=tk.Label(self.win,text='先点击检查路径，再按住同一按钮回位。仅限空载，右夹爪也会运动。',
                           font=('Noto Sans CJK SC',11),anchor='w',justify='left',wraplength=795,
                           bg=self.win['bg'],fg=GREY)
        self.note.grid(row=7,sticky='ew',pady=(8,0))
        self.button.bind('<ButtonPress-1>',self.press)
        self.button.bind('<Leave>',self.release)
        self.button.bind('<ButtonRelease-1>',self.release)
        self.win.bind('<ButtonRelease-1>',self.release,add='+')
        self.win.bind('<Escape>',lambda e:self.cancel('已取消，请确认停稳'))
        self.win.bind('<FocusOut>',self.blur,add='+')
        self.win.bind('<Unmap>',self.blur,add='+')
        self.win.after(5,self.poll)

    def blur(self,e):
        if e.widget is self.win and self.mode!='idle':
            self.cancel('窗口离开前台，已取消，请确认停稳')

    def fresh(self):
        return self.app.last is not None and time.monotonic()-self.app.last<.8

    def press(self,event):
        if self.mode=='idle':
            if not self.fresh():
                self.note.configure(text='回位锁定，等待新鲜的 Jetson 反馈。',fg=RED)
            else:
                self.open()
        elif self.mode=='ready' and self.fresh():
            self.mode='moving'
            self.deadline=time.monotonic()+.5
            self.button.configure(text='回位中 · 松开停止',bg=RED)
            self.note.configure(text='正在请求回位。持续按住，松开、移出按钮或按 Esc 请求停止。',fg=RED)
            self.write('hold')
        return 'break'

    def open(self):
        source=Path(__file__).with_name('bridge95.py').read_text()
        args=['ssh','-T','-o','BatchMode=yes','-o','ConnectTimeout=4','openarm-jetson',
              'python3 -u -c '+shlex.quote(source)]
        try:
            p=subprocess.Popen(args,stdin=subprocess.PIPE,stdout=subprocess.PIPE,text=True,bufsize=1)
        except OSError as exc:
            self.note.configure(text=str(exc),fg=RED)
            return
        self.process=p
        self.mode='checking'
        self.deadline=time.monotonic()+7
        self.button.configure(text='检查中…',bg=GREY)
        self.app.export.configure(state='disabled')
        self.note.configure(text='检查现场验收、控制权、停稳和回位路径。此步不运动。',fg=GREY)
        threading.Thread(target=self.listen,args=(p,),daemon=True).start()

    def listen(self,p):
        try:
            for line in p.stdout:
                self.inbox.put((p,json.loads(line)))
        except (ValueError,OSError):
            pass
        finally:
            self.inbox.put((p,{'error':'回位通道断开，请确认机械臂停稳'}))
            try:p.wait(timeout=.5)
            except subprocess.TimeoutExpired:
                p.kill()
                p.wait()
            p.stdout.close()

    def write(self,value):
        try:
            self.process.stdin.write(value+'\n')
            self.process.stdin.flush()
        except (OSError,ValueError):
            self.cancel('回位连接中断，请确认停稳')

    def release(self,event):
        if self.mode=='moving':
            self.cancel('已撤销回位请求，请核对停稳状态。未自动恢复遥操。')

    def cancel(self,reason,success=False):
        p,self.process=self.process,None
        self.mode='idle'
        if p:
            try:
                p.stdin.write('stop\n')
                p.stdin.close()
            except (OSError,ValueError):
                pass
        self.button.configure(text='恢复到第 95 条起姿',bg=GREEN)
        if self.app.snapshot:self.app.export.configure(state='normal')
        self.note.configure(text=reason,fg=GREEN if success else RED)

    def poll(self):
        if self.process and not self.fresh():
            self.cancel('反馈中断，已撤销回位，请确认停稳')
        if self.process and time.monotonic()>=self.deadline:
            self.cancel('回位通信超时，请确认停稳' if self.mode=='moving' else '检查或预览超时，请重新点击')
        while not self.inbox.empty():
            p,msg=self.inbox.get()
            if p is not self.process:continue
            if 'error' in msg:
                self.cancel(msg['error'])
            elif msg.get('ready') and self.mode=='checking':
                self.mode='ready'
                self.deadline=time.monotonic()+7.8
                self.button.configure(text='按住回到第 95 条',bg=GREEN)
                self.note.configure(text=f"右臂及夹爪空载回位约 {msg['seconds']:.1f} 秒，路径最小净空 {1000*msg['clearance']:.1f} mm。确认工位无人后按住，松开停止。",fg=GREEN)
            elif 'challenge' in msg and self.mode=='moving':
                self.deadline=time.monotonic()+2.0
                self.write(msg['challenge'])
            elif msg.get('verified') and self.mode=='moving':
                self.cancel('已核对第 95 条起姿及停稳。双臂保持，未自动交还遥操。',True)
            else:self.cancel('回位消息失效，请确认停稳')
        self.win.after(5,self.poll)
