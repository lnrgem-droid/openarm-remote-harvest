"""Compare the right arm to episode 95 and request a guarded return."""
import json
import math
from pathlib import Path
import queue
import subprocess
import sys
import threading
import time
import tkinter as tk
from button95 import Button95
from tkinter import filedialog, messagebox

ROOT = Path(__file__).resolve().parent
INK, MUTE, TEAL, RED = '#132d40', '#486477', '#006758', '#ad3f17'
BG = '#edf2f6'
TEST = '--check' in sys.argv

def comparison(q, target, median, limits):
    now = [*q[:7], q[7]/.044]
    old = [*target[:7], target[7]/-1.0472]
    if not all(math.isfinite(x) for x in now+old+median):
        raise ValueError('无效关节反馈')
    result = []
    for i,(x,y) in enumerate(zip(now,old)):
        if i==7:
            fmt = lambda v:f'{v:.1%}'
            result.append((fmt(x),fmt(y),f'{(x-y)*100:+.1f} 个百分点',limits[0]<=x<=limits[1]))
        else:
            fmt = lambda v:f'{math.degrees(v):.3f}°'
            result.append((fmt(x),fmt(y),f'{math.degrees(x-y):+.3f}°',abs(x-median[i])<=.05))
    return result

class Window:
    def __init__(self,win):
        self.win=win
        self.events=queue.Queue()
        self.proc=None
        self.snapshot=None
        self.both=None
        self.last=None
        self.success=False
        win.title('OpenArm  ·  第 95 条右臂起姿核对与回位')
        win.configure(bg=BG,padx=24,pady=18)
        win.columnconfigure(0,weight=1)
        def label(parent,text,size=12,color=INK,bold=False,**kw):
            return tk.Label(parent,text=text,font=('Noto Sans CJK SC',size,'bold' if bold else 'normal'),
                            fg=color,bg=parent['bg'],**kw)
        label(win,'右臂起姿核对    /    示教 0095',19,INK,True).grid(row=0,sticky='w')
        label(win,'打开时只读    ·    回位仅限右从臂及夹爪    ·    不改写遥操保存位',12,TEAL,True).grid(row=1,sticky='w',pady=(3,10))
        self.status=label(win,'连接 Jetson…',11,MUTE,anchor='w',wraplength=790)
        self.status.grid(row=2,sticky='ew',pady=(0,8))
        table=tk.Frame(win,bg='white')
        table.grid(row=3,sticky='ew')
        self.cells=[]
        for j,text in enumerate(['通道','当前实测','第 95 条保存实测','当前 − 第 95 条','第 95 条回位复核']):
            table.columnconfigure(j,weight=1)
            label(table,text,11,MUTE,True,padx=12,pady=8).grid(row=0,column=j,sticky='ew')
        for j in range(8):
            row=[]
            for i in range(5):
                cell=label(table,('J'+str(j+1) if j<7 else '夹爪') if i==0 else '—',12,INK,i in (0,2),pady=4)
                cell.configure(bg='#f6f9fb' if j%2==0 else 'white')
                cell.grid(row=j+1,column=i,sticky='ew')
                row.append(cell)
            self.cells.append(row)
        self.note=label(win,'等待实时反馈',12,INK,True)
        self.note.grid(row=4,sticky='w',pady=(12,3))
        label(win,'末列仅用于第 95 条回位复核。ACT 空载起点还须满足右七轴训练中位数 ±0.05 rad 和右爪示教开度。',10,MUTE).grid(row=5,sticky='w')
        buttons=tk.Frame(win,bg=BG)
        buttons.grid(row=6,sticky='ew',pady=(16,0))
        self.return95=Button95(self,buttons)
        self.export=tk.Button(buttons,text='保存第 95 条离线副本…',command=self.save,state='disabled',bg=TEAL,fg='white',padx=13,pady=5)
        self.export.pack(side='left')
        self.inspect=tk.Button(buttons,text='只读路径检查',command=self.check_path,padx=10,pady=5)
        self.inspect.pack(side='left',padx=(10,0))
        self.retry=tk.Button(buttons,text='重新连接',command=self.connect,padx=13,pady=5)
        self.retry.pack(side='left',padx=10)
        tk.Button(buttons,text='关闭',command=self.close,padx=16,pady=5).pack(side='right')
        win.protocol('WM_DELETE_WINDOW',self.close)
        if TEST:
            win.withdraw()
            win.after(12000,self.close)
        self.connect()
        win.after(80,self.refresh)

    def check_path(self):
        if self.return95.mode != 'idle':
            return
        try:
            from preflight import describe
            if self.last is not None and (not self.return95.fresh() or self.both is None):
                raise ValueError('未收到同一帧的双臂新鲜反馈，本次检查已取消。')
            text = describe(self.both if self.last is not None else None)
        except Exception as exc:
            messagebox.showerror('路径未核实',str(exc),parent=self.win)
            return
        messagebox.showinfo('第 95 条 · 只读路径检查',text,parent=self.win)

    def connect(self):
        self.retry.configure(state='disabled')
        self.clear('正在读取 Jetson 关节反馈…')
        with (ROOT/'reader.py').open() as source:
            self.proc=subprocess.Popen(['ssh','-T','-o','BatchMode=yes','-o','ConnectTimeout=4',
                '-o','ServerAliveInterval=3','-o','ServerAliveCountMax=2','openarm-jetson','python3 -u -'],
                stdin=source,stdout=subprocess.PIPE,text=True)
        threading.Thread(target=self.listen,args=(self.proc,),daemon=True).start()

    def listen(self,proc):
        try:
            for line in proc.stdout:
                self.events.put((time.monotonic(),json.loads(line)))
        finally:
            if proc.poll() is None: proc.terminate()
            proc.wait()
            self.events.put((0,{'ended':True}))

    def clear(self,reason):
        if self.return95.process:self.return95.cancel('反馈失效，回位已撤销，请确认停稳')
        self.last=None
        self.both=None
        self.status.configure(text=reason,fg=RED)
        self.note.configure(text='实时数据不可用',fg=MUTE)
        for row in self.cells:
            for k in (1,3,4):row[k].configure(text='—',fg=MUTE)

    def refresh(self):
        while not self.events.empty():
            stamp,msg=self.events.get()
            if 'ended' in msg:
                if self.last or self.status['text'].startswith('正在'): self.clear('连接已断开，请重新连接')
                self.retry.configure(state='normal')
            elif 'error' in msg:self.clear(msg['error'])
            elif 'snapshot' in msg:
                self.snapshot=msg
                self.export.configure(state='normal')
            elif self.snapshot and time.monotonic()-stamp<1:
                self.last=stamp
                self.both=msg["left"]+msg["q"] if msg.get("left") else None
                ref=self.snapshot
                result=comparison(msg['q'],ref['snapshot']['actual'],ref['median'],ref['grip'])
                failed=[]
                for row,(current,old,diff,ok) in zip(self.cells,result):
                    for k,value in enumerate([current,old,diff],1):row[k].configure(text=value,fg=INK)
                    row[4].configure(text='范围内' if ok else '超出范围',fg=TEAL if ok else RED)
                    if not ok:failed.append(row[0]['text'])
                self.status.configure(text=f"遥操双侧保存文件匹配{msg['source']}    ·    反馈采样年龄 {msg['age']} ms",fg=MUTE)
                self.note.configure(text='超出第 95 条回位复核范围    '+'、'.join(failed) if failed else '本帧角度与开度在第 95 条回位复核范围内',fg=RED if failed else TEAL)
                if TEST:
                    print(self.status['text'],self.note['text'])
                    self.success=True
                    self.close()
                    return
        if self.last and time.monotonic()-self.last>1:self.clear('反馈已过期')
        self.win.after(80,self.refresh)

    def save(self):
        file=filedialog.asksaveasfilename(initialfile='右臂0095-离线核对.json',defaultextension='.json',filetypes=[('JSON','*.json')])
        if not file:return
        try:
            with open(file,'x',encoding='utf-8') as f:
                json.dump({'用途':'历史记录核对，不是运行配置','episode':'right_pull_episode_0095',**self.snapshot},f,ensure_ascii=False,indent=2)
        except OSError as exc:messagebox.showerror('未保存，请选用新文件名',str(exc))
        else:messagebox.showinfo('已保存离线副本','未改变遥操系统或机械臂位置。')

    def close(self):
        if self.return95.process:self.return95.cancel("关闭窗口")
        if self.proc and self.proc.poll() is None:
            self.proc.terminate()
            try:self.proc.wait(timeout=1)
            except subprocess.TimeoutExpired:
                self.proc.kill()
                self.proc.wait()
        self.win.destroy()

if __name__=='__main__':
    root=tk.Tk()
    app=Window(root)
    root.mainloop()
    if TEST and not app.success:sys.exit(1)
