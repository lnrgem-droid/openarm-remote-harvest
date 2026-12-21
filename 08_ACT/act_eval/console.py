#!/usr/bin/env python3
"""A laptop console owns one ephemeral, fail-locked Jetson session."""
import datetime
import json
from pathlib import Path
import queue
import subprocess
import threading
import tkinter as tk
from tkinter import filedialog, messagebox, simpledialog, ttk
import webbrowser

from report import render
from site_config import empty_guard, RIGHT_PULL_REVISION

HERE=Path(__file__).resolve().parent
SSH=["ssh","-T","-o","BatchMode=yes","-o","StrictHostKeyChecking=yes","-o","ConnectTimeout=5",
     "-o","ServerAliveInterval=2","-o","ServerAliveCountMax=2","openarm-jetson"]
# Fail before starting a legacy worker which would construct a writer at login.
REMOTE='cd "$HOME/openarm-act-eval/current-app" && { grep -qx "READ_ONLY_SESSION_PROTOCOL = 1" worker.py || { echo "现场程序未匹配，只能本机离线回放" >&2; exit 78; }; } && exec taskset -c 3-7 nice -n 10 env PYTHONNOUSERSITE=1 HF_HUB_OFFLINE=1 OMP_NUM_THREADS=2 OPENBLAS_NUM_THREADS=1 "$HOME/miniconda3/envs/lerobot/bin/python" -u worker.py '
OP_LABEL={"policy":"连续策略试验","shadow_score":"影子评分","shadow":"全程影子记录","timing":"现场时序检查","check":"模型自检","select":"选择模型并自检","preview":"现场只看预测",
          "timing_boost":"GPU 加速时序检查","timing_sensors":"采集直读时序检查","replay":"单模型回放","stage":"空载单次点动预览","handback":"交还遥操","release":"复核停稳"}


class Console:
    def __init__(self,w,*,simple=False):
        self.simple = simple
        self.group_by_model = {}
        self.shadow_paths={}
        self.w=w
        self.mail=queue.Queue()
        self.proc=self.pending=self.target=self.last=self.active=None
        self.reconnecting=False
        self.must_release=self.held=self.importing=False
        self.events=[]
        self.models={}
        title = "ACT 实机测试" if simple else "ACT 模型验证"
        w.title("OpenArm · "+title)
        f=ttk.Frame(w,padding=16)
        f.pack(expand=True,fill="both")
        self.status=tk.StringVar(value="正在连接 Jetson")
        self.link=tk.StringVar(value="活动模型：无　模型输出锁定")
        self.reason=tk.StringVar()
        ttk.Label(f,text=title,font=("",18,"bold")).pack(anchor="w")
        ttk.Label(f,textvariable=self.link).pack(anchor="w",pady=5)
        row=ttk.Frame(f);row.pack(fill="x",pady=4)
        ttk.Label(row,text="候选模型").pack(side="left")
        self.combo=ttk.Combobox(row,state="readonly",width=37);self.combo.pack(side="left",padx=4)
        self.prepare_text="选择并自检"
        ttk.Button(row,text=self.prepare_text,command=lambda:self.request("select")).pack(side="left",padx=4)
        self.local_proc = None
        self.local_button = ttk.Button(row,text="本机测试（不运动）",command=self.local_replay)
        self.local_button.pack(side="left",padx=4)
        self.enable = ttk.Button(f,text="按住使能",state="disabled")
        if simple:
            tools_button = ttk.Menubutton(row,text="工具")
            menu = tk.Menu(tools_button,tearoff=False)
            for label, callback in (
                                    ("现场只看预测",lambda:self.request("preview")),
                                    ("导入模型",self.pick_file),("读取设备参数",self.site_setup),
                                    ("读取带棒参数",lambda:self.site_setup("loaded")),
                                    ("设置带棒试次组",self.set_series),
                                    ("现场时序检查",lambda:self.request("timing")),
                                    ("300 帧长测",lambda:self.request("timing",long=True)),
                                    ("开始影子记录",self.shadow),
                                    ("结束影子记录",lambda:self.send("shadow_stop") if self.pending=="shadow" else None),
                                    ("影子评分",self.score_shadow),
                                    ("查看报告",self.show),("重新连接",self.reconnect)):
                menu.add_command(label=label,command=callback)
            tools_button.configure(menu=menu)
            tools_button.pack(side="left")
            row=ttk.Frame(f);row.pack(fill="x",pady=4)
        else:
            ttk.Button(row,text="导入模型",command=self.pick_file).pack(side="left")
            ttk.Button(row,text="读取设备参数",command=self.site_setup).pack(side="left",padx=4)
            ttk.Button(row,text="读取带棒参数",command=lambda:self.site_setup("loaded")).pack(side="left")
            ttk.Button(row,text="采集直读时序检查",command=lambda:self.request("timing_sensors")).pack(side="left",padx=4)
            row=ttk.Frame(f);row.pack(fill="x",pady=4)
            for label,fn in [("现场只看预测",lambda:self.request("preview")),
                             ("现场时序检查",lambda:self.request("timing")),
                             ("300 帧长测",lambda:self.request("timing",long=True)),
                             ("GPU 加速时序检查",lambda:self.request("timing_boost")),
                             ("单模型回放",self.replay),("查看报告",self.show),("使用方法",self.manual),("重新连接",self.reconnect)]:
                ttk.Button(row,text=label,command=fn).pack(side="left",padx=2)
            row=ttk.Frame(f);row.pack(fill="x",pady=4)
            ttk.Button(row,text="开始影子记录",command=self.shadow).pack(side="left")
            ttk.Button(row,text="结束影子记录",command=lambda:self.send("shadow_stop") if self.pending=="shadow" else None).pack(side="left")
            ttk.Button(row,text="影子评分",command=self.score_shadow).pack(side="left")
            ttk.Button(row,text="空载单次点动预览",command=self.stage).pack(side="left")
            self.enable.pack(in_=row,side="left",padx=5)
        self.rest_button=ttk.Button(row,text="复核停稳",command=lambda:self.request("release"))
        if not simple:self.rest_button.pack(side="left")
        if simple:
            menu.add_command(label="交还遥操",command=lambda:self.request("handback"))
        else:
            ttk.Button(row,text="交还遥操",command=lambda:self.request("handback")).pack(side="left")
        row=ttk.Frame(f);row.pack(fill="x",pady=4)
        self.full_button=ttk.Button(row,text="空载完整策略",command=lambda:self.policy("empty",seconds=40))
        if not simple:self.full_button.pack(side="left")
        self.empty_button=ttk.Button(row,text="空载试跑" if simple else "空载连续策略",
                                     command=lambda:self.policy("empty"))
        self.empty_button.pack(side="left")
        self.loaded_button=ttk.Button(row,text="带棒右拉" if simple else "带棒右拉策略",
                                      command=lambda:self.policy("loaded"))
        if simple:
            menu.add_command(label="带棒右拉（独立阶段）",command=lambda:self.policy("loaded"))
        else:
            self.loaded_button.pack(side="left",padx=4)
        self.policy_enable=ttk.Button(row,text="按住运行，松手停止" if simple else "按住策略使能",state="disabled")
        self.policy_enable.pack(side="left")
        self.policy_enable.bind("<ButtonPress-1>",self.policy_press)
        self.policy_token=None
        self.path_view=ttk.Frame(f)
        self.canvas=tk.Canvas(self.path_view,width=700,height=180,background="white",highlightthickness=0)
        self.canvas.pack(side="top",fill="x")
        bar=ttk.Scrollbar(self.path_view,orient="horizontal",command=self.canvas.xview)
        bar.pack(fill="x")
        self.canvas.configure(xscrollcommand=bar.set)
        self.blocked=True
        if simple:
            menu.add_command(label="空载完整策略",command=lambda:self.policy("empty",seconds=40))
            self.tools_menu=menu
        self.combo.bind("<<ComboboxSelected>>",lambda event:self.refresh_trial_buttons())
        self.discard_stage=False
        self.enable.bind("<ButtonPress-1>",self.press)
        w.bind_all("<ButtonRelease-1>",self.release,add="+")
        w.bind("<FocusOut>",self.focus_out,add="+")
        w.bind("<Unmap>",lambda e:self.release() if e.widget==w else None,add="+")
        ttk.Label(f,textvariable=self.reason,wraplength=700).pack(anchor="w",pady=5)
        ttk.Label(f,textvariable=self.status).pack(anchor="w")
        self.log=tk.Text(f,height=11,width=89,state="disabled",wrap="word")
        self.log.pack(expand=True,fill="both",pady=4)
        w.protocol("WM_DELETE_WINDOW",self.close)
        self.connect()
        w.after(12,self.poll)

    def note(self,msg):
        self.log.configure(state="normal")
        self.log.insert("end",msg+"\n");self.log.see("end")
        self.log.configure(state="disabled")

    def local_replay(self):
        # A separate CPU process has no Jetson connection, token or command interface.
        if (self.local_proc is not None or self.held or self.must_release or self.importing
                or self.pending or self.target or self.policy_token):
            self.note("请等当前操作结束并松开使能，再做本机测试。")
            return
        try:
            proc = subprocess.Popen(
                ["/usr/bin/python3", "-I", "-B", "-u", str(HERE/"offline/local_act_test.py")],
                stdin=subprocess.DEVNULL,stdout=subprocess.PIPE,stderr=subprocess.STDOUT,
                text=True,encoding="utf-8",errors="replace")
        except OSError as exc:
            self.note("本机测试未启动，"+str(exc))
            return
        self.local_proc = proc
        self.local_button.configure(state="disabled",text="本机测试中…")
        self.refresh_trial_buttons()
        self.note("正在回放本机 right_pull_100000 的第 95 条录像。每 60 个可用帧抽取一帧，包含末帧。")
        def read_local():
            try:
                with proc.stdout as out:
                    for line in out:
                        self.mail.put((None,dict(type="local_line",text=line.rstrip())))
            finally:
                self.mail.put((None,dict(type="local_done",code=proc.wait())))
        threading.Thread(target=read_local,daemon=True).start()

    def refresh_trial_buttons(self):
        if hasattr(self,"full_button"):
            pull=empty_guard(self.models.get(self.combo.get()),"empty")
            self.empty_button.configure(text="申请 95 空载短测（1 秒）" if pull else "空载试跑")
            state="disabled" if pull else "normal"
            if self.simple:self.tools_menu.entryconfigure("空载完整策略",state=state)
            else:self.full_button.configure(state=state)
        if self.simple:
            ready=(self.local_proc is None and self.proc is not None and not self.blocked and self.active
                   and self.active==self.models.get(self.combo.get()) and not self.pending
                   and not self.importing and not self.held and not self.must_release)
            for button in (self.empty_button,self.loaded_button):
                button.configure(state="normal" if ready else "disabled")

    def connect(self):
        self.reset_ui()
        self.proc=p=subprocess.Popen(SSH+[REMOTE+"serve"],stdin=subprocess.PIPE,stdout=subprocess.PIPE,
                                     stderr=subprocess.PIPE,text=True,bufsize=1)
        def reader():
            for line in p.stdout:
                try:self.mail.put((p,json.loads(line)))
                except ValueError:self.mail.put((p,{"type":"error","reason":"Jetson 返回无效消息"}))
            code=p.wait()
            stderr_reader.join()
            self.mail.put((p,{"type":"disconnected","code":code}))
        def diagnostics():
            for line in p.stderr:
                self.mail.put((p,{"type":"diagnostic","text":line.strip()}))
        stderr_reader=threading.Thread(target=diagnostics,daemon=True)
        stderr_reader.start()
        threading.Thread(target=reader,daemon=True).start()

    def reset_ui(self):
        self.events=[]
        self.connection_error=""
        self.active=self.pending=self.target=self.policy_token=None
        self.policy_enable.configure(state="disabled")
        self.must_release=self.held=False
        self.enable.configure(state="disabled")
        self.path_view.pack_forget()
        self.models={}
        self.combo.configure(values=[]);self.combo.set("")
        self.link.set("活动模型：无　使能关闭")
        self.blocked=True
        self.reason.set("")
        self.status.set("正在连接 Jetson")
        self.refresh_trial_buttons()

    def reconnect(self):
        if self.reconnecting:return
        old=self.proc
        self.disconnect()
        if old is None:
            self.connect()
            return
        self.reconnecting=True
        self.status.set("正在等待旧会话退出，再连接 Jetson")
        def when_closed():
            if old.poll() is None:
                self.w.after(100,when_closed)
                return
            self.reconnecting=False
            self.connect()
        when_closed()

    def disconnect(self):
        if self.proc:
            self.release()
            try:self.proc.stdin.close()
            except OSError:pass
            self.proc=None
        self.reset_ui()

    def send(self,op,**fields):
        if not self.proc:
            self.note("Jetson 未连接");return False
        try:
            self.proc.stdin.write(json.dumps(dict(op=op,**fields))+"\n")
            self.proc.stdin.flush()
            return True
        except (ValueError,OSError):
            self.target=None;self.held=False
            self.enable.configure(state="disabled")
            self.note("连接已断开，重新连接后需重新选择模型。");return False

    def request(self,op,**fields):
        if self.local_proc is not None and op in ("policy","stage"):
            self.note("本机推理测试中，不可同时预览实机运动。")
            return
        if self.held or self.must_release:
            self.note("请先松开使能。");return
        if self.pending:
            if self.pending=="check" and op=="select":
                self.note(f"模型正在自检。自检完成后请再点「{self.prepare_text}」。")
            else:
                self.note(f"正在执行「{OP_LABEL[self.pending]}」，请等待完成后再试。")
            return
        if self.importing:
            self.note("模型正在导入，请等待完成后再试。");return
        if op in ("check","select","replay","timing","timing_boost","timing_sensors"):
            key=self.models.get(self.combo.get())
            if not key:self.note("请先导入或指定候选模型");return
            fields["id"]=key
        if op in ("preview","shadow") and (not self.active or self.models.get(self.combo.get())!=self.active):
            self.note(f"请先点「{self.prepare_text}」。")
            return
        if self.target:self.release()
        self.path_view.pack_forget()
        self.events=[]
        if self.send(op,**fields):
            self.pending=op
            self.pending_phase=fields.get("phase")
            self.refresh_trial_buttons()
            self.status.set("Jetson 正在执行「"+OP_LABEL[op]+"」")
            if op=="select":
                self.link.set("正在加载模型并自检　无运动许可")
                self.active=None

    def site_setup(self,stage="empty"):
        revision=self.models.get(self.combo.get())
        if not revision or self.pending or self.held or self.must_release or self.target or self.policy_token:
            self.note("请先选定候选版本，等当前操作结束并松开使能。")
            return
        try:
            args = ["x-terminal-emulator","-e","bash",str(HERE/"site_setup.sh"),revision]
            if self.simple:
                args.append("--simple")
            if stage=="loaded":args.append("--loaded")
            subprocess.Popen(args)
        except OSError as exc:
            self.note(f"无法打开配置向导终端：{exc}")

    def pick_file(self):
        if self.pending or self.importing or self.held:return
        path=filedialog.askopenfilename(title="导入单模型更新包",filetypes=[("模型 ZIP","*.zip")])
        if path:self.import_zip(Path(path))

    def import_zip(self,path):
        self.importing=True
        self.refresh_trial_buttons()
        self.status.set("正在上传到 Jetson 并校验 "+path.name)
        def upload():
            try:
                with path.open("rb") as src:
                    p=subprocess.run(SSH+[REMOTE+"import"],stdin=src,capture_output=True)
                if not p.stdout:
                    raise ValueError(p.stderr.decode(errors="replace")[-500:])
                msg=json.loads(p.stdout)
            except Exception as e:
                msg={"type":"import_error","reason":str(e)}
            if msg.get("type")!="imported":
                msg["type"]="import_error"
            self.mail.put((None,msg))
        threading.Thread(target=upload,daemon=True).start()

    def replay(self):
        path=simpledialog.askstring("单模型回放","Jetson 上已保存的右拉 episode 路径")
        if path:
            frame=simpledialog.askinteger("夹住帧（可选）","输入视频确认首次稳定夹住的原始帧号（从 0 开始）；点取消跳过标注。",minvalue=0)
            self.request("replay",episode=path,stride=1,grasp_frame=frame)

    def shadow(self):
        if not self.active:
            self.note(f"请先点「{self.prepare_text}」。")
            return
        if self.simple and self.active==RIGHT_PULL_REVISION:
            self.request("shadow",seconds=90)
            return
        seconds=simpledialog.askinteger("影子记录","最长记录秒数，完整遥操一次后可提前结束",initialvalue=90,minvalue=1,maxvalue=120)
        if seconds:self.request("shadow",seconds=seconds)

    def score_shadow(self):
        path=self.shadow_paths.get(self.active) or simpledialog.askstring("影子评分","Jetson 上本次影子记录的完整目录")
        if path:
            frame=simpledialog.askinteger("夹住帧（可选）","输入影子视频里首次稳定夹住的帧号，从 0 开始。取消可跳过。",minvalue=0)
            self.request("shadow_score",path=path,grasp_frame=frame)

    def stage(self):
        if self.pending or self.held or self.importing:return
        if not self.active or self.models.get(self.combo.get())!=self.active:
            self.note(f"请先点「{self.prepare_text}」，等候自检完成。")
            return
        if self.blocked or not messagebox.askokcancel("空载现场确认",
                "请两人核对：夹爪空载，菌棒和人员已退出工作区；一人操作，一人值守独立急停。"):
            return
        self.discard_stage=False
        self.request("stage",empty_confirmed=not self.blocked)

    def set_series(self):
        revision=self.models.get(self.combo.get())
        if not revision:return
        value=simpledialog.askstring("带棒试次组","输入实验组名。相同模型、工况和成功标准的试次可使用同一组名。",
                                     initialvalue=self.group_by_model.get(revision,""))
        if value and value.strip():
            self.group_by_model[revision]=value.strip()
            self.note("当前模型的带棒试次组："+value.strip())

    def policy(self,phase,seconds=None):
        if self.pending or self.held or self.importing:return
        if self.blocked:
            self.note(self.reason.get())
            return
        if not self.active or self.models.get(self.combo.get()) != self.active:
            self.note(f"请点「{self.prepare_text}」，等模型通过自检。")
            return
        loaded=phase=="loaded"
        guard=empty_guard(self.active,phase)
        title="带棒右拉策略" if loaded else ("空载完整策略" if seconds==40 else "空载连续策略")
        prompt="已完成连续空载验收并放置菌棒。" if loaded else "已移开菌棒并确认空载。"
        if seconds==40 and not loaded:prompt+="已完成短段试跑，本次申请完整时长（最多 40 秒）。"
        if guard:
            title="右拉空载限动 · 第 95 条起姿"
            seconds=1
            prompt=("右臂按第 95 条保存实测核对，不自动回位。已移开菌棒并确认空载。仅右臂七轴，最长 1 秒，左臂与双夹爪目标固定。"
                    "模型估算的右臂末端累计指令行程最多 3 mm，不含跟踪和制动误差。")
        else:
            prompt+="右臂和右夹爪将随模型预测更新。"
        if not messagebox.askokcancel(title,prompt+"请两人确认工位净空、急停值守及防坠。"):return
        fields={}
        if guard:
            fields["empty_guard"]=guard
        elif not loaded and (not self.simple or seconds is not None):
            maximum=seconds or 5
            seconds=simpledialog.askinteger(title,"本段试跑秒数，实际运行时长还受现场配置限制。",
                                            initialvalue=maximum if maximum<=5 else 5,minvalue=1,maxvalue=maximum)
            if seconds is None:return
        if loaded and self.simple:
            series=self.group_by_model.setdefault(self.active,"带棒-"+datetime.datetime.now().strftime("%Y%m%d-%H%M%S-%f"))
            self.note("本次带棒试次组："+series)
            fields = dict(series=series,
                          criterion="视频复核是否由模型独立夹住并拔出菌棒",
                          condition="单次现场观察，未登记菌棒编号")
        elif loaded:
            for key,prompt in (("series","实验组编号"),("criterion","本组预先确定的成功标准"),("condition","本次工况及菌棒编号")):
                value=simpledialog.askstring(title,prompt)
                if not value or not value.strip():return
                fields[key]=value.strip()
        self.discard_stage=False
        self.request("policy",phase=phase,confirmed=True,seconds=seconds or (40 if loaded else 5),**fields)

    def policy_press(self,event=None):
        if self.pending=="policy" and self.policy_token and not self.held:
            self.held=self.must_release=True
            self.send("policy_press",token=self.policy_token)
        return "break"

    def press(self,event=None):
        if self.target and not self.held and self.pending is None:
            self.must_release=self.held=True
            self.status.set("正在复核起点和双臂控制权，松手可撤销")
            self.send("press",token=self.target)
        return "break"

    def release(self,event=None):
        if self.policy_token or (self.pending=="policy" and self.held):
            self.policy_token=None
            self.held=self.must_release=False
            self.policy_enable.configure(state="disabled")
            self.send("policy_stop")
            return
        if self.held or self.target or self.must_release:
            self.must_release=self.held=False;self.target=None
            self.enable.configure(state="disabled")
            self.status.set("停止请求已发出，等待新鲜反馈")
            self.send("release")

    def focus_out(self,event):
        self.w.after_idle(self.check_focus)

    def main_window_focused(self):
        try:
            widget=self.w.focus_displayof()
            return widget is not None and widget.winfo_toplevel()==self.w and self.w.winfo_viewable()
        except (KeyError,tk.TclError):
            return False

    def check_focus(self):
        if not self.main_window_focused():
            if self.pending in ("stage","policy"):
                self.discard_stage=True
                if self.pending=="policy":self.send("policy_stop")
            self.release()

    def draw_path(self,path):
        self.path_view.pack(fill="x",before=self.log)
        canvas=self.canvas
        canvas.delete("all")
        poses=path["links_xyz_m"]
        left=path["left_xyz_m"]
        obstacles=path.get("obstacles",[])
        scale=320  # px/m in both panels and for every candidate
        groups=left+[v for pose in poses for v in pose]
        x=8
        for a,b,label in ((0,1,"俯视 X / Y"),(0,2,"侧视 X / Z")):
            xs=[v[a] for v in groups]
            ys=[v[b] for v in groups]
            for o in obstacles:
                xs.extend([o["xyz_m"][a]-o["radius_m"],o["xyz_m"][a]+o["radius_m"]])
                ys.extend([o["xyz_m"][b]-o["radius_m"],o["xyz_m"][b]+o["radius_m"]])
            height=max(145,(max(ys)-min(ys))*scale+36)
            x0=x+12-min(xs)*scale
            y0=height-12+min(ys)*scale
            canvas.create_text(x,3,text=label+"   100 mm",anchor="nw")
            canvas.create_line(x+120,13,x+120+.1*scale,13,width=2)
            for o in obstacles:
                cx=x0+o["xyz_m"][a]*scale
                cy=y0-o["xyz_m"][b]*scale
                r=o["radius_m"]*scale
                canvas.create_oval(cx-r,cy-r,cx+r,cy+r,outline="#9a5627",dash=(2,2))
            for pose,color in [(left,"#315789"),(poses[0],"#646464"),
                               *((p,"#b7c8ba") for p in poses[1:-1]),(poses[-1],"#007657")]:
                xy=[c for v in pose for c in (x0+v[a]*scale,y0-v[b]*scale)]
                canvas.create_line(*xy,fill=color,width=2)
            x+=max(280,(max(xs)-min(xs))*scale+35)
        bounds=canvas.bbox("all")
        canvas.configure(height=max(150,bounds[3]+4),scrollregion=(0,0,x,bounds[3]+4))
        delta="，".join(f"{k} {v:+.1f}" for k,v in zip("XYZ",path["delta_mm"]))
        self.note(f"{path['frame']}，末端位移 {delta} mm。蓝色为左臂，绿色为右臂目标。")
        if path.get("certified_residual_m") is not None:
            self.note(f"核定域扣除停距及误差后最小剩余 {1000*path['certified_residual_m']:.2f} mm，粗球下界 {1000*path['min_clearance_m']:.1f} mm")
        elif "min_clearance_m" in path:
            self.note(f"全路径最小净空 {1000*path['min_clearance_m']:.1f} mm，所需余量 {1000*path['required_margin_m']:.1f} mm")
        else:self.note("设计图只用于观察方向。现场障碍和停止余量尚未核实。")

    def manual(self):
        subprocess.Popen(["xdg-open",str(HERE/"README.md")])

    def show(self):
        if self.last:webbrowser.open(self.last.as_uri())
        else:self.note("本次会话还没有报告")

    def save(self):
        if not any(e["type"]=="start" for e in self.events):return
        directory=HERE/"results";directory.mkdir(exist_ok=True)
        name=datetime.datetime.now().strftime("%Y%m%d-%H%M%S-%f")+".html"
        self.last=directory/name
        render(self.events,self.last)
        self.note("报告已保存，点「查看报告」可打开。")

    def handle(self,e):
        kind=e["type"]
        if kind=="local_line":
            self.note(e["text"])
            return
        if kind=="local_done":
            self.local_proc=None
            self.local_button.configure(state="normal",text="本机测试（不运动）")
            if e["code"]:
                self.note("本机回放未完成，请查看上方错误。")
            self.refresh_trial_buttons()
            return
        if kind in ("imported","import_error"):
            self.importing=False
            if kind=="imported":
                self.note("已导入 "+e["name"]+"，清单 "+e["manifest"])
                self.send("list")
            else:self.note("导入失败："+e.get("reason","读取失败"))
            self.status.set("导入完成" if kind=="imported" else "导入失败")
            return
        if kind=="disconnected":
            reason=self.connection_error or f"SSH 退出码 {e['code']}"
            self.proc=None;self.reset_ui()
            self.status.set("连接已结束："+reason+"。仍可使用本机测试。");return
        if kind=="diagnostic":
            if e["text"]:
                self.note(e["text"])
                if e["text"].startswith(("ssh:","现场程序未匹配")):self.connection_error=e["text"]
            return
        if kind in ("connected","done") and "models" in e:
            self.models={f"{m['name']} · {m['id'][:12]}":m["id"] for m in e["models"]}
            self.combo.configure(values=list(self.models))
            if self.combo.get() not in self.models:
                self.combo.set(next((label for label,key in self.models.items() if key==RIGHT_PULL_REVISION),
                                    next(iter(self.models),"")))
        if kind=="connected":
            self.blocked=bool(e["blockers"]) or e.get("writer_checked") is not False
            self.reason.set("实机运动锁定："+"；".join(e["blockers"] or ["现场程序不匹配"]) if self.blocked else
                            "模型会话只读。申请实机运动时单独检查写端和现场记录。")
            self.status.set("选择模型并自检，或直接运行本机回放。")
            self.refresh_trial_buttons()
            return
        if kind=="recording":
            self.note("记录目录（Jetson） "+e["path"]+"，正在等待首个有效动作块。")
        expected={"target":"stage","policy_ready":"policy"}.get(kind)
        if expected and (self.pending!=expected or e.get("revision")!=self.active or not self.active):
            self.note("已忽略不属于当前运动请求的预览。")
            return
        if kind in ("policy_ready","target") and "start_offsets_deg" in e:
            offsets="  ".join(f"J{i} {v:+.2f}°" for i,v in enumerate(e["start_offsets_deg"],1))
            self.note(("右臂训练起姿核验（±0.05 rad）  " if e.get("empty_guard") else "训练中位数偏差（参考）  ")+offsets)
        if kind=="policy_ready":
            if (e.get("phase") not in ("empty","loaded")
                    or e.get("phase")!=getattr(self,"pending_phase",None)
                    or e.get("empty_guard")!=empty_guard(self.active,e.get("phase"))):
                self.send("policy_stop")
                self.note("请求阶段或限动版本不一致，未使能。")
                return
            if self.discard_stage or not self.main_window_focused():
                self.send("policy_stop")
                return
            self.policy_token=e["token"]
            self.draw_path(e["path"])
            if e.get("empty_guard"):
                self.note(f"右拉第 95 条起姿。首帧继承右侧原指令 {e['first_target']}（末维为夹爪）。"
                          f"预览时七轴剩余总量 {e['remaining_rad']*1000:.3f} mrad，接管时重新核算。"
                          f"限幅方向预览 {e['goal']}。")
            else:
                self.note(f"本段最长 {e['seconds']} 秒，首个右侧目标 {e['goal']}（末维为夹爪）。后续目标由模型更新。")
            self.status.set("核对路径方向和夹爪目标，再按住运行。松手即请求停止。" if self.simple else
                            "请核对策略阶段、首个方向和夹爪目标，然后按住「按住策略使能」")
            self.policy_enable.configure(state="normal")
            if e.get("empty_guard"):
                self.status.set("限动预览 · 仅右臂，最多 1 秒。双夹爪目标固定，松手请求停止。")
        if kind=="policy_challenge":
            if self.held and self.policy_token==e["token"]:
                token=self.policy_token
                self.w.after(8,lambda:self.policy_beat(token,e["challenge"]))
            return
        if kind=="policy_running":
            self.status.set("右臂限动中，双夹爪目标固定。松手请求停止。" if e.get("empty_guard")
                            else "连续策略正在接管右臂和夹爪。松手即请求停止")
        if kind=="shadow_ready":
            self.status.set("只读影子记录中，同步核对输入时序。可在工具中提前结束。")
        if kind=="path":self.draw_path(e["path"])
        if kind=="path_error":self.note("无法绘制路径："+e["reason"])
        if kind=="target":
            if self.discard_stage or not self.main_window_focused():
                self.send("release");return
            self.target=e["token"]
            self.draw_path(e["path"])
            self.note(f"确认目标 J1–J7 {e['goal']}，起始状态 {e['start']}，右夹爪锁定")
            token=self.target
            self.w.after(max(1,int(e.get("remaining_ms",0))),lambda:self.release() if self.target==token and not self.held else None)
            self.enable.configure(state="normal");return
        if kind=="check":
            self.note(f"{e['model']}：golden {'通过' if e['passed'] else '失败'}，最大误差 {max(e['errors']):.3g}")
        if kind=="row" and "prediction_age_ms" in e:
            self.note(f"反馈年龄 {e['observed_ms']:.1f} ms，预测完成时 {e['prediction_age_ms']:.1f} ms")
        if kind=="done" and e.get("op") in ("press","beat"):
            if self.held:
                self.status.set("点动使能中，只跟踪已确认的一个目标；松手即请求停止")
                self.w.after(12,lambda:self.beat(e["challenge"]))
            return
        if self.pending:self.events.append(e)
        if kind in ("done","error"):
            if "active" in e:self.active=e["active"]
            selected=next((label for label,k in self.models.items() if k==self.active),"无")
            self.link.set("活动模型："+selected+("　只看预测" if self.active else "　输出锁定"))
            if kind=="error":
                if not e.get("op"):self.connection_error=e["reason"]
                self.target=None; self.held=False
                self.enable.configure(state="disabled");self.note(e["reason"])
            if e.get("op")=="policy":
                self.policy_token=None
                self.held=self.must_release=False
                self.policy_enable.configure(state="disabled")
            if self.pending and self.pending==e.get("op"):
                self.save();self.pending=None
            if kind=="done" and e.get("op")=="check" and self.active is None:
                self.status.set(f"模型自检通过。点「{self.prepare_text}」进入只读预测。")
            else:
                self.status.set(e.get("reason","操作完成"))
            if "trial" in e:
                r=e["trial"]
                if e["op"]=="shadow":self.shadow_paths[self.active]=r["path"]
                self.status.set(f"{OP_LABEL.get(e['op'],e['op'])} {r['status']} · {r['reason']}")
                if r.get("takeover_attempted") and "stopped" not in e:self.note("请松手，保持工作区净空，点击「复核停稳」。")
                if self.simple and e["op"]=="policy" and "issued_steps" in r:
                    self.note(f"写端接受指令 {r['issued_steps']} 步。视频和反馈记录目录：{r['path']}")
                else:self.note(f"{r['path']} · 同步帧 {r['frames']}，含人的指令 {r['human_frames']}，动作块 {r['predictions']}，输入过期的时钟步 {r['stale_ticks']}")
                if "rejected_joint_samples" in r:
                    self.note(f"等待新同步帧时旧输入超限 {r['stale_ticks']}/{r['ticks']} 步。"
                              f"采样筛掉关节年龄超限 {r['rejected_joint_samples']} 组，配对差超限 {r['rejected_pair_samples']} 组。")
            if "timing" in e:
                r=e["timing"]
                if r.get("source")=="live_boost_diagnostic":
                    self.note("GPU 临时加速复测完成，已恢复原频率设置。本报告仅作时序诊断。")
                summary=f"入模样本{'通过' if r.get('policy_inputs_passed') else '未通过'}，点动端到端年龄{'通过' if r['passed'] else '未通过'}，取得 {r['frames']}/{r['requested']} 帧"
                if empty_guard(r.get("revision"),"empty"):
                    result="连续" if r.get("continuous_v6") else "未通过"
                    summary=f"右拉空载输入{result}，取得 {r['frames']}/{r['requested']} 帧。记录跨度 {r.get('sample_span_ns',0)/1e9:.3f} 秒，写端另核抖动。"
                if "trial" not in e:self.status.set(summary)
                self.note(summary)
                if "rejected_input_samples" in r:self.note(f"采样时因年龄或配对超限跳过 {r['rejected_input_samples']} 组输入")
                if "reason" in r:self.note(r["reason"])
                for key,label in (("state_age_ms","关节输入年龄"),("camera_joint_gap_ms","最差图像配对差"),("predict_ms","推理")):
                    if key in r["metrics"]:
                        m=r["metrics"][key]
                        self.note(f"{label} P95 {m['p95']:.1f} ms，最大 {m['max']:.1f} ms")
                age=r["metrics"].get("output_age_ms")
                if age:self.note(f"超过周期 {r['over_period_frames']} 帧。最老输入到预测完成：P95 {age['p95']:.1f} ms，最慢 {age['max']:.1f} ms，单周期对照 33.3 ms")
            if self.simple and "stop_unknown" in e:self.rest_button.pack(side="left")
            if self.simple and "stopped" in e:self.rest_button.pack_forget()
            if "stop_unknown" in e:
                self.status.set("停稳未知，请保持工作区净空并复核停稳")
                self.note("停止请求已发出；"+e["stop_unknown"])
            if "stopped" in e:
                if not e.get("trial"):self.status.set("新鲜反馈已确认停稳，使能关闭")
                self.note("新鲜反馈已确认停稳")
            if e.get("op")=="select" and self.active:self.note("自检通过。只读预测不申请控制权。")
            if self.simple and kind=="done" and e.get("op")=="select" and self.active:
                self.status.set("模型就绪。可在工具中只看预测或记录影子，实机运动另行核验。")

    def policy_beat(self,token,challenge):
        if self.held and self.policy_token==token:
            if self.main_window_focused():self.send("policy_beat",token=token,challenge=challenge)
            else:self.release()

    def beat(self,challenge):
        if self.held and self.target:self.send("beat",token=self.target,challenge=challenge)

    def poll(self):
        while not self.mail.empty():
            source,e=self.mail.get()
            if source is None or source is self.proc:
                self.handle(e)
                if e["type"] in ("connected","done","error","imported","import_error","disconnected"):
                    self.refresh_trial_buttons()
        self.w.after(12,self.poll)

    def close(self):
        self.disconnect()
        if self.local_proc is not None and self.local_proc.poll() is None:
            self.local_proc.terminate()
        self.w.destroy()


if __name__=="__main__":
    root=tk.Tk()
    Console(root)
    root.mainloop()
