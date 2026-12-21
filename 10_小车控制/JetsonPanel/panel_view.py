"""Single-window Jetson console. Drawings show commands, never position."""
import base64
import tkinter as tk

BG = '#FFFFFF'
SURFACE = '#F5F8FB'
TEXT = '#172D43'
DIM = '#51677D'
EDGE = '#CDD9E4'
ACCENT = '#1764AC'
AMBER = '#B7791F'
TEAL = '#037565'
DANGER = '#B72832'
NAVY = '#142C44'
FACE = 'Noto Sans CJK SC'
LIFT_KEYS = ('上升','下降')
DRIVE_KEYS = ('前进','后退','向左','向右')


def label(parent, text, size=16, color=TEXT, bold=False, **kw):
    return tk.Label(parent, text=text, fg=color, bg=parent['bg'],
                    font=(FACE,-size,'bold' if bold else 'normal'),
                    bd=0, padx=0, pady=0, **kw)


def button(parent, text, command=None, size=18):
    return tk.Button(parent, text=text, command=command, font=(FACE,-size,'bold'),
                     width=1, height=1, bd=0, relief='flat', highlightthickness=0,
                     padx=0, pady=0, takefocus=False, bg=SURFACE, fg=TEXT,
                     activebackground='#D7E7F8', activeforeground=TEXT,
                     disabledforeground='#7A8A9B', cursor='hand2')


def style(b, enabled, bg=SURFACE, fg=TEXT, active='#D7E7F8', selected=False):
    b.config(state='normal' if enabled else 'disabled', cursor='hand2' if enabled else 'arrow',
             bg=bg if enabled or selected else '#EAF0F5', fg=fg,
             disabledforeground=fg if selected else '#718396',
             activebackground=active, activeforeground=fg)


def strip(parent, height, bg=BG):
    box = tk.Frame(parent, bg=bg, height=height)
    box.pack(fill='x')
    box.pack_propagate(False)
    return box


class Schematic(tk.Canvas):
    """Fixed mechanical reference. Arrows indicate commands, never position."""
    def __init__(self,parent,lift):
        super().__init__(parent,width=222,height=202,bg=SURFACE,bd=0,highlightthickness=0)
        self.arrows={}
        self.previous=None
        if lift:
            self.draw_lift()
        else:
            self.draw_chassis()
        self.indicate("驻车","")

    def arrow(self,key,*coords):
        self.arrows[key]=self.create_line(*coords,smooth=True,arrow='last',
                arrowshape=(10,13,6),fill='#8699AB',width=3)

    def draw_chassis(self):
        # Three-quarter chassis with longitudinal deck rails and bumper.
        dark,steel=TEXT,'#8196AA'
        poly=self.create_polygon
        line=self.create_line
        oval=self.create_oval
        oval(31,116,195,158,fill='#DFE6ED',outline='')
        def wheel(x,y):
            oval(x-19,y-20,x+10,y+17,fill=dark,outline='')
            for dy in range(-13,15,5):
                line(x-17+abs(dy)//3,y+dy,x-10+abs(dy)//3,y+dy-2,fill='#526477',width=2)
            for r,c in [(15,'#344559'),(11,dark),(7,steel),(3,dark)]:
                oval(x-r+2,y-r-2,x+r-2,y+r+2,fill=c,outline='')
        wheel(46,123)
        wheel(117,100)
        poly(30,87,178,74,179,113,94,137,44,122,fill=steel)
        wheel(166,110)
        wheel(99,139)
        poly(31,82,122,61,188,74,97,100,fill=BG,outline=steel)
        poly(31,82,97,100,93,120,29,102,fill='#DAE3EB',outline=steel)
        poly(97,100,188,74,192,91,188,98,98,123,93,119,fill=dark)
        for x,y in [(37,82),(87,95)]:
            line(x,y,x+88,y-21,fill=steel,width=5)
            line(x,y-2,x+88,y-23,fill=EDGE,width=2)
        line(103,105,102,112,fill=AMBER,width=3)
        for x,y in [(119,102),(178,85),(154,100)]:
            oval(x-1,y-1,x+1,y+1,fill=BG,outline='')
        line(43,96,76,105,fill=BG,width=3)
        line(22,111,86,131,fill=dark,width=6)
        line(21,109,85,129,fill='#435468',width=2)
        self.arrow('前进',111,45,111,9)
        self.arrow('后退',111,164,111,198)
        self.arrow('左转',87,27,54,26,26,58)
        self.arrow('右转',135,27,168,26,196,58)
        self.arrow('左移',57,47,9,47)
        self.arrow('右移',165,47,213,47)

    def draw_lift(self):
        # One render of the photo-referenced mesh. Only arrows change on input.
        self.model=tk.PhotoImage(master=self,data=base64.b64decode(_LIFT_PNG),format="png")
        self.create_image(100,101,image=self.model)
        self.arrow('上升',199,91,199,33)
        self.arrow('下降',199,109,199,167)

    def indicate(self,mode,key):
        if self.previous==(mode,key):
            return
        self.previous=(mode,key)
        side=mode=='横移'
        active={'向左':'左移' if side else '左转','向右':'右移' if side else '右转'}.get(key,key)
        for name,item in self.arrows.items():
            hidden=name in (('左转','右转') if side else ('左移','右移'))
            self.itemconfig(item,state='hidden' if hidden else 'normal',
                            fill=ACCENT if name==active else '#8699AB',width=6 if name==active else 3)



_LIFT_PNG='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'


class PanelView:
    def __init__(self, root, client, distance, rpm):
        self.client = client
        self.pending = None
        self.buttons, self.modes = {}, {}
        self.drawings = []
        root.title('Jetson  ·  底盘与升降控制')
        root.configure(bg='#EAF0F5')
        root.minsize(970,640)
        root.geometry('1100x650')
        head = strip(root,64,NAVY)
        logo = tk.Canvas(head,bg=NAVY,width=40,height=32,highlightthickness=0)
        logo.pack(side='left',padx=(24,10))
        for i,color in enumerate(('#68B7FF','#5DE1C4','#FFFFFF')):
            x = 1 + i*11
            logo.create_polygon(x,28,x+7,28,x+14,4,x+7,4,fill=color)
        label(head,'Jetson   /   小车控制台',22,BG,True).pack(side='left')
        self.link = label(head,'',15,'#8CF0D1',True)
        self.link.pack(side='right',padx=24)
        body = tk.Frame(root,bg=root['bg'])
        body.pack(fill='both',expand=True,padx=18,pady=(14,16))
        line = strip(body,80)
        self.action = label(line,'',20,ACCENT,True,anchor='w')
        self.action.pack(side='left',padx=(18,16))
        self.status = label(line,'',15,DIM,anchor='w',justify='left',wraplength=510)
        self.status.pack(side='left',fill='both',expand=True)
        self.chassis, self.motor = [label(line,'',15,DIM,True) for _ in range(2)]
        self.motor.pack(side='right',padx=(10,18))
        self.chassis.pack(side='right',padx=10)

        stops = tk.Frame(body,bg=body['bg'],height=64)
        stops.pack(side='bottom',fill='x')
        stops.grid_propagate(False)
        stops.columnconfigure(0,weight=56,uniform='stop')
        stops.columnconfigure(1,weight=44,uniform='stop')
        stops.rowconfigure(0,weight=1)
        self.stop = self.stop_button(stops,'■    停止并请求驻车      Esc',client.stop)
        style(self.stop,True,DANGER,BG,'#961924')
        self.stop.grid(row=0,column=0,sticky='nsew',padx=(0,7))
        self.disable = self.stop_button(stops,'停止升降并失能',lambda:client.stop('disable'))
        self.disable.grid(row=0,column=1,sticky='nsew',padx=(7,0))
        middle = tk.Frame(body,bg=body['bg'])
        middle.pack(fill='both',expand=True,pady=14)
        middle.columnconfigure(0,weight=56,uniform='main')
        middle.columnconfigure(1,weight=44,uniform='main')
        middle.rowconfigure(0,weight=1)
        for i,(title,spec,color,help_text) in enumerate([
                ('底盘控制','低速档   /   行驶转向 ×2',ACCENT,'按住方向键移动，松开或移出按钮回中'),
                ('升降控制',f'{distance:g} mm   /   {rpm:g} rpm',TEAL,'单击一次，松开后仍会运行，最长 3 秒')]):
            card = tk.Frame(middle,bg=BG)
            card.grid(row=0,column=i,sticky='nsew',padx=(0,7) if not i else (7,0))
            strip(card,4,color)
            title_bar = strip(card,60)
            label(title_bar,title,20,TEXT,True).pack(side='left',padx=16)
            label(title_bar,spec,15,DIM).pack(side='right',padx=16)
            bar = tk.Frame(card,bg=BG,height=50)
            bar.pack(fill='x',padx=14)
            bar.pack_propagate(False)
            if i:
                self.modes['升降'] = button(bar,'启用升降',lambda:client.mode('升降'))
                self.modes['升降'].pack(fill='both',expand=True)
                self.to_lift = button(bar,'切换至升降',client.switch)
            else:
                for m in ('行驶','横移'):
                    b = button(bar,m,lambda m=m:client.mode(m))
                    self.modes[m] = b
                    b.pack(side='left',fill='both',expand=True,padx=(0,3) if m=='行驶' else (3,0))
                self.to_drive = button(bar,'切换至底盘',client.switch)
            label(card,help_text,15,'#95500F' if i else DIM).pack(side='bottom',pady=(1,14))
            pad = tk.Frame(card,bg=BG)
            pad.pack(fill='both',expand=True,padx=12,pady=(10,8))
            graphic = Schematic(pad,bool(i))
            self.drawings.append(graphic)
            graphic.pack(side='left',padx=(0,8))
            keys = tk.Frame(pad,bg=BG)
            keys.pack(fill='both',expand=True)
            if i:
                for k,arrow in zip(LIFT_KEYS,('↑','↓')):
                    b=button(keys,arrow+'   '+k,size=21)
                    b.pack(fill='both',expand=True,pady=3)
                    b.bind('<ButtonPress-1>',lambda e,k=k:self.arm(e,k))
                    b.bind('<ButtonRelease-1>',lambda e,k=k:self.finish(e,k))
                    b.bind('<Leave>',self.cancel)
                    self.buttons[k]=b
            else:
                for j in range(3):
                    keys.columnconfigure(j,weight=1,uniform='d')
                    keys.rowconfigure(j,weight=1,uniform='d')
                for k,caption,r,c in [('前进','↑  前进',0,1),('后退','↓  后退',2,1),
                                      ('向左','左转',1,0),('向右','右转',1,2)]:
                    b=button(keys,caption,size=17)
                    b.grid(row=r,column=c,sticky='nsew',padx=2,pady=2)
                    b.bind('<ButtonPress-1>',lambda e,k=k:client.press(k))
                    b.bind('<ButtonRelease-1>',lambda e:client.release())
                    b.bind('<Leave>',lambda e,k=k:client.release() if client.held==k else None)
                    self.buttons[k]=b
                self.center = self.stop_button(keys,'驻车',client.stop)
                style(self.center,True,'#FBE4E5',DANGER,'#FFCDCE')
                self.center.grid(row=1,column=1,sticky='nsew',padx=2,pady=2)
        root.bind('<Escape>',lambda e:client.stop())
        root.bind('<ButtonRelease-1>',lambda e:client.release(),add='+')
        root.bind('<FocusOut>',self.cancel,add='+')
        self.lock()

    def stop_button(self,parent,text,fn):
        b=button(parent,text,fn,19)
        def down(event):
            if str(b['state'])!='disabled':
                fn()
            return 'break'
        b.bind('<ButtonPress-1>',down)
        return b

    def arm(self,event,k):
        self.pending=k if k in self.client.allowed else None
        return 'break'

    def finish(self,event,k):
        b=event.widget
        pending,self.pending=self.pending,None
        if pending==k and 0<=event.x<b.winfo_width() and 0<=event.y<b.winfo_height():
            self.client.press(k)
        return 'break'

    def cancel(self,event=None):
        self.pending=None

    def lock(self):
        self.cancel()
        for b in (*self.buttons.values(),*self.modes.values(),self.to_lift,self.to_drive):
            b.config(state='disabled',cursor='arrow')

    def show(self, side, mode, key, allowed, action, detail, extra='', fault=False,
             base='未启动', motor='未启动', blocked=False, online=True, stale=False):
        # An opposite-side switch can only release the old driver. Only the
        # separate mode controls in idle may start a new one.
        if not allowed or key or mode!='升降':
            self.cancel()
        self.link.config(text='●   通信超时' if stale else '●   SSH 已连接',
                         fg='#FFD199' if stale else '#8CF0D1')
        self.action.config(text=action,fg=DANGER if fault else ACCENT)
        self.status.config(text=detail+('\n'+extra if extra else ''),fg=DANGER if fault else DIM)
        for widget,title,value in ((self.chassis,'底盘',base),(self.motor,'升降',motor)):
            label_text = value if online else '待确认'
            widget.config(text=title+'  '+label_text,fg=DANGER if label_text=='故障' else DIM)
        for drawing in self.drawings:
            drawing.indicate(mode,key)
        for b,target in ((self.to_drive,'lift'),(self.to_lift,'drive')):
            if side==target:
                b.place(x=0,y=0,relwidth=1,relheight=1)
                b.lift()
            else:
                b.place_forget()
            style(b,side==target and not blocked and not key,'#E0EAF6',ACCENT,'#C9DEF2')
        for m,b in self.modes.items():
            group='lift' if m=='升降' else 'drive'
            selected=mode==m and group==side
            enabled=not blocked and not key and side in (None,group) and not selected
            color=TEAL if group=='lift' else ACCENT
            if m=='升降':
                b.config(text='升降模式' if selected else '启用升降')
            style(b,enabled,color if selected else ('#D9F3EC' if m=='升降' else '#E2EFFD'),
                  BG if selected else color,'#C2E6E0' if m=='升降' else '#CDDFF5',selected)
        self.buttons['向左'].config(text='← 左移' if mode=='横移' else '↶ 左转')
        self.buttons['向右'].config(text='右移 →' if mode=='横移' else '右转 ↷')
        for k,b in self.buttons.items():
            on = k==key
            color=TEAL if k in LIFT_KEYS else ACCENT
            style(b,k in allowed,color if on else ('#D9F3EC' if k in LIFT_KEYS else '#E0EDFC'),
                  BG if on else TEXT,color if on else '#B5D4F6',on)
        style(self.disable,side=='lift',DANGER,BG,'#961924')
        if side!='lift':
            self.disable.config(bg='#DCE4EC')
