"""Operator console for the Jetson calibration recorder."""
import base64
from collections import deque
from datetime import datetime
import io
from pathlib import Path
import queue
import re
import subprocess
import threading
import time
import tkinter as tk
from tkinter import ttk

from PIL import Image, ImageTk

ROOT = Path(__file__).resolve().parent
MODES = {"设备检查与预览": "check", "正式采集": "round", "验证姿态": "validation",
         "深度检查": "depth", "实物点检查": "point"}
VIEWS = ("胸前", "左腕", "右腕")


class Console:
    def __init__(self, root):
        self.root = root
        root.title("OpenArm 标定采集")
        root.geometry(f"{min(1320, root.winfo_screenwidth()-36)}x{min(690, root.winfo_screenheight()-85)}")
        pane = ttk.Frame(root, padding=14)
        pane.pack(fill="both", expand=True)
        controls = ttk.Frame(pane)
        controls.pack(fill="x")
        self.mode = ttk.Combobox(controls, values=list(MODES), state="readonly", width=15)
        self.mode.current(0)
        self.round = ttk.Combobox(controls, values=(1, 2, 3), state="readonly", width=3)
        self.round.current(0)
        self.session = ttk.Entry(controls, width=20)
        self.session.insert(0, "calib_01")
        for name, widget in (("模式", self.mode), ("轮次", self.round), ("会话", self.session)):
            ttk.Label(controls, text=name).pack(side="left", padx=(8, 4))
            widget.pack(side="left")
        self.start = ttk.Button(controls, text="连接并开始", command=self.connect)
        self.start.pack(side="left", padx=12)
        self.stop = ttk.Button(controls, text="结束本次采集", command=self.finish, state="disabled")
        self.stop.pack(side="left")
        self.images = []
        gallery = ttk.Frame(pane)
        gallery.pack(fill="both", expand=True, pady=10)
        gallery.rowconfigure(0, weight=1)
        for index, name in enumerate(VIEWS):
            gallery.columnconfigure(index, weight=1, uniform="camera")
            tile = ttk.LabelFrame(gallery, text=name)
            tile.grid(row=0, column=index, sticky="nsew", padx=3)
            canvas = tk.Canvas(tile, bg="#19232b", highlightthickness=0, width=180, height=160)
            canvas.pack(fill="both", expand=True)
            canvas.bind("<Button-1>", lambda _, i=index: self.enlarge(i))
            self.images.append(canvas)
        self.status = tk.StringVar(value="选择模式并连接。点击任一画面可放大。")
        ttk.Label(pane, textvariable=self.status, font=("Sans", 13)).pack(anchor="w")
        self.save = ttk.Button(pane, text="停稳后保存当前姿态", command=self.capture, state="disabled")
        self.save.pack(anchor="e", pady=4)
        self.log = tk.Text(pane, height=4, state="disabled", wrap="word")
        self.log.pack(fill="x")
        self.events = queue.Queue()
        self.frames = deque(maxlen=1)
        self.proc = None
        self.zoom = None
        self.last_image = 0
        self.ready = self.stopping = self.closing = False
        root.protocol("WM_DELETE_WINDOW", self.close)
        root.after(50, self.poll)

    def connect(self):
        session = self.session.get().strip() or datetime.now().strftime("%Y%m%d_%H%M%S")
        if not re.fullmatch(r"[\w-]+", session):
            self.status.set("会话名只允许字母、数字、下划线和短横线。")
            return
        self.session.delete(0, "end")
        self.session.insert(0, session)
        try:
            self.proc = subprocess.Popen(
                [str(ROOT / "launch_from_desktop.sh"), MODES[self.mode.get()], self.round.get(), session],
                stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
        except OSError as exc:
            self.status.set(str(exc))
            return
        self.stopping = self.ready = False
        self.start.configure(state="disabled")
        for widget in (self.mode, self.round, self.session):
            widget.configure(state="disabled")
        self.stop.configure(state="normal")
        threading.Thread(target=self.read, args=(self.proc,), daemon=True).start()

    def read(self, proc):
        with proc.stdout:
            for line in proc.stdout:
                if line.startswith(b"@image "):
                    self.frames.append(line[7:].strip())
                else:
                    self.events.put(line.decode(errors="replace").strip())
        self.events.put(proc.wait())

    def send(self, data):
        try:
            self.proc.stdin.write(data)
            self.proc.stdin.flush()
        except (OSError, ValueError):
            self.status.set("连接已断开，等待采集进程退出。")

    def finish(self):
        if self.proc and not self.stopping:
            self.stopping = True
            self.ready = False
            self.send(b"q\n")
            self.stop.configure(state="disabled")
            self.status.set("正在结束并释放相机……")

    def capture(self):
        if self.proc and self.ready and not self.stopping:
            self.ready = False
            self.save.configure(state="disabled")
            self.send(b"\n")

    def close(self):
        self.closing = True
        if self.proc:
            self.finish()
        else:
            self.root.destroy()

    def enlarge(self, index):
        if self.zoom and self.zoom.winfo_exists():
            self.zoom.destroy()
        self.zoom_index = index
        self.zoom = tk.Toplevel(self.root)
        self.zoom.title(VIEWS[index])
        self.large = tk.Canvas(self.zoom, width=640, height=480, bg="#19232b")
        self.large.pack(fill="both", expand=True)

    @staticmethod
    def draw(canvas, image):
        size = (max(1, canvas.winfo_width()), max(1, canvas.winfo_height()))
        image.thumbnail(size, Image.Resampling.BILINEAR if hasattr(Image, "Resampling") else Image.BILINEAR)
        canvas.photo = ImageTk.PhotoImage(image)
        canvas.delete("all")
        canvas.create_image(size[0]//2, size[1]//2, image=canvas.photo)

    def poll(self):
        while not self.events.empty():
            event = self.events.get()
            if isinstance(event, int):
                self.proc.stdin.close()
                self.proc = None
                self.ready = False
                self.frames.clear()
                self.start.configure(state="normal")
                self.stop.configure(state="disabled")
                self.mode.configure(state="readonly")
                self.round.configure(state="readonly")
                self.session.configure(state="normal")
                if self.closing:
                    self.root.destroy()
                    return
                if not event:
                    self.status.set("本次会话已结束。")
            elif event == "@ready":
                self.ready = not self.stopping
            elif event:
                line = event.replace("按回车，q 退出", "点击保存按钮")
                self.status.set(line)
                self.log.configure(state="normal")
                self.log.insert("end", line + "\n")
                self.log.see("end")
                self.log.configure(state="disabled")
        if self.frames:
            try:
                preview = Image.open(io.BytesIO(base64.b64decode(self.frames.pop())))
                w = preview.width // 3
                for i, canvas in enumerate(self.images):
                    view = preview.crop((i*w, 0, (i+1)*w, preview.height))
                    if self.zoom and self.zoom.winfo_exists() and self.zoom_index == i:
                        self.draw(self.large, view.copy())
                    self.draw(canvas, view)
                self.last_image = time.monotonic()
            except (OSError, ValueError):
                pass
        fresh = self.proc and time.monotonic() - self.last_image < 2
        if not fresh and self.last_image:
            for canvas in self.images + ([self.large] if self.zoom and self.zoom.winfo_exists() else []):
                canvas.delete("all")
                canvas.create_text(12, 18, text="预览已停止", fill="white", anchor="w")
            self.last_image = 0
        self.save.configure(state="normal" if fresh and self.ready and not self.stopping else "disabled")
        self.root.after(50, self.poll)


if __name__ == "__main__":
    window = tk.Tk()
    Console(window)
    window.mainloop()
