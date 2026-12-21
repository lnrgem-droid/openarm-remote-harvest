"""Low-priority, resumable-on-restart analysis. Never blocks the video writer."""
import json
import os
import re
import threading

import route
from storage import output_directory
from visual_route import samples


class RouteJobs:
    def __init__(self, output, station):
        self.output, self.station = output, station
        self.status = "正在检查行程"
        self.reports = []
        self.skipped = set()
        self.done = threading.Event()
        self.thread = threading.Thread(target=self.run, name="route-analysis", daemon=True)
        self.thread.start()

    def close(self):
        self.done.set()
        self.thread.join(timeout=3)

    def page(self):
        return route.html(self.reports).encode("utf-8")

    def busy(self):
        return self.station.clip is not None or self.station.finalizing

    def run(self):
        # Linux nice levels apply per thread. Keep capture at its original priority.
        try:
            os.nice(10)
        except OSError:
            pass
        while not self.done.is_set():
            try:
                if not self.busy():
                    with output_directory(self.output) as (root, display):
                        self.scan(root)
            except Exception as exc:
                self.status = f"行程暂不可用 · {exc}"
            self.done.wait(3)

    def scan(self, root):
        dirs = sorted((p for p in root.iterdir() if re.fullmatch(r"\d{4}-\d\d-\d\d_\d{6}_\d{6}_[0-9a-f]{8}", p.name)
                       and not p.is_symlink() and p.is_dir()), reverse=True)
        known = {r["session"]: r for r in self.reports}
        reports = []
        todo = []
        for p in dirs:
            if self.busy() or self.done.is_set():
                return
            try:
                if (p / "route").is_symlink():
                    continue
                result = p / "route/summary.json"
                if result.is_file():
                    if len(reports) < 12:
                        reports.append(known.get(p.name) or json.loads(result.read_text()))
                elif p.name not in self.skipped and (p / "session.json").is_file():
                    meta = json.loads((p / "session.json").read_text())
                    if (meta.get("id") == p.name and meta.get("status") == "complete"
                            and meta.get("schema") == "maturity_video_v1"):
                        todo.append((p, meta))
            except (OSError, ValueError):
                continue
        self.reports = reports
        if not todo:
            if dirs and dirs[0].name in self.skipped:
                return
            self.status = ("最近一段 · 估计路程 %.2f 米 · 终点 %.2f 米 · %d 组标记" %
                           (reports[0]["distance_m"], reports[0]["position_m"], len(reports[0]["marks"]))
                           if reports else "保存录像后自动估算行程")
            return
        p, meta = todo[0]
        try:
            self.status = "正在估算小车行程…"
            track = []
            for row in samples(p, meta):
                if self.done.is_set():
                    return
                while self.busy():
                    if self.done.wait(.4):
                        return
                track.append(row)
                if len(track) % 30 == 0:
                    self.status = "正在估算行程 · %d%%" % (100 * row["index"] / meta["video_frames"])
            report = route.save(p, meta, track)
            self.reports = sorted(reports + [report], key=lambda r: r["session"], reverse=True)[:12]
            self.status = "小车行程已保存"
        except Exception as exc:
            self.skipped.add(p.name)
            self.status = f"本段行程未生成 · {exc}"
