"""Shadow acquisition and asynchronous ACT replanning, with a separate 30 Hz consumer."""
from contextlib import ExitStack, contextmanager
import json
from pathlib import Path
import queue
import subprocess
import threading
import time
import uuid

import numpy as np
from PIL import Image

from experiment import ROOT, save
from observations import Live
from policy_stream import HZ, NS, REPLAN, STATE_NS, PAIR_NS, Timeline, input_timing
from registry import ROLES


@contextmanager
def mjpeg_video(path):
    # libjpeg-turbo encodes RGB directly. FFmpeg only wraps those packets in AVI.
    cmd=["ffmpeg","-nostdin","-loglevel","error","-n","-f","image2pipe","-framerate",str(HZ),
         "-c:v","mjpeg","-probesize","32","-analyzeduration","0","-i","pipe:0","-c:v","copy",str(path)]
    proc=subprocess.Popen(cmd,stdin=subprocess.PIPE)
    try:
        yield proc.stdin
    finally:
        try:
            proc.stdin.close()
        finally:
            try:
                code=proc.wait(timeout=10)
            except subprocess.TimeoutExpired:
                proc.kill()
                proc.wait()
                raise RuntimeError(f"{path.name} 视频封装超时")
        if code:
            raise RuntimeError(f"{path.name} 视频封装失败，退出码 {code}")


class Trial:
    def __init__(self,model,phase,seconds,series,root=ROOT,*,reader_binary=None):
        self.model=model
        self.phase=phase
        self.seconds=seconds
        self.series=series
        self.reader_binary=reader_binary
        self.path=Path(root)/uuid.uuid4().hex
        self.stop=threading.Event()
        self.lock=threading.Lock()
        self.issued_steps=0
        self.motion=None
        self.takeover_attempted=False
        self.sample=None
        self.plan=None
        self.fault=None
        self.video=queue.Queue(maxsize=16)
        self.threads=[]
        self.frames=self.predictions=self.ticks=self.human_frames=self.stale_ticks=0
        self.rejected_joint_samples=self.rejected_pair_samples=0

    def record(self,filename,data):
        with (self.path/filename).open("a",encoding="utf-8") as f:
            print(json.dumps(data,allow_nan=False,ensure_ascii=False),file=f)

    def background(self,fn):
        def wrapped():
            try:fn()
            except Exception as exc:
                with self.lock:
                    if self.fault is None:self.fault=str(exc)
                self.stop.set()
        t=threading.Thread(target=wrapped,daemon=True)
        self.threads.append(t)
        t.start()

    def capture(self):
        if self.reader_binary is None:
            source=Live()
        else:
            from sensor_input import DirectSensors
            source=DirectSensors(self.reader_binary,with_actions=True)
        with source as stream:
            while not self.stop.is_set():
                try:
                    sample=stream.sample(policy=True)
                finally:
                    self.rejected_joint_samples=getattr(stream,"rejected_joint_samples",0)
                    self.rejected_pair_samples=getattr(stream,"rejected_pair_samples",0)
                sample["frame"]=self.frames
                try:self.video.put_nowait(sample)
                except queue.Full:raise ValueError("视频写入落后，记录已中断") from None
                self.human_frames+=int("human" in sample)
                self.frames+=1
                with self.lock:self.sample=sample

    def write_video(self,done):
        with ExitStack() as files:
            videos={}
            while not done.is_set() or not self.video.empty():
                try:s=self.video.get(timeout=.05)
                except queue.Empty:continue
                if not videos:
                    videos={r:files.enter_context(mjpeg_video(self.path/(r+".avi"))) for r in ROLES}
                for role,v in videos.items():
                    Image.fromarray(s["images"][role]).save(v,"JPEG",quality=90)
                self.record("frames.jsonl",{k:v for k,v in s.items() if k!="images"})

    def predict(self):
        previous=0
        next_plan=0
        while not self.stop.is_set():
            with self.lock:s=self.sample
            if s is None or s["frame"]+1<=previous or time.monotonic()<next_plan:
                self.stop.wait(.003)
                continue
            now=time.time_ns()
            age,gap=input_timing(s,now)
            if age>STATE_NS or gap>PAIR_NS:
                self.stop.wait(.002)
                continue
            previous=s["frame"]+1
            next_plan=time.monotonic()+REPLAN/HZ
            chunk,ms=self.model.predict(s["state"],s["images"])
            stamp=min(s["state_ns"])
            self.predictions+=1
            self.record("chunks.jsonl",dict(block=self.predictions,frame=s["frame"],state_ns=stamp,
                state=s["state"],human=s.get("human"),action_ns=s.get("action_ns"),state_age_ms=age/1e6,
                camera_age_ms={r:(now-v)/1e6 for r,v in s["camera_ns"].items()},inference_ms=ms,
                finished_ns=time.time_ns(),actions=chunk.tolist()))
            with self.lock:self.plan=(self.predictions,stamp,chunk)

    def run(self,notify):
        motion=self.motion
        if (self.phase=="shadow")!=(motion is None):raise ValueError("策略执行方式与记录模式不符")
        if not 0<self.seconds<={"shadow":120,"empty":40,"loaded":40}[self.phase]:
            raise ValueError("试验时长超限")
        self.path.mkdir(parents=True,exist_ok=False)
        save(self.path/"run.json",dict(phase=self.phase,series=self.series,revision=self.model.release.id,
             started_ns=time.time_ns(),duration_s=self.seconds,model=self.model.name,
             graph=getattr(self.model,"graph_digest",None),hz=HZ,replan_steps=REPLAN,
             joint_source="ros_direct" if self.reader_binary is not None else "bridge"))
        video_done=threading.Event()
        status="completed"
        reason="达到试验时限"
        timeline=Timeline()
        last_tick=None
        max_tick_gap_ms=0.
        seen=0
        deadline=None
        ready_end=time.monotonic()+5
        due=time.monotonic()
        try:
            self.background(lambda:self.write_video(video_done))
            self.background(self.capture)
            self.background(self.predict)
            notify("recording",path=str(self.path),phase=self.phase)
            while not self.stop.is_set():
                now=time.monotonic()
                if deadline is not None and now>=deadline:break
                with self.lock:s,plan=self.sample,self.plan
                wall=time.time_ns()
                if s is None or plan is None:
                    if now>=ready_end:raise ValueError("等待真实传感器和首个预测超时")
                    self.stop.wait(.005)
                    due=time.monotonic()
                    continue
                if motion and motion.preview is None and now>=ready_end:
                    raise ValueError("等待有效的起始预览超时")
                gap_ms=(now-last_tick)*1000 if last_tick is not None else None
                last_tick=now
                if gap_ms is not None:max_tick_gap_ms=max(max_tick_gap_ms,gap_ms)
                age,gap=input_timing(s,wall)
                if age>STATE_NS or gap>PAIR_NS:
                    self.stale_ticks+=1
                seam=None
                if plan[0]!=seen:
                    seam=timeline.replace(plan[1],plan[2],wall,motion.seam if motion else None)
                    seen=plan[0]
                index,target=timeline.target(wall)
                if not motion and deadline is None:
                    deadline=now+self.seconds
                    notify("shadow_ready",path=str(self.path))
                row=dict(wall_ns=wall,frame=s["frame"],block=seen,index=index,state=s["state"],
                         human=s.get("human"),state_age_ms=age/1e6,pair_gap_ms=gap/1e6,
                         tick_gap_ms=gap_ms,plan_age_ms=(wall-plan[1])/1e6,seam=seam,right_target=target.tolist(),issued=None)
                if motion and seen>=2:
                    response=motion.tick(s,target,plan,notify)
                    if response.get("issued") is not None:
                        self.issued_steps+=1
                        row.update(issued=response["issued"],drive_state=response["state"],effort=response["effort"],
                                   drive_sample_ns=response["sample_ns"],sequence=response["seq"])
                    if motion.armed_at is not None:deadline=motion.armed_at+motion.duration
                self.record("ticks.jsonl",row)
                self.ticks+=1
                due+=1/HZ
                if due<=time.monotonic():due=time.monotonic()
                self.stop.wait(max(0,due-time.monotonic()))
            if self.stop.is_set():status,reason="stopped","收到停止请求"
        except Exception as exc:
            status,reason="fault",str(exc)
        finally:
            self.stop.set()
            if motion:
                try:motion.close()
                except Exception as exc:status,reason="fault","撤销未获确认："+str(exc)
            for t in self.threads[1:]:t.join()
            video_done.set()
            for t in self.threads:t.join()
            if not self.ticks and not self.fault and status!="fault":
                self.fault="未取得有效预测步，未形成试验记录"
            if self.fault:status,reason="fault",self.fault
            result=dict(max_tick_gap_ms=max_tick_gap_ms,phase=self.phase,issued_steps=self.issued_steps,takeover_attempted=self.takeover_attempted,status=status,reason=reason,frames=self.frames,predictions=self.predictions,
                        ticks=self.ticks,human_frames=self.human_frames,stale_ticks=self.stale_ticks,
                        rejected_joint_samples=self.rejected_joint_samples,rejected_pair_samples=self.rejected_pair_samples,
                        path=str(self.path),ended_ns=time.time_ns())
            save(self.path/"end.json",result)
        return result
