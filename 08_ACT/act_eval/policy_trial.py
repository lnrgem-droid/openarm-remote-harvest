"""Shadow acquisition and asynchronous ACT replanning, with a separate 30 Hz consumer."""
from contextlib import ExitStack, contextmanager
import json
import io
import os
import select
from pathlib import Path
import queue
import subprocess
import threading
import time
import uuid

import numpy as np
from PIL import Image

from experiment import ROOT, save
from observations import Live, FrameContinuity
from policy_stream import HZ, NS, REPLAN, STATE_NS, PAIR_NS, Timeline, input_timing
from registry import ROLES
from site_config import RIGHT_PULL_REVISION


@contextmanager
def mjpeg_video(path):
    # libjpeg-turbo encodes RGB directly. FFmpeg only wraps those packets in AVI.
    cmd=["ffmpeg","-nostdin","-loglevel","error","-n","-f","image2pipe","-framerate",str(HZ),
         "-c:v","mjpeg","-probesize","32","-analyzeduration","0","-i","pipe:0","-c:v","copy",str(path)]
    proc=subprocess.Popen(cmd,stdin=subprocess.PIPE,bufsize=0)
    os.set_blocking(proc.stdin.fileno(),False)
    try:
        def send(rgb):
            with io.BytesIO() as buf:
                Image.fromarray(rgb).save(buf,"JPEG",quality=90)
                data=memoryview(buf.getvalue())
            deadline=time.monotonic()+16/HZ
            while data:
                left=deadline-time.monotonic()
                if left<=0 or not select.select([],[proc.stdin],[],left)[1]:
                    raise RuntimeError(path.name+" 视频写入超时")
                n=os.write(proc.stdin.fileno(),data)
                if n<=0:raise RuntimeError("视频管道失效")
                data=data[n:]
        yield send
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
        self.video_ready=threading.Event()
        self.video_count=0
        self.inference_started=None
        self.threads=[]
        self.timing_rows=[]
        self.timing_boot=None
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
        previous=None
        continuity=FrameContinuity()
        with source as stream:
            while not self.stop.is_set():
                try:
                    sample=stream.sample(policy=True)
                finally:
                    self.rejected_joint_samples=getattr(stream,"rejected_joint_samples",0)
                    self.rejected_pair_samples=getattr(stream,"rejected_pair_samples",0)
                if self.v6:
                    if self.rejected_joint_samples or self.rejected_pair_samples:
                        raise ValueError("运行期间丢弃了未配对的传感输入")
                    if set(sample["seq"])!=set(ROLES) or (previous and any(sample["seq"][r]!=previous[r]+1 for r in ROLES)):
                        raise ValueError("运行中相机缺帧或倒退")
                    continuity.update(sample)
                    previous=sample["seq"].copy()
                sample["frame"]=self.frames
                try:self.video.put_nowait(sample)
                except queue.Full:raise ValueError("视频写入落后，记录已中断") from None
                self.human_frames+=int("human" in sample)
                self.frames+=1
                with self.lock:self.sample=sample

    def write_video(self,done):
        with ExitStack() as files:
            # Pay process startup and codec import before starting acquisition.
            Image.fromarray(np.zeros((480,640,3),np.uint8)).save(io.BytesIO(),"JPEG",quality=90)
            subprocess.run(["ffmpeg","-version"],stdout=subprocess.DEVNULL,check=True,timeout=5)
            videos={r:files.enter_context(mjpeg_video(self.path/(r+".avi"))) for r in ROLES}
            self.video_ready.set()
            while not done.is_set() or not self.video.empty():
                try:s=self.video.get(timeout=.05)
                except queue.Empty:continue
                for role,send in videos.items():
                    send(s["images"][role])
                self.video_count+=1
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
            next_plan=0 if self.v6 else time.monotonic()+self.replan/HZ
            begin_ns=time.monotonic_ns()
            self.inference_started=time.monotonic()
            chunk,ms=self.model.predict(s["state"],s["images"])
            if self.v6 and (not 0<=ms<100 or time.monotonic()-self.inference_started>=.1):
                raise ValueError("推理看门狗超时")
            if self.timing_boot:
                self.timing_rows.append(dict(seq=s["seq"],camera_device_us=s["camera_device_us"],
                    state_age_ms=age/1e6,camera_joint_gap_ms=gap/1e6,begin_ns=begin_ns,
                    predict_ms=max(ms,(time.monotonic_ns()-begin_ns)/1e6),
                    output_age_ms=(time.time_ns()-s["oldest_ns"])/1e6))
            self.inference_started=None
            stamp=min(s["state_ns"])
            self.predictions+=1
            self.record("chunks.jsonl",dict(block=self.predictions,frame=s["frame"],state_ns=stamp,
                state=s["state"],human=s.get("human"),action_ns=s.get("action_ns"),state_age_ms=age/1e6,
                camera_age_ms={r:(now-v)/1e6 for r,v in s["camera_ns"].items()},inference_ms=ms,
                finished_ns=time.time_ns(),actions=chunk.tolist()))
            with self.lock:self.plan=(self.predictions,stamp,chunk,min(s["camera_ns"].values()))

    def run(self,notify):
        motion=self.motion
        self.v6=bool((motion and motion.limits.get('_v6')) or
                     (self.phase=='shadow' and self.model.release.id==RIGHT_PULL_REVISION))
        if self.v6 and self.reader_binary is not None:
            raise ValueError('右拉计时、影子和执行必须使用同一路传感输入')
        self.replan=1 if self.v6 else REPLAN
        if self.v6 and not motion and hasattr(self.model,"graph_digest") and hasattr(self.model,"golden_max_error"):
            try:self.timing_boot=Path("/proc/sys/kernel/random/boot_id").read_text().strip()
            except OSError:pass  # A shadow recording does not require commissioning.
        if (self.phase=="shadow")!=(motion is None):raise ValueError("策略执行方式与记录模式不符")
        if not 0<self.seconds<={"shadow":120,"empty":40,"loaded":40}[self.phase]:
            raise ValueError("试验时长超限")
        self.path.mkdir(parents=True,exist_ok=False)
        save(self.path/"run.json",dict(phase=self.phase,series=self.series,revision=self.model.release.id,
             started_ns=time.time_ns(),duration_s=self.seconds,model=self.model.name,
             graph=getattr(self.model,"graph_digest",None),hz=HZ,replan_steps=self.replan,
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
            if not self.video_ready.wait(5) or self.stop.is_set():
                raise RuntimeError(self.fault or "录制服务未就绪")
            ready_end=due=time.monotonic()
            ready_end+=5
            self.background(self.capture)
            self.background(self.predict)
            notify("recording",path=str(self.path),phase=self.phase)
            while not self.stop.is_set():
                now=time.monotonic()
                if deadline is not None and now>=deadline:break
                with self.lock:s,plan=self.sample,self.plan
                wall=time.time_ns()
                pending=self.inference_started
                if self.v6 and pending is not None and now-pending>=.1:
                    raise ValueError("推理中断，停止复用旧动作块")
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
                if self.v6 and not 0<=wall-min(plan[1],plan[3])<100_000_000:
                    raise ValueError("预测使用的原图或关节样本已超时")
                if plan[0]!=seen:
                    seam=timeline.replace(plan[1],plan[2],wall,motion.seam if motion else None)
                    seen=plan[0]
                # A blended older plan could outlive the v6 source lease.
                # Keep overlap checks; limit every newly selected step in the writer.
                index,target=timeline.target(wall,blend=not self.v6)
                if not motion and deadline is None:
                    deadline=now+self.seconds
                    notify("shadow_ready",path=str(self.path))
                row=dict(wall_ns=wall,frame=s["frame"],block=seen,index=index,state=s["state"],
                         human=s.get("human"),state_age_ms=age/1e6,pair_gap_ms=gap/1e6,
                         tick_gap_ms=gap_ms,plan_age_ms=(wall-plan[1])/1e6,plan_image_age_ms=(wall-plan[3])/1e6,seam=seam,right_target=target.tolist(),issued=None)
                if motion and seen>=2:
                    response=motion.tick(s,target,plan,notify)
                    if response.get("issued") is not None:
                        self.issued_steps+=1
                        if "drive" in response:
                            row["transfer"]=response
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
            for t in self.threads[1:]:
                t.join(4)
                if t.is_alive():self.fault="传感器或推理线程未退出，禁止继续"

            video_done.set()
            for t in self.threads[:1]:
                t.join(10)
                if t.is_alive():self.fault="视频线程退出超时"
            if self.video_count!=self.frames:
                self.fault=self.fault or "三路视频帧数不完整"
            if not self.ticks and not self.fault and status!="fault":
                self.fault="未取得有效预测步，未形成试验记录"
            if self.fault:status,reason="fault",self.fault
            result=dict(video_count=self.video_count,max_tick_gap_ms=max_tick_gap_ms,phase=self.phase,issued_steps=self.issued_steps,takeover_attempted=self.takeover_attempted,status=status,reason=reason,frames=self.frames,predictions=self.predictions,
                        ticks=self.ticks,human_frames=self.human_frames,stale_ticks=self.stale_ticks,
                        rejected_joint_samples=self.rejected_joint_samples,rejected_pair_samples=self.rejected_pair_samples,
                        path=str(self.path),ended_ns=time.time_ns())
            save(self.path/"end.json",result)
        return result
