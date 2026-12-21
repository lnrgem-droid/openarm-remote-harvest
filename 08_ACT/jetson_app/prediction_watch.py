"""Monitor live predictions independently of the UI. A stale frame never renews the lease."""
import threading
import time
import numpy as np
from observations import Live


def compare(prev, sample, chunk):
    stamp=max(sample["state_ns"][8:])
    if prev is not None:
        dt=(stamp-prev[0])/1e9
        steps=round(30*dt)
        if 1<=steps<100 and 0<dt<=.1:
            # Check the whole overlapping horizon for all seven commanded axes.
            sample["overlap_delta_rad"]=np.max(abs(prev[1][steps:,8:15]-chunk[:-steps,8:15]),axis=0).tolist()
    return stamp,chunk


class PredictionWatch:
    def __init__(self,model,evidence,limits):
        self.model,self.evidence,self.limits=model,evidence,limits
        self.stop=threading.Event()
        self.ready=threading.Event()
        self.candidate=None
        self.error=None
        self.thread=threading.Thread(target=self.run,daemon=True)

    def run(self):
        prev=None
        try:
            with Live() as stream:
                while not self.stop.is_set():
                    t=time.monotonic()
                    s=stream.sample()
                    chunk,ms=self.model.predict(s["state"],s.pop("images"))
                    prev=compare(prev,s,chunk)
                    if not 0<=(time.time_ns()-s["oldest_ns"])/1e9<=1/30:
                        raise ValueError("相机、关节到模型输出的总年龄超过 33.3 ms")
                    if "overlap_delta_rad" in s:
                        if np.any(np.asarray(s["overlap_delta_rad"])>self.limits["prediction_jump_rad"]):
                            raise ValueError("连续预测的重叠动作超出本模型阈值")
                        with self.evidence.get_lock():
                            if self.stop.is_set():break
                            self.evidence[:]=[s["oldest_ns"]/1e9,*chunk[0,8:15]]
                        if self.candidate is None:
                            self.candidate=s,chunk
                            self.ready.set()
                    if self.stop.wait(max(0,t+1/30-time.monotonic())):break
        except Exception as exc:
            self.error=exc
        finally:
            self.evidence[0]=0
            self.ready.set()

    def start(self):
        self.thread.start()
        if not self.ready.wait(8):
            raise ValueError("等待连续新鲜预测超时")
        if self.error:raise self.error
        if self.candidate is None:raise ValueError("点动候选已撤销")
        return self.candidate

    def close(self):
        self.stop.set()
        self.evidence[0]=0
        self.thread.join(4)
        if self.thread.is_alive():
            raise ValueError("推理仍在退出，请关闭验证会话重新连接")
