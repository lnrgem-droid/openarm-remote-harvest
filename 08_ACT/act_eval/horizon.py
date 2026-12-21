"""Score predictions against observed future commands on the training time grid."""
from collections import deque
import json
from pathlib import Path
import numpy as np
from geometry import Chain


class HorizonScore:
    def __init__(self, grasp_frame=None):
        self.pending=deque()
        self.total=np.zeros((100,8))
        self.count=np.zeros(100,dtype=int)
        self.complete=0
        self.previous=None
        self.grasp_frame=grasp_frame
        self.grasp=None

    def add(self,row,chunk):
        stamp=row["joint_ns"]
        if not row["scored"] or (self.previous is not None and not 0<stamp-self.previous<=50_000_000):
            self.pending.clear()
        self.previous=stamp
        if not row["scored"]:return
        if chunk is not None:self.pending.append([stamp,chunk[:,8:].copy(),-1,0])
        while self.pending and (stamp-self.pending[0][0])*30>=99.5e9:
            self.pending.popleft()
        human=np.asarray(row["human"])[8:]
        event=[]
        for item in self.pending:
            offset=int((stamp-item[0])*30/1e9+.5)
            if row["index"]==self.grasp_frame:event.append((offset,item[1][offset]))
            if offset==item[2]:continue
            self.total[offset]+=abs(item[1][offset]-human)
            self.count[offset]+=1
            item[2]=offset
            item[3]+=1
            if item[3]==100:self.complete+=1
        if event:
            spec=json.loads(Path(__file__).with_name("nominal_v10.json").read_text())
            chain=Chain(spec["right"])
            forecasts=[]
            for offset,target in event:
                error=abs(target-human)
                entry=dict(lead_steps=offset,joints_mae_rad=float(error[:7].mean()),
                           gripper_abs=float(error[7]),nominal_tcp_mm=None)
                try:
                    displacement=chain.points(target[:7])[-1]-chain.points(human[:7])[-1]
                    entry["nominal_tcp_mm"]=float(np.linalg.norm(displacement)*1000)
                except ValueError:pass
                forecasts.append(entry)
            nearest=min(forecasts,key=lambda item:item["lead_steps"])
            self.grasp=dict(frame=row["index"],**nearest,forecasts=forecasts)

    def result(self):
        pairs=int(self.count.sum())
        return dict(pairs=pairs,complete_chunks=self.complete,counts=self.count.tolist(),
                    joints_mae_rad=float(self.total[:,:7].sum()/(7*pairs)) if pairs else None,
                    gripper_mae=float(self.total[:,7].sum()/pairs) if pairs else None,
                    grasp_frame=self.grasp_frame,grasp=self.grasp)
