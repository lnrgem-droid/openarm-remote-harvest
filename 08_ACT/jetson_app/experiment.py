"""Evaluate a shadow recording or keep a prospective ledger of external physical trials."""
import argparse
from collections import Counter
import fcntl
import json
import math
import os
from pathlib import Path
import time
import uuid

ROOT=Path.home()/"openarm-act-eval"/"trials"
OUTCOMES=("成功","没夹住","打滑","拉不动","碰撞","人为停止","保护停止","其他失败")


def save(path,value):
    tmp=path.with_name(path.name+"."+uuid.uuid4().hex+".tmp")
    try:
        tmp.write_text(json.dumps(value,ensure_ascii=False,allow_nan=False,indent=2)+"\n")
        os.replace(tmp,path)
    finally:
        tmp.unlink(missing_ok=True)


def begin(root,revision,series,criterion,condition):
    if not all(s.strip() for s in (revision,series,criterion,condition)):
        raise ValueError("需填写版本、组别、本组成功标准和本次工况")
    path=root/uuid.uuid4().hex
    path.mkdir(parents=True)
    save(path/"attempt.json",dict(revision=revision,series=series,criterion=criterion,
         condition=condition,source="外部已验收策略的人工登记",started_ns=time.time_ns()))
    return path


def label(directory,outcome,note):
    if outcome not in OUTCOMES or not note.strip():raise ValueError("请选择结果并填写证据文件与观察依据")
    if not (directory/"attempt.json").is_file():raise ValueError("仅可标注已登记的带棒模型试验")
    attempt=json.loads((directory/"attempt.json").read_text())
    if outcome=="成功" and attempt.get("source")=="连续策略实际接管尝试":
        end=json.loads((directory/"end.json").read_text())
        if end["status"]=="fault" or end.get("issued_steps",0)<1:
            raise ValueError("保护中止或无有效下发的试次不能标成功")
    with (directory/"annotation.lock").open("a") as lock:
        fcntl.flock(lock,fcntl.LOCK_EX)
        if (directory/"outcome.json").exists():raise ValueError("已有结果标注")
        save(directory/"outcome.json",dict(outcome=outcome,note=note,marked_ns=time.time_ns()))


def summary(root,revision,series):
    counts=Counter()
    criteria=set()
    for path in sorted(root.glob("*/attempt.json")):
        meta=json.loads(path.read_text())
        if (meta["revision"],meta["series"])!=(revision,series):continue
        criteria.add(meta["criterion"])
        result=path.with_name("outcome.json")
        counts[json.loads(result.read_text())["outcome"] if result.exists() else "待标注"]+=1
    if len(criteria)>1:raise ValueError("同组存在不同成功标准，请逐条复核，不能合并")
    n=sum(counts.values())
    ok=counts["成功"]
    interval=None
    if n and not counts["待标注"]:
        p=ok/n
        z=1.95996398454
        center=(p+z*z/(2*n))/(1+z*z/n)
        radius=z*math.sqrt(p*(1-p)/n+z*z/(4*n*n))/(1+z*z/n)
        interval=[max(0.,center-radius),min(1.,center+radius)]
    return dict(revision=revision,series=series,criterion=next(iter(criteria),None),
                started=n,success=ok,counts=dict(counts),success_rate=ok/n if interval else None,wilson95=interval)


def score_shadow(path,grasp):
    from horizon import HorizonScore
    import numpy as np
    meta=json.loads((path/"run.json").read_text())
    end=json.loads((path/"end.json").read_text())
    if meta["phase"]!="shadow":raise ValueError("请选择影子记录目录")
    score=HorizonScore(grasp)
    with (path/"chunks.jsonl").open() as chunks,(path/"frames.jsonl").open() as frames:
        pending=iter(map(json.loads,chunks))
        block=next(pending,None)
        last_action=0
        for s in map(json.loads,frames):
            chunk=None
            if block and block["frame"]==s["frame"]:
                chunk=np.asarray(block["actions"])
                block=next(pending,None)
            stamp=min(s["state_ns"])
            action=(s.get("action_ns") or [0,0])[-1]
            valid=("human" in s and action>last_action and abs(action-stamp)<=100_000_000)
            last_action=max(last_action,action)
            score.add(dict(index=s["frame"],joint_ns=stamp,human=s.get("human"),scored=valid),chunk)
        if block is not None:raise ValueError("预测块对应的图像记录缺失")
    seams=[]
    times=[]
    with (path/"ticks.jsonl").open() as ticks:
        for row in map(json.loads,ticks):
            times.append(row["wall_ns"])
            if row["seam"] is not None:seams.append(row["seam"])
    gap_ms=end.get("max_tick_gap_ms")
    if gap_ms is None and len(times)>1:
        gap_ms=float(np.max(np.diff(times))/1e6)
    return dict(revision=meta["revision"],recording=end,horizon=score.result(),
                seam_p99=np.percentile(seams,99,axis=0).tolist() if seams else None,
                seam_count=len(seams),max_tick_gap_ms=gap_ms,
                observed_tick_overrun_s=max(0.,gap_ms/1000-1/30) if gap_ms is not None else None,
                seam_p99_times_1_5=(1.5*np.percentile(seams,99,axis=0)).tolist() if seams else None)


if __name__=="__main__":
    cli=argparse.ArgumentParser()
    sub=cli.add_subparsers(dest="op",required=True)
    a=sub.add_parser("begin")
    for k in ("revision","series","criterion","condition"):a.add_argument(k)
    a.add_argument("--root",type=Path,default=ROOT)
    a=sub.add_parser("label")
    a.add_argument("run",type=Path)
    a.add_argument("outcome",choices=OUTCOMES)
    a.add_argument("note")
    a=sub.add_parser("summary")
    a.add_argument("revision")
    a.add_argument("series")
    a.add_argument("--root",type=Path,default=ROOT)
    a=sub.add_parser("shadow")
    a.add_argument("run",type=Path)
    a.add_argument("--grasp-frame",type=int)
    args=cli.parse_args()
    if args.op=="begin":print(begin(args.root,args.revision,args.series,args.criterion,args.condition))
    elif args.op=="label":label(args.run,args.outcome,args.note)
    else:
        report=score_shadow(args.run,args.grasp_frame) if args.op=="shadow" else summary(args.root,args.revision,args.series)
        print(json.dumps(report,ensure_ascii=False,indent=2))
