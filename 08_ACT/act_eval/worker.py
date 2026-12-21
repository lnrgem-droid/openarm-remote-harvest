"""Single-model Jetson worker. A live SSH connection owns one volatile session."""
import argparse
import base64
from contextlib import redirect_stdout
from dataclasses import asdict
import fcntl
import io
import json
from pathlib import Path
import subprocess
import sys
import tempfile
import threading
import time

import numpy as np
from PIL import Image

from interlock import Session
from jog import OneShot
from geometry import nominal_path
from horizon import HorizonScore
from policy_trial import Trial
from policy_motion import PolicyMotion, start_offsets_deg
from model import GpuPredictor, Predictor
from prediction_watch import PredictionWatch, compare
from site_config import Commission, empty_guard, RIGHT_PULL_REVISION, EMPTY_GUARD
from registry import graph_path, sha256
from observations import Live, episode
from registry import LIBRARY, MAX_BYTES, ROLES, catalog, install, open_release

OUT=sys.stdout
AUDIT=None
READ_ONLY_SESSION_PROTOCOL = 1
OUTPUT_LOCK=threading.Lock()


def emit(kind, **fields):
    event=dict(type=kind,jetson_ns=time.time_ns(),**fields)
    with OUTPUT_LOCK:
        publish(event)


def publish(event):
    if AUDIT is not None:
        record={k:v for k,v in event.items() if k!="images"}
        print(json.dumps(record,ensure_ascii=False,allow_nan=False),file=AUDIT,flush=True)
    print(json.dumps(event,ensure_ascii=False,allow_nan=False),file=OUT,flush=True)


def thumbnails(images):
    result={}
    for role,rgb in images.items():
        im=Image.fromarray(rgb)
        im.thumbnail((224,168))
        buf=io.BytesIO()
        im.save(buf,format="JPEG",quality=77)
        result[role]=base64.b64encode(buf.getvalue()).decode()
    return result


def checked(key,mode):
    import torch
    device="cuda" if torch.cuda.is_available() else "cpu"
    release=open_release(key)
    graph=graph_path(LIBRARY.parent/"graphs",release.id)
    if graph.exists():
        metadata=json.loads(graph.with_suffix(".json").read_text())
        if metadata["revision"]!=release.id or sha256(graph)!=metadata["graph_sha256"]:
            raise ValueError("GPU 图校验失败，请重新导出此模型版本")
        m=GpuPredictor(release,graph,metadata["provider"],metadata.get("gpu_io","default"))
        m.graph_digest=metadata["graph_sha256"]
    else:
        m=Predictor(release,device)
    emit("start",mode=mode,device=m.device,models=[release.name],revision=key,manifest=release.manifest)
    try:
        c=m.check()
        m.golden_max_error=max(c["errors"])
        if not c["passed"]:raise ValueError("golden 最大误差超限")
    except BaseException:
        if hasattr(m,"close"):m.close()
        raise
    steps=c.pop("first_steps")
    emit("check",**c)
    if mode in ("select","check"):
        with np.load(release.golden,allow_pickle=False) as z:
            zstate=z["state"][0].copy()
            for i,step in enumerate(steps):
                emit("row",index=int(z["frame_index"][i]),episode=int(z["episode_index"][i]),
                     state=z["state"][i].tolist(),human=z["recorded_action_chunk"][i,0].tolist(),
                     pred={m.name:step},images=thumbnails({r:z[r][i] for r in ROLES}),
                     warnings=["训练集 golden 样本"],rejected=[])
        emit_nominal(zstate,steps[0][8:15])
    return m


def emit_nominal(state,goal):
    try:
        emit("path",path=nominal_path(state,goal))
    except ValueError as exc:
        emit("path_error",reason=str(exc))


def stage_target(session,guard):
    m=session.active
    if m is None:
        raise ValueError("请先选择模型并等候 golden 自检完成")
    guard.ready()
    guard.require_locked()
    limits=Commission().limits(m.release.id)
    emit("start",mode="stage",device=m.device,models=[m.name],revision=m.release.id)
    if (not isinstance(m,GpuPredictor) or m.graph_digest!=limits["live_report"]["graph_sha256"]
            or m.provider!=limits["live_report"]["provider"]
            or m.gpu_io!=limits["live_report"].get("gpu_io","default")):
        raise ValueError("当前推理环境和现场验收记录不一致")
    watch=PredictionWatch(m,guard.site.evidence,limits)
    guard.watch=watch
    sample,chunk=watch.start()
    emit("candidate",revision=m.release.id,generation=session.generation,start=sample["state"],
         raw=chunk[0].tolist(),oldest_ns=sample["oldest_ns"],overlap_delta_rad=sample["overlap_delta_rad"])
    t=guard.stage(session,sample,chunk)
    emit("target",**asdict(t),start_offsets_deg=start_offsets_deg(t.start,m.release.reference),
         remaining_ms=max(0,(t.expires-time.monotonic())*1000))
    return {}


def preview(session,count=4):
    m=session.active
    if m is None:raise ValueError("请先选择模型并完成自检")
    emit("start",mode="preview",device=m.device,models=[m.name],revision=m.release.id)
    session.previous_prediction=None
    with Live() as live:
        return observed_preview(session,live,count)


def observed_preview(session,live,count):
    m=session.active
    metrics={k:[] for k in ("observed_ms","prediction_age_ms","inference_ms","cycle_jitter_ms")}
    last=None
    for i in range(count):
        sample=live.sample()
        t=time.monotonic()
        if last is not None:
            metrics["cycle_jitter_ms"].append(abs(1000*(t-last)-1000/30))
        last=t
        images=sample.pop("images")
        chunk,ms=m.predict(sample["state"],images)
        session.previous_prediction=compare(session.previous_prediction,sample,chunk)
        age=(time.time_ns()-sample["oldest_ns"])/1e6
        for key,value in (("inference_ms",ms),("prediction_age_ms",age),("observed_ms",sample["observed_ms"])):
            metrics[key].append(value)
        emit("row",index=i,**sample,pred={m.name:chunk[0].tolist()},images=thumbnails(images),
             inference_ms=ms,prediction_age_ms=age,rejected=[],warnings=["预测已超出训练周期"] if age>1000/30 else [])
        if i==0:emit_nominal(sample["state"],chunk[0,8:15])
    return {k:dict(p95=float(np.percentile(v,95)),max=max(v)) for k,v in metrics.items() if v}


def replay(key,path,stride,grasp_frame=None):
    m=checked(key,"replay")
    try:
        return replay_rows(m,path,stride,grasp_frame)
    finally:
        if hasattr(m,"close"):m.close()


def replay_rows(m,path,stride,grasp_frame=None):
    horizon=HorizonScore(grasp_frame)
    errors=[]
    predicted=0
    for i,row in enumerate(episode(Path(path))):
        images=row.pop("images")
        pred={}
        chunk=None
        if not row["rejected"] and (not i%stride or i==grasp_frame):
            chunk,_=m.predict(row["state"],images)
            pred[m.name]=chunk[0].tolist()
            predicted+=1
            if row["scored"]:
                errors.append(abs(chunk[0,8:]-np.array(row["human"])[8:]))
        horizon.add(row,chunk)
        if chunk is not None or row["warnings"] or row["rejected"]:
            emit("row",**row,pred=pred,images=thumbnails(images))
    if not predicted:
        raise ValueError("无可推理的同步帧")
    e=np.asarray(errors)
    scores={m.name:dict(frames=len(e),joints_mae_rad=float(e[:,:7].mean()),gripper_mae=float(e[:,7].mean()))} if len(e) else {}
    return dict(rows=i+1,predicted=predicted,metrics=scores,stride=stride,horizon=horizon.result(),episode_path=str(path))


def serve():
    global AUDIT
    LIBRARY.mkdir(exist_ok=True,parents=True)
    with (LIBRARY.parent/"session.lock").open("a") as lock:
        try:
            fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
        except BlockingIOError:
            raise ValueError("另一个验证窗口持有 Jetson 会话，请先关闭该窗口")
        # Model-only requests never start the owner process, even on error or EOF.
        session=Session()
        guard=None

        def writer():
            nonlocal guard
            if guard is None:
                guard=OneShot()
            return guard

        def verify_stop():
            guard.require_locked()
            evidence=guard.site.call("rest")
            guard.stop_pending=False
            return evidence

        logdir=LIBRARY.parent/"logs"
        logdir.mkdir(exist_ok=True)
        AUDIT=(logdir/(session.generation+".jsonl")).open("x",encoding="utf-8")
        recorder=record_thread=None

        def record(trial):
            trial_op="policy" if trial.motion else "shadow"
            try:
                result=trial.run(emit)
                extra={}
                if not trial.motion and trial.timing_boot:
                    from profile_live import shadow_timing
                    extra["timing"]=shadow_timing(trial,result)
                if trial.motion and trial.takeover_attempted:
                    guard.stop_pending=True
                    try:extra["stopped"]=verify_stop()
                    except Exception as exc:extra["stop_unknown"]=str(exc)
                emit("done",op=trial_op,active=trial.model.release.id,trial=result,**extra)
            except Exception as exc:
                failure={}
                if trial.motion and trial.takeover_attempted:
                    guard.stop_pending=True
                    try:failure["stopped"]=verify_stop()
                    except Exception as stop_error:failure["stop_unknown"]=str(stop_error)
                emit("error",op=trial_op,reason=str(exc),active=trial.model.release.id,**failure)

        try:
            emit("connected",models=catalog(),blockers=[],writer_checked=False)
            for line in sys.stdin:
                op="解析请求"
                try:
                    req=json.loads(line)
                    op=req["op"]
                    if record_thread and record_thread.is_alive():
                        if recorder.motion:
                            if op in ("policy_stop","release"):
                                recorder.motion.close()
                                continue
                            if op in ("policy_press","policy_beat"):
                                try:
                                    challenge=recorder.motion.gesture(op,req["token"],req.get("challenge"))
                                    emit("policy_challenge",challenge=challenge,token=req["token"])
                                except Exception as exc:
                                    recorder.fault=str(exc)
                                    recorder.stop.set()
                                continue
                            recorder.fault="运行中收到其他操作，策略已撤销"
                            recorder.stop.set()
                        if op=="shadow_stop":
                            recorder.stop.set()
                            continue
                        emit("error",op=op,reason="正在执行试验，请先结束并等待记录保存")
                        continue
                    if op in ("shadow_stop","policy_beat","policy_press","policy_stop"):continue
                    if record_thread:
                        record_thread.join()
                        record_thread=None
                    with OUTPUT_LOCK:
                        print(json.dumps(dict(type="request",jetson_ns=time.time_ns(),generation=session.generation,
                              active=session.active.release.id if session.active else None,request=req),
                              ensure_ascii=False),file=AUDIT,flush=True)
                    extra={}
                    if guard is not None and op not in ("press","beat","release"):
                        if guard.held or guard.running is not None or guard.target or guard.watch:
                            # Cancel any outstanding *motion* before allowing a mode switch.
                            guard.release()
                            raise ValueError("已撤销上次点动，请松开使能后重试")
                    if op=="list":
                        extra["models"]=catalog()
                    elif op=="check":
                        checked_model=checked(req["id"],"check")
                        if hasattr(checked_model,"close"):checked_model.close()
                    elif op in ("timing","timing_boost","timing_sensors"):
                        from profile_live import profile
                        emit("start",mode="timing",revision=req["id"])
                        if op in ("timing_boost","timing_sensors"):
                            command=["bash",str(Path(__file__).with_name("gpu_timing.sh")),sys.executable,req["id"]]
                            if op=="timing_sensors":
                                command.append("--direct-sensors")
                            run=subprocess.run(command,capture_output=True,text=True)
                            if run.returncode:
                                raise ValueError("GPU 加速测试未完成："+run.stderr[-500:])
                            extra["timing"]=json.loads(run.stdout)
                        else:
                            extra["timing"]=profile(req["id"], LIBRARY.parent/"graphs",300 if req.get("long") is True else None,active=session.active)
                    elif op=="shadow_score":
                        from experiment import score_shadow
                        extra=score_shadow(Path(req["path"]),req.get("grasp_frame"))
                        emit("start",mode=op,revision=extra["revision"])
                    elif op in ("shadow","policy"):
                        if session.active is None:raise ValueError("请先选择模型")
                        phase="shadow"
                        if op=="policy":
                            phase=req.get("phase")
                            if req.get("confirmed") is not True or phase not in ("empty","loaded"):
                                raise ValueError("请确认本次阶段及双人现场准备")
                            if req.get("empty_guard")!=empty_guard(session.active.release.id,phase):
                                raise ValueError("控制台尚未确认本次空载限动版本")
                            writer().ready()
                            guard.require_locked()
                        session.active.policy.reset()
                        reader_binary=None
                        if phase=="shadow" and session.active.release.id!=RIGHT_PULL_REVISION:
                            build=Path(__file__).with_name("sensor_reader")/"build.sh"
                            reader_binary=subprocess.check_output(["bash",str(build)],text=True,timeout=60).strip()
                        recorder=Trial(session.active,phase,int(req.get("seconds",90)),
                                       str(req.get("series","shadow")),reader_binary=reader_binary)
                        if op=="policy":
                            recorder.motion=PolicyMotion(recorder,guard.site,req.get("criterion",""),req.get("condition",""))
                        emit("start",mode=op,phase=phase,revision=session.active.release.id,models=[session.active.name])
                        record_thread=threading.Thread(target=record,args=(recorder,))
                        record_thread.start()
                        continue
                    elif op=="select":
                        session.select(lambda:checked(req["id"],"select"),
                                       prediction_only=req["id"]==RIGHT_PULL_REVISION)
                        extra["prediction_only"]=True
                    elif op=="preview":
                        extra["timing_ms"]=preview(session)
                    elif op=="stage":
                        if session.active is None or req.get("empty_confirmed") is not True:
                            raise ValueError("请选择模型并完成两人空载确认")
                        extra["timing_ms"]=stage_target(session,writer())
                    elif op=="replay":
                        stride=int(req.get("stride",1))
                        if stride<1:raise ValueError("帧间隔必须为正数")
                        if session.active and session.active.release.id==req["id"]:
                            m=session.active
                            m.policy.reset()
                            emit("start",mode="replay",device=m.device,models=[m.name],revision=m.release.id)
                            extra=replay_rows(m,req["episode"],stride,req.get("grasp_frame"))
                            m.policy.reset()
                        else:
                            extra=replay(req["id"],req["episode"],stride,req.get("grasp_frame"))
                    elif op in ("press","beat","release") and guard is None:
                        raise ValueError("没有待处理的运动会话")
                    elif op=="press":
                        extra["challenge"]=guard.press(session,req["token"])
                    elif op=="beat":
                        extra["challenge"]=guard.heartbeat(req["token"],req["challenge"])
                    elif op=="handback":
                        writer().ready()
                        guard.release()
                        guard.site.call("handback")
                    elif op=="release":
                        guard.release()
                        if guard.stop_pending:
                            try:extra["stopped"]=verify_stop()
                            except Exception as exc:extra["stop_unknown"]=str(exc)
                    else:
                        raise ValueError("未知操作")
                    emit("done",op=op,active=session.active.release.id if session.active else None,**extra)
                except Exception as exc:
                    if record_thread and record_thread.is_alive():
                        recorder.fault=str(exc)
                        recorder.stop.set()
                        if recorder.motion:recorder.motion.close()
                    elif op in ("select","check","replay"):
                        session.invalidate()
                    elif guard is not None and op in ("stage","policy","press","beat","handback","release"):
                        guard.cancel()
                    elif guard is not None and (guard.held or guard.target or guard.watch):
                        guard.release()
                    emit("error",op=op,reason=f"{type(exc).__name__}: {exc}",
                         active=session.active.release.id if session.active else None)
        finally:
            if record_thread:
                recorder.stop.set()
                record_thread.join()
            try:session.invalidate()
            finally:
                if guard is not None:
                    try:guard.release()
                    finally:guard.site.close()
                AUDIT.close()
                AUDIT=None


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument("mode",choices=["serve","import","list","check"])
    parser.add_argument("--id")
    args=parser.parse_args()
    if args.mode=="import":
        with tempfile.TemporaryFile() as archive:
            while chunk:=sys.stdin.buffer.read(1<<20):
                archive.write(chunk)
                if archive.tell()>MAX_BYTES:raise ValueError("ZIP 超过导入上限")
            archive.seek(0)
            emit("imported",**install(archive))
    elif args.mode=="serve":
        serve()
    elif args.mode=="list":
        emit("catalog",models=catalog())
    else:
        if not args.id:raise ValueError("请选择模型版本")
        m=checked(args.id,"check")
        if hasattr(m,"close"):m.close()
        emit("done",op="check")


if __name__=="__main__":
    try:
        with redirect_stdout(sys.stderr):
            main()
    except Exception as exc:
        emit("error",reason=f"{type(exc).__name__}: {exc}")
        sys.exit(1)
