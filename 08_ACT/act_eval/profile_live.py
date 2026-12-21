"""Read-only 30 Hz qualification on real observations. Never imports motor control."""
import argparse
import json
from pathlib import Path
import time

import numpy as np

from model import GpuPredictor
from observations import Live, FrameContinuity
from site_config import RIGHT_PULL_REVISION, EMPTY_INTERVALS, covers_empty_segment
from policy_stream import input_timing, PAIR_NS, STATE_NS
from registry import LIBRARY, ROLES, graph_path, open_release, sha256


def shadow_timing(trial,result):
    """Reuse the actual inference stream. Never extract a best subwindow."""
    m=trial.model
    frames=trial.timing_rows
    n=len(frames)
    report=dict(revision=m.release.id,source="live",requested=n,frames=n,
                input_route="camera_dispatch_joint_bridge",motion_authorized=False,
                boot_id=trial.timing_boot,measured_unix_s=time.time(),
                graph_sha256=m.graph_digest,golden_max_error=m.golden_max_error,
                provider=m.provider,gpu_io=m.gpu_io,shadow_path=str(trial.path),
                rejected_input_samples=trial.rejected_joint_samples+trial.rejected_pair_samples,
                passed=False,policy_inputs_passed=False,continuous_v6=False,metrics={},
                over_period_frames=0)
    gaps=dict.fromkeys(ROLES,0)
    continuity=FrameContinuity()
    durations={k:[] for k in ("state_age_ms","camera_joint_gap_ms","predict_ms","output_age_ms","jitter_ms")}
    previous=None
    for row in frames:
        continuity.update(row,enforce=False)
        for k in durations:
            if k!="jitter_ms":durations[k].append(row[k])
        if previous:
            for role in ROLES:
                gaps[role]+=abs(row["seq"][role]-previous["seq"][role]-1)
            durations["jitter_ms"].append(abs((row["begin_ns"]-previous["begin_ns"])/1e6-1000/30))
        previous=row
    report.update(continuity.summary(),camera_sequence_gaps=gaps,
                  sample_span_ns=(frames[-1]["begin_ns"]-frames[0]["begin_ns"]) if frames else 0)
    report["metrics"]={k:dict(p95=float(np.percentile(v,95)),max=max(v)) for k,v in durations.items() if v}
    report["over_period_frames"]=sum(x>1000/30 for x in durations["output_age_ms"])
    if (result["status"]=="fault" or result["stale_ticks"] or result["issued_steps"]
            or result.get("max_tick_gap_ms",0)>=100):
        report["reason"]=result["reason"] if result["status"]=="fault" else "影子记录含超时、过期输入或执行步"
    elif n<=EMPTY_INTERVALS or not covers_empty_segment(report):
        report["reason"]="影子记录未连续覆盖 1 秒或不足 31 帧"
    elif any(b["begin_ns"]<=a["begin_ns"] for a,b in zip(frames,frames[1:])):
        report["reason"]="影子推理时间未递增"
    else:
        report["policy_inputs_passed"]=bool(max(durations["state_age_ms"])<=STATE_NS/1e6 and
            max(durations["camera_joint_gap_ms"])<=PAIR_NS/1e6 and max(durations["predict_ms"])<100)
        report["continuous_v6"]=bool(report["policy_inputs_passed"] and not any(gaps.values())
            and not any(continuity.discontinuities.values()) and not report["rejected_input_samples"]
            and min(durations["output_age_ms"])>=0 and max(durations["output_age_ms"])<100)
    return report


def profile(revision, graphdir, count=None, *, direct_reader=None, active=None):
    auto_short=count is None and revision==RIGHT_PULL_REVISION
    if count is None:
        count=EMPTY_INTERVALS+1 if revision==RIGHT_PULL_REVISION else 300
    if type(count) is not int or count<2:raise ValueError("缺少连续采样区间")
    report=dict(revision=revision,source="live",requested=count,frames=0,passed=False,motion_authorized=False,
                boot_id=Path("/proc/sys/kernel/random/boot_id").read_text().strip(),
                measured_unix_s=time.time())
    metrics={k:[] for k in ("capture_ms","input_age_ms","predict_ms","output_age_ms","jitter_ms","state_age_ms","camera_joint_gap_ms")}
    camera_age={role:[] for role in ROLES}
    camera_span=[]
    oldest_sources={}
    continuity=FrameContinuity()
    sequence_gaps={role:0 for role in ROLES}
    first_sample_ns=last_sample_ns=last_sequence=None
    model=None
    stream=None
    try:
        if (isinstance(active,GpuPredictor) and active.release.id==revision
                and hasattr(active,"golden_max_error")):
            model=active
            report.update(graph_sha256=model.graph_digest,provider=model.provider,
                          gpu_io=model.gpu_io,golden_max_error=model.golden_max_error)
        else:
            r=open_release(revision)
            graph=graph_path(graphdir,revision)
            meta=json.loads(graph.with_suffix(".json").read_text())
            report["graph_sha256"]=sha256(graph)
            report["provider"]=meta["provider"]
            if meta["graph_sha256"]!=report["graph_sha256"] or revision!=meta["revision"]:
                raise ValueError("GPU 图记录不匹配")
            report["gpu_io"]=meta.get("gpu_io","default")
            model=GpuPredictor(r,graph,meta["provider"], report["gpu_io"])
            check=model.check()
            report["golden_max_error"]=max(check["errors"])
            if not check["passed"]:raise ValueError("golden 未通过")
        if direct_reader is not None:
            from sensor_input import DirectSensors
            stream=DirectSensors(direct_reader)
            report["input_route"]="camera_threads_ros_joint_state"
        else:
            stream=Live()
            report["input_route"]="camera_dispatch_joint_bridge"
        with stream as live:
            last=None
            while report["frames"]<count:
                begin=time.monotonic()
                s=live.sample(policy=True)
                sampled_ns=time.time_ns()
                continuity.update(s,enforce=False)
                t=time.monotonic()
                if last_sequence is None:
                    first_sample_ns=time.monotonic_ns()
                else:
                    for role in ROLES:
                        if s["seq"][role]<=last_sequence[role]:
                            raise ValueError("相机重复或倒退")
                        sequence_gaps[role]+=s["seq"][role]-last_sequence[role]-1
                last_sequence=s["seq"]
                last_sample_ns=time.monotonic_ns()
                state_age,gap=input_timing(s,sampled_ns)
                stamps=s["camera_ns"]
                for role in ROLES:
                    camera_age[role].append((sampled_ns-stamps[role])/1e6)
                camera_span.append((max(stamps.values())-min(stamps.values()))/1e6)
                source=min({"joint":min(s["state_ns"]),**stamps}.items(),key=lambda pair:pair[1])[0]
                oldest_sources[source]=oldest_sources.get(source,0)+1
                metrics["state_age_ms"].append(state_age/1e6)
                metrics["camera_joint_gap_ms"].append(gap/1e6)
                sampled=time.monotonic()
                _,ms=model.predict(s["state"],s["images"])
                ms=max(ms,1000*(time.monotonic()-sampled))
                if not np.isfinite(ms) or ms<0:raise ValueError("无效推理时长")
                age=(time.time_ns()-s["oldest_ns"])/1e6
                metrics["capture_ms"].append((sampled-begin)*1000)
                metrics["input_age_ms"].append(s["observed_ms"])
                metrics["predict_ms"].append(ms)
                metrics["output_age_ms"].append(age)
                if last is not None:
                    metrics["jitter_ms"].append(abs(t-last-1/30)*1000)
                last=t
                report["frames"]+=1
                report["sample_span_ns"]=last_sample_ns-first_sample_ns
                # Rounding or a fast camera may leave 31 frames just shy of 1 s.
                # Continue the same take, retaining every frame and every fault.
                if (auto_short and report["frames"]==count and count<300
                        and not covers_empty_segment({**report,**continuity.summary()})
                        and not any(continuity.discontinuities.values()) and not any(sequence_gaps.values())):
                    count+=1
                    report["requested"]=count
                # Live.sample already waits for three new sequence numbers. Avoid
                # compounding its wait with a second camera period each cycle.
                if revision!=RIGHT_PULL_REVISION:
                    time.sleep(max(0,begin+1/30-time.monotonic()))
        report["passed"]=count>=300 and all(0<=a<=1000/30 for a in metrics["output_age_ms"])
    except ConnectionRefusedError:
        report["reason"]="Jetson 关节桥未监听 127.0.0.1:9000，无法读取双臂反馈"
    except Exception as exc:
        report["reason"]=f"{type(exc).__name__}: {exc}"
    finally:
        if model is not None and model is not active:model.close()
        if stream is not None:report["rejected_input_samples"]=stream.rejected_input_samples
    report["policy_inputs_passed"]=(report["frames"]==count and (count>EMPTY_INTERVALS if revision==RIGHT_PULL_REVISION else count>=300) and
        max(metrics["state_age_ms"])<=STATE_NS/1e6 and max(metrics["camera_joint_gap_ms"])<=PAIR_NS/1e6
        and (max(metrics["predict_ms"])<100 if revision==RIGHT_PULL_REVISION
             else float(np.percentile(metrics["predict_ms"],95))<=100))
    report["over_period_frames"]=sum(a>1000/30 for a in metrics["output_age_ms"])
    report["metrics"]={k:dict(p95=float(np.percentile(v,95)),max=max(v)) for k,v in metrics.items() if v}
    if report["frames"]>1:
        report["observed_hz"]=(report["frames"]-1)*1e9/(last_sample_ns-first_sample_ns)
        report["camera_sequence_gaps"]=sequence_gaps
    report.update(continuity.summary())
    report["continuous_v6"]=bool(report["policy_inputs_passed"] and not any(sequence_gaps.values())
        and (revision!=RIGHT_PULL_REVISION or covers_empty_segment(report))
        and not any(continuity.discontinuities.values()) and continuity.intervals==count-1
        and report.get("rejected_input_samples")==0 and not report.get("reason")
        and max(metrics["predict_ms"])<100 and min(metrics["output_age_ms"])>=0 and max(metrics["output_age_ms"])<100)
    if revision==RIGHT_PULL_REVISION and not covers_empty_segment(report) and not report.get("reason"):
        report["reason"]="本次采样未完整覆盖 1 秒"
    if camera_span:
        report["input_breakdown"]={
            "oldest_source_frames":oldest_sources,
            "already_over_period_frames":sum(v>1000/30 for v in metrics["input_age_ms"]),
            "camera_span_over_period_frames":sum(v>1000/30 for v in camera_span),
            "at_sample_ms":{r:dict(p95=float(np.percentile(v,95)),max=max(v)) for r,v in camera_age.items()},
            "camera_span_ms":dict(p95=float(np.percentile(camera_span,95)),max=max(camera_span))}
    return report


if __name__=="__main__":
    cli=argparse.ArgumentParser()
    cli.add_argument("revision")
    cli.add_argument("--graphs",type=Path,default=LIBRARY.parent/"graphs")
    cli.add_argument("--samples",type=int,help="可选长测帧数，例如 300")
    cli.add_argument("--boost-diagnostic",action="store_true",help="标注临时加速测量，仅用于延迟诊断")
    cli.add_argument("--direct-reader",type=Path,help="使用本机只读 ROS 订阅与三路独立相机发送口")
    a=cli.parse_args()
    if a.direct_reader and not a.boost_diagnostic:
        cli.error("直读路径仅用于加速诊断")
    r=profile(a.revision,a.graphs,a.samples,direct_reader=a.direct_reader)
    if a.boost_diagnostic:
        r["source"]="live_boost_diagnostic"
        r["gpu_min_hz"]=int(Path("/sys/class/devfreq/17000000.gpu/min_freq").read_text())
    print(json.dumps(r,ensure_ascii=False,indent=2))
    ok=r["continuous_v6"] if a.revision==RIGHT_PULL_REVISION else r["passed"]
    raise SystemExit(0 if ok or a.boost_diagnostic else 1)
