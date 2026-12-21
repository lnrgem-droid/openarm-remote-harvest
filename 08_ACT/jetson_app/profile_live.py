"""Read-only 30 Hz qualification on real observations. Never imports motor control."""
import argparse
import json
from pathlib import Path
import time

import numpy as np

from model import GpuPredictor
from observations import Live
from policy_stream import input_timing, PAIR_NS, STATE_NS
from registry import LIBRARY, ROLES, graph_path, open_release, sha256


def profile(revision, graphdir, count=300, *, direct_reader=None):
    report=dict(revision=revision,source="live",requested=count,frames=0,passed=False,
                boot_id=Path("/proc/sys/kernel/random/boot_id").read_text().strip(),
                measured_unix_s=time.time())
    metrics={k:[] for k in ("capture_ms","input_age_ms","predict_ms","output_age_ms","jitter_ms","state_age_ms","camera_joint_gap_ms")}
    camera_age={role:[] for role in ROLES}
    camera_span=[]
    oldest_sources={}
    sequence_gaps={role:0 for role in ROLES}
    first_sample_ns=last_sample_ns=last_sequence=None
    model=None
    stream=None
    try:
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
            for _ in range(count):
                t=time.monotonic()
                s=live.sample(policy=True)
                sampled_ns=time.time_ns()
                if last_sequence is None:
                    first_sample_ns=time.monotonic_ns()
                else:
                    for role in ROLES:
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
                age=(time.time_ns()-s["oldest_ns"])/1e6
                metrics["capture_ms"].append((sampled-t)*1000)
                metrics["input_age_ms"].append(s["observed_ms"])
                metrics["predict_ms"].append(ms)
                metrics["output_age_ms"].append(age)
                if last is not None:
                    metrics["jitter_ms"].append(abs(t-last-1/30)*1000)
                last=t
                report["frames"]+=1
                time.sleep(max(0,t+1/30-time.monotonic()))
        report["passed"]=count>=300 and all(0<=a<=1000/30 for a in metrics["output_age_ms"])
    except ConnectionRefusedError:
        report["reason"]="Jetson 关节桥未监听 127.0.0.1:9000，无法读取双臂反馈"
    except Exception as exc:
        report["reason"]=f"{type(exc).__name__}: {exc}"
    finally:
        if model is not None:model.close()
        if stream is not None:report["rejected_input_samples"]=stream.rejected_input_samples
    report["policy_inputs_passed"]=(report["frames"]==count and count>=300 and
        max(metrics["state_age_ms"])<=STATE_NS/1e6 and max(metrics["camera_joint_gap_ms"])<=PAIR_NS/1e6
        and float(np.percentile(metrics["predict_ms"],95))<=100)
    report["over_period_frames"]=sum(a>1000/30 for a in metrics["output_age_ms"])
    report["metrics"]={k:dict(p95=float(np.percentile(v,95)),max=max(v)) for k,v in metrics.items() if v}
    if report["frames"]>1:
        report["observed_hz"]=(report["frames"]-1)*1e9/(last_sample_ns-first_sample_ns)
        report["camera_sequence_gaps"]=sequence_gaps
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
    cli.add_argument("--samples",type=int,default=300)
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
    raise SystemExit(0 if r["passed"] or a.boost_diagnostic else 1)
