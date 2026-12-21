"""Measure full golden error and host-to-GPU round trips without robot access."""
import argparse
import json
import os
import time
from pathlib import Path

import numpy as np

from model import GpuPredictor
from registry import ROLES, open_release, sha256


def measure(revision, directory, count, paced=False, gpu_io="default"):
    if count<1:raise ValueError("样本数必须大于零")
    r = open_release(revision)
    graph = directory / (r.id+".onnx")
    provider=os.environ.get("OPENARM_ACT_GPU_PROVIDER","CUDAExecutionProvider")
    model = GpuPredictor(r, graph, provider,gpu_io)
    try:
        check = model.check()
        check.pop("first_steps")
        if not check["passed"]:
            return dict(revision=r.id,provider=provider,gpu_io=gpu_io,graph_sha256=sha256(graph),
                        golden=check,count=0,source="golden",reason="golden 未通过，未进行时序测试")
        samples = []
        repeat_error=0.0
        with np.load(r.golden, allow_pickle=False) as data:
            frames = {k:data[k] for k in ("state", *ROLES)}
            expected=data["expected_action_chunk"]
            for t in range(count):
                began=time.monotonic()
                i = t % 4
                chunk, ms = model.predict(frames["state"][i], {k:frames[k][i] for k in ROLES})
                repeat_error=max(repeat_error,float(np.max(np.abs(chunk-expected[i]))))
                if repeat_error>=0.005:
                    raise ValueError(f"重复推理第 {t+1} 帧与 golden 不符，最大误差 {repeat_error:.6g}")
                samples.append(ms)
                if paced:time.sleep(max(0,began+1/30-time.monotonic()))
        return dict(revision=r.id,provider=provider, gpu_io=gpu_io, graph_sha256=sha256(graph), golden=check, count=count,
                    inference_ms=dict(p95=float(np.percentile(samples,95)),max=max(samples)),
                    source="golden", period_ms=1000/30, paced_30hz=paced, repeated_max_error=repeat_error,
                    over_period_frames=sum(ms>1000/30 for ms in samples))
    finally:
        model.close()


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("revision")
    parser.add_argument("directory",type=Path)
    parser.add_argument("--samples",type=int,default=60)
    parser.add_argument("--paced",action="store_true",help="按 30 Hz 间隔提交固定输入")
    parser.add_argument("--registered",action="store_true",help="通过固定共享输入地址执行 TensorRT")
    args = parser.parse_args()
    report = measure(args.revision, args.directory, args.samples,args.paced,"registered" if args.registered else "default")
    print(json.dumps(report, ensure_ascii=False, indent=2))
    if not report["golden"]["passed"]:
        raise SystemExit(1)
