"""CPU-only ACT recording replay. No robot interface or configuration writer."""
import argparse
from pathlib import Path
import hashlib
import json
import sys

APP = Path(__file__).resolve().parents[1]
PACK = Path.home() / "桌面/右拉ACT离线工作包"
REV = "14f960993fe901b820057d759c26d56f33467cf1f3502a62fa5f58abe7eaa935"
GRAPH = "10448dab4968ca6773eb3698aaefa2c231f753253bc91464ef51fa775d7cd8ff"
GOLDEN = "selftest/right_pull_100000_golden.npz"
EPISODES = {
    "0095": "e18edcae0f608ceaf0d966ef235069b286393a3873a803989c269b0ac7d2d9ed",
}


def verify(path, digest):
    hasher = hashlib.sha256()
    with path.open("rb") as f:
        for block in iter(lambda: f.read(1024*1024), b""):
            hasher.update(block)
    if hasher.hexdigest() != digest:
        raise ValueError("文件摘要不符 " + path.name)


def check_recording(rows, predict, stride):
    if stride < 1:
        raise ValueError("回放间隔须为正整数")
    count = accepted = scored = 0
    checked = []
    last = None

    def inspect(row):
        import numpy as np
        output = predict(row["state"], row["images"])
        if output.shape != (100, 16) or not np.isfinite(output).all():
            raise ValueError("动作块尺寸或数值异常")
        delta = np.abs(output[0, 8:15] - np.asarray(row["human"])[8:15])
        checked.append(dict(frame=int(row["index"]), max_joint_error_rad=float(delta.max()),
                            warnings=row["warnings"]))

    for row in rows:
        count += 1
        if row["rejected"]:
            continue
        if accepted % stride == 0:
            inspect(row)
        last = row
        accepted += 1
        scored += int(bool(row["scored"]))
    if last is None:
        raise ValueError("没有可用的录制帧")
    if checked[-1]["frame"] != last["index"]:
        inspect(last)
    return dict(total=count, accepted=accepted, rejected=count-accepted,
                scorable=scored, inferred=len(checked), checks=checked)


def check_reference(path, predict):
    import numpy as np
    from registry import ROLES
    with np.load(path, allow_pickle=False) as z:
        expected = z["expected_action_chunk"]
        if expected.shape != (4,100,16) or not np.isfinite(expected).all():
            raise ValueError("自检基准无效")
        errors = [float(np.abs(predict(z["state"][i], {k:z[k][i] for k in ROLES})
                               - expected[i]).max()) for i in range(4)]
    if max(errors) >= .005:
        raise ValueError("模型基准自检失败")
    print(f"本机 CPU 自检 4/4，最大绝对误差 {max(errors):.8f}", flush=True)
    return errors


def run(stride, *, check_golden=False):
    jet = PACK / "Jetson"
    model = jet / "library" / REV
    graph = jet / "graphs" / (REV+".active") / (REV+".onnx")
    manifest = model / "MANIFEST_right_pull_100000.json"
    verify(manifest, REV)
    for name, entry in json.loads(manifest.read_bytes())["files"].items():
        if name == GOLDEN and not check_golden:
            continue
        verify(model/name, entry["sha256"])
    verify(graph, GRAPH)
    sys.path[:0] = [str(APP), str(PACK/"离线工具/lib")]
    import numpy as np
    import onnxruntime as ort
    from observations import episode
    opt = ort.SessionOptions()
    opt.intra_op_num_threads = 3
    engine = ort.InferenceSession(str(graph), opt, providers=["CPUExecutionProvider"])

    def predict(q, images):
        out, = engine.run(None, dict(state=np.asarray(q, dtype=np.float32), **images))
        if out.shape != (100,16) or not np.isfinite(out).all():
            raise ValueError("模型输出无效")
        return out

    errors = check_reference(model/GOLDEN, predict) if check_golden else None
    ref = json.loads((model/"reference/right_pull_100000_ranges.json").read_bytes())
    report = dict(mode="offline_cpu_replay", model=REV, graph=GRAPH, stride=stride,
                  issued_steps=0, motion_authorized=False, golden_errors=errors, episodes={})
    for key, digest in EPISODES.items():
        directory = jet/"episodes"/("episode_"+key)
        verify(directory/"episode.json", digest)
        actual = json.loads((directory/"episode.json").read_bytes())["collection_motion_at_start"]["saved"]["actual"]
        offsets = np.degrees(np.subtract(actual[:7], ref["start_state_median"][8:15]))
        stats = check_recording(episode(directory), predict, stride)
        stats["saved_offset_deg"] = offsets.round(5).tolist()
        stats["episode_sha256"] = digest
        report["episodes"][key] = stats
        print(f"第 {int(key)} 条，原始 {stats['total']} 帧，可用 {stats['accepted']} 帧，"
              f"完成推理 {stats['inferred']} 帧。起姿最大偏差 {max(abs(offsets)):.2f}°，仅供参考。", flush=True)
    report["inference_complete"] = True
    return report


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--stride", type=int, default=60)
    parser.add_argument("--check-golden", action="store_true", help="回放前另做四帧基准自检")
    parser.add_argument("--output", type=Path)
    args = parser.parse_args()
    if args.stride < 1:
        parser.error("回放间隔须为正整数")
    try:
        report = run(args.stride, check_golden=args.check_golden)
        if args.output:
            with args.output.open("x", encoding="utf-8") as f:
                json.dump(report, f, ensure_ascii=False, indent=2, allow_nan=False)
        print("本机模型推理测试完成。运动指令 0 条，未进行实机验收。")
    except Exception as exc:
        sys.exit("本机测试未完成，" + str(exc))
