#!/usr/bin/env python3
"""Show the saved QC diagnosis without connecting to ROS or starting a recorder."""
import argparse
import json
from pathlib import Path


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("path", nargs="?", type=Path,
                        help="sync-diagnostics.json or its lerobot directory (default: latest saved report)")
    args = parser.parse_args()
    path = args.path
    if path is None:
        state = json.loads((Path.home()/"openarm-rgbd-runtime/active-session.json").read_text())
        reports = (Path(state["session_root"])/"episodes").glob("*/*/lerobot/sync-diagnostics.json")
        path = max(reports, key=lambda p:p.stat().st_mtime_ns, default=None)
        if path is None:
            parser.exit(1, "当前批次还没有已保存的链路诊断。\n")
    if path.is_dir():
        path /= "sync-diagnostics.json"
    report = json.loads(path.read_text())
    print(path)
    if report["capture_error"]:
        print("追踪状态", report["capture_error"])
    if report.get("missing_stages"):
        print("本条未观测到", "、".join(report["missing_stages"]))
    if not report["anomalies"]:
        print("本条未触发同步缺口告警。")
    for item in report["anomalies"]:
        qc=item["qc"]
        print(f"{qc['role']} {qc['kind']}　{qc['start_s']:.3f}–{qc['end_s']:.3f} 秒　质检 {qc['max_ms']:.3f} ms")
        print("最后正常",item.get("last_normal") or "上游没有观测点")
        print("最早异常",item["first_abnormal"])
        if "evidence" in item:
            e=item["evidence"]
            print("观测环节",item.get("first_observed"),"间隔",round(e["gap_ms"],3),"ms　编号",e["ids"])
        if item.get("limitation"):print("证据边界",item["limitation"])
    print("胸前计数",report.get("chest_counts",{}))

if __name__ == "__main__":
    main()
