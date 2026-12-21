"""Calibration reference lookup and local follower RPC for the browser workbench."""
import json
import math
from pathlib import Path
import re
import socket
import tempfile


def reference(root, round_id, label):
    if not isinstance(round_id, str) or not re.fullmatch(r"round_\d\d", round_id):
        raise ValueError("请选择参考轮次")
    if not isinstance(label, str) or not re.fullmatch(r"[LR]0[1-5]", label):
        raise ValueError("请选择姿态编号")
    sample = json.loads((root / round_id / label / "sample.json").read_text())
    role = "left_wrist" if label[0] == "L" else "right_wrist"
    if sample["task"] != "CALIB" or sample["pose_id"] != label or sample["target_camera"] != role:
        raise ValueError("参考样本标识不匹配")
    pair = sample["cameras"][role]["joint_match"]
    result = {}
    for side in ("left", "right"):
        index = pair[side]["feedback_index"]
        if type(index) is not int or index < 0:
            raise ValueError("参考样本的反馈索引无效")
        row = sample["joint_feedback_window"][side][index]
        if row["type"] != "feedback" or row["side"] != side:
            raise ValueError("参考样本的左右臂反馈不匹配")
        q = row["position"][:7]
        if len(q) != 7 or not all(type(v) in (int, float) and math.isfinite(v) for v in q):
            raise ValueError("关节反馈数据无效")
        result[side] = q
    return result


def runtime(request):
    with tempfile.TemporaryDirectory(prefix="calib_rpc_") as tmp, socket.socket(
            socket.AF_UNIX, socket.SOCK_DGRAM) as client:
        client.settimeout(.6)
        client.bind(str(Path(tmp) / "reply"))
        client.connect("/tmp/openarm_remote_runtime.sock")
        client.send(json.dumps(request, allow_nan=False).encode())
        reply = json.loads(client.recv(131072))
    if reply.get("error"):
        raise ValueError(reply["error"])
    state = (reply.get("collection") or {}).get("calibration_return")
    if state is None:
        raise ValueError("当前从臂控制器尚未加载标定回位接口")
    return state


def handle(work, body):
    action = body["action"]
    if action not in ("start", "poll", "stop"):
        raise ValueError("无效回位操作")
    request = {"command": "calib_pose_" + action, "ticket": body["ticket"]}
    with work.lock:
        if action == "start":
            if work.exporting or (work.process and
                    (work.job.get("name") not in ("zero-before", "zero-after") or not work.job.get("prompt"))):
                raise ValueError("请等待当前操作完成或进入断电复测摆位步骤")
            goals = reference(work.session.parent / "calib_01", body["round"], body["label"])
            if goals != body.get("displayed"):
                raise ValueError("页面显示与已保存的参考角度不同，请核对参考数据")
            request["goals"] = goals
        result = runtime(request)
        if result.get("ticket") != request["ticket"]:
            raise ValueError("控制器回复的回位编号不一致")
        return result
