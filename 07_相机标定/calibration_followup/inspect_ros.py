"""Read-only evidence collection on the ROS host."""
import argparse
from datetime import datetime, timezone
import hashlib
import os
from pathlib import Path
from xml.etree import ElementTree
import yaml
import re
import shutil
import subprocess
from uuid import uuid4

from workbench_store import write


def execute(folder, label, command):
    try:
        result = subprocess.run(command, capture_output=True, text=True, timeout=10)
        output = result.stdout
        status = result.returncode
        log = output + result.stderr
    except OSError as exc:
        output, status, log = "", 127, str(exc)
    except subprocess.TimeoutExpired:
        output, status, log = "", 124, "ROS CLI timeout after 10 seconds."
    (folder / f"{label}.txt").write_text("$ " + " ".join(command) + "\n" + log, encoding="utf-8")
    print(f"{label}  退出码 {status}", flush=True)
    return status, output


def main():
    parser = argparse.ArgumentParser(description="Read the current ROS model and feedback publisher.")
    parser.add_argument("--session", type=Path, required=True)
    parser.add_argument("--node", default="/follower_gravity_pd")
    args = parser.parse_args()
    if not re.fullmatch(r"/[a-zA-Z_][\w/]*", args.node, flags=re.ASCII):
        parser.error("需要完整 ROS 节点名，例如 /follower_gravity_pd")
    root = args.session / "task0_online"
    observed = datetime.now(timezone.utc).isoformat()
    path = root / (datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%SZ") + "_" + uuid4().hex[:6])
    path.mkdir(parents=True)
    requests = {
        "nodes": ["node", "list"],
        "node_info": ["node", "info", args.node],
        "params": ["param", "dump", args.node],
        "joint_states": ["topic", "info", "-v", "/follower/joint_states"],
        "urdf_path": ["param", "get", args.node, "urdf_path"],
    }
    statuses = {}
    missing = []
    report = {"utc": observed, "directory": path.name, "node": args.node, "commands": statuses}
    report["environment"] = {key: os.environ.get(key) for key in
                             ("ROS_DISTRO", "ROS_LOCALHOST_ONLY", "ROS_DOMAIN_ID", "CALIB_ROS_OVERLAY")}
    for label, command in requests.items():
        status, output = execute(path, label, ["ros2", *command])
        statuses[label] = status
        if status != 0:
            missing.append(label)
            continue
        if label == "nodes" and args.node not in output.splitlines():
            missing.append(args.node)
        if label == "params":
            data = yaml.safe_load(output) or {}
            params = data.get(args.node, {}).get("ros__parameters", {})
            keys = ("kp", "kd", "left_kp", "left_kd", "right_kp", "right_kd", "startup_home")
            report["parameters"] = {key: params[key] for key in keys if key in params}
            missing.extend(key for key in ("kp", "kd", "startup_home") if key not in params)
        if label == "joint_states":
            publishers = []
            for section in re.split(r"(?m)(?=^Node name:)", output):
                if "Endpoint type: PUBLISHER" not in section:
                    continue
                name = re.search(r"(?m)^Node name: (.+)$", section)
                ns = re.search(r"(?m)^Node namespace: (.+)$", section)
                if name and ns:
                    publishers.append(ns[1].strip().rstrip("/") + "/" + name[1].strip())
            report["publishers"] = publishers
            if not publishers or "sensor_msgs/msg/JointState" not in output:
                missing.append("JointState 发布者")
        if label == "urdf_path":
            match = re.search(r"^String value is:\s*(.+)$", output, flags=re.MULTILINE)
            if match:
                urdf_path = Path(match.group(1).strip())
                report["urdf_path"] = str(urdf_path)
                if urdf_path.is_file():
                    copy = path / "follower-running.urdf"
                    try:
                        shutil.copyfile(urdf_path, copy)
                        model = copy.read_bytes()
                        tree = ElementTree.fromstring(model)
                        report["sha256"] = hashlib.sha256(model).hexdigest()
                        report["hands"] = {}
                        for link in tree.findall("link"):
                            if link.get("name", "").endswith("_hand"):
                                mass, origin = link.find("inertial/mass"), link.find("inertial/origin")
                                if mass is not None and origin is not None:
                                    report["hands"][link.get("name")] = {
                                        "mass_kg": mass.get("value"), "com_xyz_m": origin.get("xyz")}
                    except (OSError, ElementTree.ParseError) as exc:
                        missing.append(str(exc))
    if "sha256" not in report:
        missing.append("实际 URDF / SHA-256")
    report.update(complete=not missing, missing=missing)
    write(path / "summary.json", report)
    write(root / "summary.json", report)
    print(f"读取证据保存在 {path}", flush=True)
    if missing:
        print("在线证据缺少 " + "、".join(missing), flush=True)
        return 2
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
