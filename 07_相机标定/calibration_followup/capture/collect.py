"""Independent Jetson capture for the OpenArm ChArUco calibration."""
import argparse
from collections import deque
from contextlib import ExitStack, contextmanager
from datetime import datetime, timezone
import fcntl
import json
import os
from itertools import product
from pathlib import Path
import select
import shutil
import subprocess
import sys
import tempfile
import threading
import time
from uuid import uuid4

import cv2
import numpy as np

from camera import Camera, open_devices
from sample_validation import sample_complete, sample_boot, valid_device_pair
from followup_poses import MODES, boot_id, followup_plan
from preview_files import PreviewFiles
from ros_reader import NAMES
from ui_io import WEB, ask, notify

ROOT = Path(__file__).resolve().parent
ROLES = ("chest", "left_wrist", "right_wrist")
CAMERA_LOCK = Path("/tmp/openarm-rgbd-camera-service.lock")
MILLISECOND = 1_000_000
MAX_AGE_NS = 150 * MILLISECOND
MAX_SKEW_NS = 100 * MILLISECOND
HOLD_NS = 1000 * MILLISECOND
MAX_GAP_NS = 100 * MILLISECOND
MAX_TRAVEL = np.array([0.005] * 7 + [0.0005])


class RetryPose(Exception):
    """The user can retake this pose without restarting the session."""


@contextmanager
def exclusive(path, busy):
    with path.open("a") as handle:
        try:
            fcntl.flock(handle, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError as exc:
            raise RuntimeError(busy) from exc
        yield


def write_json(path, data):
    temporary = path.with_suffix(".json.tmp")
    temporary.write_text(json.dumps(data, ensure_ascii=False, indent=2, allow_nan=False) + "\n",
                         encoding="utf-8")
    temporary.replace(path)


class RosInput:
    def __init__(self, config_path):
        self.buffer = {(kind, side): deque(maxlen=1200)
                       for kind in ("feedback", "command") for side in NAMES}
        self.lock = threading.Lock()
        env = os.environ.copy()
        env.setdefault("ROS_LOCALHOST_ONLY", "1")
        for var in ("PYTHONPATH", "PYTHONHOME", "LD_LIBRARY_PATH"):
            env.pop(var, None)
        ros_setup = env.get("CALIB_ROS_SETUP", "/opt/ros/humble/setup.bash")
        ros_overlay = env.get("CALIB_ROS_OVERLAY", "")
        self.process = subprocess.Popen(
            ["bash", "-c", 'source "$1" || exit; if [[ -n "$2" ]]; then source "$2" || exit; fi; '
             'export ROS_LOCALHOST_ONLY="${ROS_LOCALHOST_ONLY:-1}"; '
             'exec /usr/bin/python3 -B "$3" "$4"', "calib-ros", ros_setup,
             ros_overlay, str(ROOT / "ros_reader.py"), str(config_path)],
            stdout=subprocess.PIPE, text=True, encoding="utf-8", errors="replace", env=env,
        )
        self.thread = threading.Thread(target=self._read, daemon=True)
        self.thread.start()

    def _read(self):
        for line in self.process.stdout:
            try:
                row = json.loads(line)
                key = (row["type"], row["side"])
            except (ValueError, KeyError, TypeError):
                continue
            if key in self.buffer:
                with self.lock:
                    self.buffer[key].append(row)

    def history(self):
        if self.process.poll() is not None:
            raise RuntimeError("ROS 反馈进程退出，请检查上方 ROS 报错和 Humble 环境")
        with self.lock:
            return {key: list(rows) for key, rows in self.buffer.items()}

    def close(self):
        if self.process.poll() is None:
            self.process.terminate()
        try:
            self.process.wait(timeout=3)
        except subprocess.TimeoutExpired:
            self.process.kill()
            self.process.wait()
        self.thread.join()
        self.process.stdout.close()


class Board:
    def __init__(self, config):
        aruco = getattr(cv2, "aruco", None)
        if aruco is None or not hasattr(aruco, "CharucoDetector"):
            raise RuntimeError("需要带 cv2.aruco.CharucoDetector 的 OpenCV（4.7 或更新）")
        dictionary = aruco.getPredefinedDictionary(getattr(aruco, config["dictionary"]))
        size = (config["squares_x"], config["squares_y"])
        square = config["square_length_mm"] / 1000
        marker = config["marker_length_mm"] / 1000
        if not 0 < marker < square:
            raise ValueError("标记边长必须大于 0 且小于大格边长")
        self.board = aruco.CharucoBoard(size, square, marker, dictionary)
        self.detector = aruco.CharucoDetector(self.board)

    def detect(self, rgb):
        gray = cv2.cvtColor(rgb, cv2.COLOR_RGB2GRAY)
        corners, ids, _, markers = self.detector.detectBoard(gray)
        count = 0 if ids is None else ids.size
        usable = count >= 6 and not self.board.checkCharucoCornersCollinear(ids)
        return {
            "usable": bool(usable),
            "corner_ids": [] if ids is None else ids.ravel().tolist(),
            "image_points_px": [] if corners is None else corners.reshape(-1, 2).tolist(),
            "marker_ids": [] if markers is None else markers.ravel().tolist(),
        }


def plan(mode, number):
    if mode == "round":
        views = ("正视，约 35 cm", "从左侧斜看", "从右侧斜看", "从上方俯看", "从下方仰看",
                 "正视并将画面顺时针转约 30°", "正视并将画面逆时针转约 30°",
                 "左上斜看，靠近到约 25–30 cm", "右上斜看，退到约 40–50 cm")
        entries = [(f"C{i:02d}", "chest", "两臂避让，胸前静拍") for i in range(1, 4)]
        for prefix, role in (("L", "left_wrist"), ("R", "right_wrist")):
            entries += [(f"{prefix}{i:02d}", role, view) for i, view in enumerate(views, 1)]
        return f"round_{number:02d}", [
            (label, {"target_camera": role, "instruction": hint, "usage": "fit"})
            for label, role, hint in entries
        ]
    if mode == "validation":
        return f"round_{number:02d}_validation", [
            (f"{prefix}_VAL{i:02d}", {"target_camera": role, "usage": "held_out",
                                     "instruction": "保持本轮板位，再选一个不同视角"})
            for prefix, role in (("L", "left_wrist"), ("R", "right_wrist"))
            for i in range(1, 4)
        ]
    if mode == "depth":
        return "depth", [
            (f"{role}_{distance}cm_{angle}", {"target_camera": role, "usage": "depth_check",
             "nominal_distance_cm": distance, "orientation": angle,
             "instruction": f"用 {role} 拍 {distance} cm，" + ("板面正对" if angle == "front" else "板面倾斜 30–45°")})
            for role, distances in (("left_wrist", (15, 20, 25, 35, 50)),
                                    ("right_wrist", (15, 20, 25, 35, 50)),
                                    ("chest", (30, 50, 70)))
            for distance in distances for angle in ("front", "tilted")
        ]
    contacts = [
        ("POINT-L", {"usage": "point_check", "contact_arm": "left",
                     "instruction": "左夹爪尖轻碰固定锥尖"}),
        ("POINT-R", {"usage": "point_check", "contact_arm": "right",
                     "instruction": "右夹爪尖轻碰同一个锥尖"}),
    ]
    views = [
        (f"POINT-{role}", {"usage": "point_check", "target_camera": role,
                           "instruction": f"夹爪避让，让 {role} 看清同一个锥尖"})
        for role in ROLES
    ]
    return "point", contacts + views


def stamp(frame):
    return frame.header["host_monotonic_ns"]


def pick_frames(cameras, mark, last_sequences):
    candidates = []
    for role in ROLES:
        fresh = [f for f in cameras[role].history()
                 if 0 <= mark - stamp(f) <= MAX_AGE_NS
                 and f.header["sequence"] > last_sequences.get(role, -1)]
        if not fresh:
            raise RetryPose(f"{role} 没有新鲜 RGB-D 帧")
        paired = [f for f in fresh if valid_device_pair(f.header)]
        if not paired:
            raise RetryPose(f"{role} RGB 和深度设备时间戳无效或相差超过一个帧周期")
        candidates.append([f for f in paired if f.header["valid_depth_fraction"] > 0])
        if not candidates[-1]:
            raise RetryPose(f"{role} 深度图全部为零")

    best = None
    best_key = None
    for frames in product(*candidates):
        times = [stamp(f) for f in frames]
        span = max(times) - min(times)
        key = (min(times), -span)
        if span <= MAX_SKEW_NS and (best_key is None or key > best_key):
            best, best_key = frames, key
    if best is None:
        raise RetryPose("三台相机没有时间差在 100 ms 以内的组合")
    return dict(zip(ROLES, best))


def feedback_time(row):
    return row.get("drive_sample_ns", row["host_monotonic_ns"])


def associate(rows, frames, mark):
    start = min(map(stamp, frames.values())) - HOLD_NS
    joints = {}
    match = {role: {} for role in frames}
    for side in NAMES:
        timeline = sorted(
            (row for row in rows["feedback", side] if row["host_monotonic_ns"] <= mark),
            key=feedback_time,
        )
        older = [row for row in timeline if feedback_time(row) <= start]
        window = older[-1:] + [row for row in timeline if feedback_time(row) > start]
        if not older or mark - feedback_time(window[-1]) > MAX_GAP_NS:
            raise RetryPose(f"{side} 臂尚无连续 1 秒的实测反馈")
        times = [feedback_time(row) for row in window]
        if max(np.diff(times), default=0) > MAX_GAP_NS or len({row.get("drive_epoch") for row in window}) != 1:
            raise RetryPose(f"{side} 臂实测反馈中断或驱动发生重启")
        if np.any(np.ptp([row["position"] for row in window], axis=0) > MAX_TRAVEL):
            raise RetryPose(f"{side} 臂尚未停稳 1 秒，请保持姿态后重拍")
        joints[side] = window
        for role, frame in frames.items():
            idx = min(range(len(window)), key=lambda i: abs(times[i] - stamp(frame)))
            delta = times[idx] - stamp(frame)
            if abs(delta) > MAX_SKEW_NS:
                raise RetryPose(f"{role} 找不到时间接近的 {side} 臂反馈")
            commands = [row for row in rows["command", side]
                        if 0 <= stamp(frame) - row["host_monotonic_ns"] <= MAX_SKEW_NS]
            match[role][side] = {
                "feedback_index": idx,
                "feedback_minus_camera_ns": delta,
                "latest_teleop_target": commands[-1] if commands else None,
            }
    return joints, match


def capture(path, details, cameras, reader, board, last_sequences, run_id, current_boot_id):
    mark = time.monotonic_ns()
    unix = time.time_ns()
    frames = pick_frames(cameras, mark, last_sequences)
    joints, match = associate(reader.history(), frames, mark)
    board_roles = details.get("board_cameras", ())
    if details["usage"] in ("fit", "held_out"):
        board_roles = (details["target_camera"],)
    detections = {}
    for role in board_roles:
        detections[role] = board.detect(frames[role].rgb)
        if not detections[role]["usable"]:
            count = len(detections[role]["corner_ids"])
            raise RetryPose(f"{role} 识别到 {count} 个 ChArUco 角点，需要至少 6 个且不共线")

    stage = Path(tempfile.mkdtemp(prefix=f".{path.name}-", dir=path.parent))
    try:
        records = {}
        for role, frame in frames.items():
            rgb_file = f"{role}_rgb.png"
            depth_file = f"{role}_depth_mm.png"
            bgr = cv2.cvtColor(frame.rgb, cv2.COLOR_RGB2BGR)
            if not cv2.imwrite(str(stage / rgb_file), bgr) or not cv2.imwrite(str(stage / depth_file), frame.depth):
                raise OSError(f"保存 {role} 图像失败")
            records[role] = dict(frame.header, rgb=rgb_file, depth=depth_file,
                                 joint_match=match[role], charuco=detections.get(role))
        write_json(stage / "sample.json", {
            "schema_version": 1, "task": "CALIB", "pose_id": path.name, "run_id": run_id,
            "jetson_boot_id": current_boot_id,
            "mark_host_monotonic_ns": mark, "mark_host_realtime_ns": unix,
            **details, "cameras": records, "joint_feedback_window": joints,
        })
        backup = None
        if path.exists():
            backup = path.with_name(f".{path.name}-incomplete-{uuid4().hex}")
            path.rename(backup)
        try:
            stage.rename(path)
        except BaseException:
            if backup is not None:
                backup.rename(path)
            raise
    finally:
        if stage.exists():
            shutil.rmtree(stage)
    last_sequences.update({role: frame.header["sequence"] for role, frame in frames.items()})


def wait_for_inputs(cameras, reader, serials):
    deadline = time.monotonic() + 12
    while True:
        now = time.monotonic_ns()
        status = {}
        good = {}
        for role, serial in serials.items():
            if role not in cameras:
                status[role] = f"{serial}  未枚举"
                continue
            try:
                frames = cameras[role].history()
                valid = [f for f in frames if 0 <= now - stamp(f) <= MAX_AGE_NS
                         and valid_device_pair(f.header) and f.header["valid_depth_fraction"] > 0]
            except RuntimeError as exc:
                status[role] = str(exc)
                continue
            if valid:
                good[role] = True
                h = valid[-1].header
                status[role] = (f"{serial}  RGB-D 就绪  有效深度 {h['valid_depth_fraction']:.1%}"
                                f"  RGB/深度时差 {h['rgb_depth_pair_delta_us']} µs")
            else:
                status[role] = f"{serial}  等待有效 RGB-D"
        rows = reader.history()
        for side in NAMES:
            recent = rows["feedback", side]
            if recent and 0 <= now - feedback_time(recent[-1]) <= MAX_GAP_NS:
                status[side] = "实测反馈就绪"
                good[side] = True
            else:
                status[side] = "无新鲜实测反馈"
        if len(good) == len(serials) + len(NAMES):
            try:
                pick_frames(cameras, now, {})
            except RetryPose as exc:
                status["sync"] = str(exc)
            else:
                for key, value in status.items():
                    print(key, value, flush=True)
                return
        if time.monotonic() >= deadline:
            for key, value in status.items():
                print(key, value, flush=True)
            raise RuntimeError("12 秒内未满足三路同步 RGB-D 和双臂实测反馈条件")
        time.sleep(0.1)


def next_input(cameras, preview):
    if preview:
        while not select.select([sys.stdin], [], [], 0)[0]:
            views = []
            for role, camera in cameras.items():
                frames = camera.history()
                image = np.zeros((240, 320, 3), dtype=np.uint8)
                if frames and time.monotonic_ns() - stamp(frames[-1]) <= MAX_AGE_NS:
                    image = cv2.resize(cv2.cvtColor(frames[-1].rgb, cv2.COLOR_RGB2BGR), (320, 240))
                cv2.putText(image, role, (8, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)
                views.append(image)
            cv2.imshow("OpenArm CALIB", np.hstack(views))
            cv2.waitKey(30)
    return sys.stdin.readline()


def main():
    parser = argparse.ArgumentParser(description="OpenArm 独立标定和补测采集")
    parser.add_argument("--config", type=Path, default=ROOT / "config.json")
    parser.add_argument("--session", type=Path, default=Path.home() / "openarm_calibration" / datetime.now().strftime("%Y%m%d_%H%M%S"))
    parser.add_argument("--mode", choices=("check", "round", "validation", "depth", "point", *MODES), default="check")
    parser.add_argument("--round", type=int, choices=(1, 2, 3), default=1)
    parser.add_argument("--preview", action="store_true", help="打开本地 OpenCV 窗口，打点仍在终端")
    args = parser.parse_args()
    if args.preview and not (os.environ.get("DISPLAY") or os.environ.get("WAYLAND_DISPLAY")):
        parser.error("--preview 需要 Jetson 本地桌面会话")
    if args.mode != "check" and not (sys.stdin.isatty() or WEB):
        parser.error("请在交互终端中采集；SSH 可用 ssh -t")
    config_path = args.config.resolve()
    config = json.loads(config_path.read_text(encoding="utf-8"))
    if set(config["cameras"]) != set(ROLES) or len(set(config["cameras"].values())) != len(ROLES):
        parser.error("config.json 需要三个不同序列号，分别对应 chest、left_wrist、right_wrist")
    board = Board(config["board"]) if args.mode not in ("tool", "mount", "depth", "point") else None
    args.session.mkdir(parents=True, exist_ok=True)
    session_file = args.session / "session.json"
    group, entries = followup_plan(args.mode) if args.mode in MODES else plan(args.mode, args.round)
    group_dir = args.session / group
    current_boot_id = boot_id()
    with ExitStack() as stack:
        stack.enter_context(exclusive(args.session / ".session.lock", "该标定会话正在写入"))
        if session_file.exists():
            old = json.loads(session_file.read_text(encoding="utf-8"))
            if old["config"] != config:
                raise RuntimeError("此会话已有不同的板或设备配置，请改用新的 --session")
        if args.mode == "validation" and not all(
            sample_complete(args.session / f"round_{args.round:02d}" / label)
            for label, _ in plan("round", args.round)[1]
        ):
            raise RuntimeError("请在本轮正式采样完成后、挪板前拍验证")
        if args.mode in ("zero-before", "zero-after"):
            if not current_boot_id:
                raise RuntimeError("读不到 Jetson boot ID，无法核对断电轮次")
            previous = {sample_boot(group_dir / label) for label, _ in entries}
            if previous - {None, current_boot_id}:
                raise RuntimeError("此阶段已有其他开机周期的有效样本，请核对会话")
            if args.mode == "zero-after":
                before = args.session / "task2_before"
                boots = {sample_boot(before / label) for label, _ in entries}
                if len(boots) != 1 or None in boots:
                    raise RuntimeError("需要同一开机周期的 10 个完整断电前样本")
                if current_boot_id in boots:
                    raise RuntimeError("与断电前 boot ID 相同，请核对断电流程")
        if args.mode != "check":
            entries = [(label, details) for label, details in entries
                       if not sample_complete(group_dir / label)]
            if not entries:
                print(f"采样已齐全 {group_dir}")
                return
        stack.enter_context(exclusive(CAMERA_LOCK, "RGB-D 相机正被现场相机服务占用，请先在现场释放相机"))
        reader = RosInput(config_path)
        stack.callback(reader.close)
        context, devices = open_devices(config["cameras"], allow_missing=args.mode == "check")
        cameras = {}
        for role in devices:
            camera = Camera(devices[role], config["cameras"][role])
            stack.callback(camera.close)
            camera.start()
            cameras[role] = camera
        print("等待三路 RGB-D 和两臂实测反馈……", flush=True)
        wait_for_inputs(cameras, reader, config["cameras"])

        if not session_file.exists():
            write_json(session_file, {
                "schema_version": 1, "task": "CALIB", "config": config,
                "joint_names": NAMES, "joint_position_units": ["rad"] * 7 + ["m"],
                "camera_color_png": "RGB 8-bit", "depth_png": "uint16 mm, 0 invalid",
                "stability_window_ns": HOLD_NS, "max_stability_travel": MAX_TRAVEL.tolist(),
                "max_time_skew_ns": MAX_SKEW_NS,
                "sync_clock": "Jetson monotonic; SDK frame receipt vs drive sample or ROS callback receipt",
            })
        run_id = uuid4().hex[:12]
        intrinsics = args.session / "intrinsics"
        intrinsics.mkdir(exist_ok=True)
        write_json(intrinsics / f"{run_id}.json", {
            "run_id": run_id, "started_utc": datetime.now(timezone.utc).isoformat(),
            "jetson_boot_id": current_boot_id,
            "cameras": {role: camera.metadata for role, camera in cameras.items()},
        })
        for role, camera in cameras.items():
            unavailable = camera.metadata["settings_at_stream_start"]["unavailable"]
            if unavailable:
                print(f"{role} 有相机设置未从 SDK 读出 " + "、".join(unavailable), flush=True)
        print(f"三路 RGB-D 和左右臂反馈就绪。内参文件 {intrinsics / (run_id + '.json')}")
        notify("ready", mode=args.mode, intrinsics=f"intrinsics/{run_id}.json")
        if args.mode == "check":
            return
        preview_folder = os.environ.get("CALIB_PREVIEW_DIR")
        if WEB and preview_folder:
            stack.callback(PreviewFiles(cameras, preview_folder).close)
        if args.preview:
            stack.callback(cv2.destroyAllWindows)
        group_dir.mkdir(exist_ok=True)
        last_sequences = {}
        if args.mode in ("round", "validation"):
            print("本轮板子保持固定。续拍前确认板子仍在原位置。")
        if args.mode in ("zero-before", "zero-after"):
            print("断电前后板子保持固定，同编号尽量复现相同姿态。")
        if args.mode == "tool":
            print("本组不用标定板，按胸前 RGB 预览检查夹爪。左手相邻帧可用 J7 约 30° 换朝向，中间换两次 J6。")
        for index, (label, details) in enumerate(entries, 1):
            while True:
                hint = f"[{index}/{len(entries)}] {label}  {details['instruction']}。停稳 1 秒后保存。"
                if WEB:
                    try:
                        command = ask(hint, "capture", label=label, index=index,
                                      total=len(entries), role=details.get("target_camera"),
                                      board_roles=details.get("board_cameras", [])) + "\n"
                    except EOFError:
                        command = ""
                else:
                    print(f"{hint} 按回车保存，q 退出。", flush=True)
                    command = next_input(cameras, args.preview)
                if not command or command.strip().lower() == "q":
                    print(f"已保存的采样在 {group_dir}")
                    return
                if command.strip():
                    continue
                try:
                    capture(group_dir / label, details, cameras, reader, board, last_sequences,
                            run_id, current_boot_id)
                except RetryPose as exc:
                    print(f"请重拍 {label}。{exc}")
                    notify("warning", text=str(exc))
                else:
                    print(f"已保存 {label}")
                    notify("saved", label=label, group=group)
                    break
        print(f"采样完成 {group_dir}")


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        sys.exit(130)
    except (OSError, RuntimeError, ValueError, KeyError, cv2.error) as exc:
        sys.exit(f"标定采集失败：{exc}")
