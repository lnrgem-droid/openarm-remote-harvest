#!/usr/bin/env python3
"""Jetson-only, single-owner three-camera Orbbec RGB-D service.

Local subscribers receive raw paired RGB-D frames over IPC.  Remote subscribers
receive only best-effort JPEG RGB preview frames over TCP.  This process is the
only component allowed to open the physical Orbbec devices.
"""
from __future__ import annotations

import argparse, base64, fcntl, json, logging, os, queue, sys, threading, time
from dataclasses import dataclass
from pathlib import Path

from concurrent.futures import ThreadPoolExecutor

import cv2
import numpy as np
import yaml
import zmq

from episode_sync import publish
from trace_event import emit

LOG = logging.getLogger("openarm_rgbd")
ACTIVE_MARKER = Path("/tmp/openarm-rgbd-recording.active")
ERROR_MARKER = Path("/tmp/openarm-rgbd-recording.error")
SERVICE_LOCK = Path("/tmp/openarm-rgbd-camera-service.lock")
STATUS_FILE = Path("/tmp/openarm-rgbd-camera-status.json")


def frame_is_fresh(item, now_ns: int, max_age_ms: float = 200) -> bool:
    if item is None:
        return False
    age_ms = (now_ns - item[0]["host_monotonic_ns"]) / 1e6
    return 0 <= age_ms <= max_age_ms


class RecoveryPolicy:
    """Recover the SDK owner only after failed recording writers have drained."""
    def __init__(self):
        self.unhealthy_since = None
        self.healthy_since = None

    def due(self, now, healthy, recording, writers_open):
        if healthy:
            self.unhealthy_since = None
            if self.healthy_since is None:
                self.healthy_since = now
            if now - self.healthy_since >= 30:
                os.environ.pop("OPENARM_RGBD_RECOVERY_ATTEMPT", None)
            return False
        self.healthy_since = None
        if self.unhealthy_since is None:
            self.unhealthy_since = now
        return now - self.unhealthy_since >= 8 and not recording and not writers_open


def preview_message(cameras, quality, *, half_size=False, clock_ns=time.monotonic_ns):
    # Always publish all role keys for existing clients, but never recycle a
    # stale image as a live view. Missing cameras must not hide healthy ones.
    message = {"schema_version": 1, "timestamps": {}, "frame_seq": {},
               "images": {}, "camera_status": {}}
    for camera in cameras:
        role = camera.spec.role
        item = camera.get()
        # Capture can advance while earlier cameras are JPEG-encoded. Read
        # the clock AFTER this camera's snapshot, not once before the loop:
        # otherwise a newer frame has negative age and flashes a placeholder.
        fresh = frame_is_fresh(item, clock_ns())
        message["camera_status"][role] = {"healthy": fresh}
        if fresh:
            header, rgb, _ = item
            image = cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR)
            timestamp = header["host_realtime_ns"] / 1e9
            sequence = header["frame_sequence"]
        else:
            image = np.zeros((480, 640, 3), np.uint8)
            cv2.putText(image, role + ": NO LIVE FRAME", (25, 230),
                        cv2.FONT_HERSHEY_SIMPLEX, .8, (100, 180, 255), 2)
            timestamp, sequence = 0, -1
        if half_size:
            image = cv2.resize(image, None, fx=0.5, fy=0.5, interpolation=cv2.INTER_AREA)
        ok, buf = cv2.imencode(".jpg", image, [cv2.IMWRITE_JPEG_QUALITY, quality])
        if ok:
            message["images"][role] = base64.b64encode(buf).decode()
            message["timestamps"][role] = timestamp
            message["frame_seq"][role] = sequence
    return message


def encoded_preview(cameras, quality, half_size):
    message = preview_message(cameras, quality, half_size=half_size)
    if len(message["images"]) == len(cameras):
        return json.dumps(message).encode("utf-8")
    return None


@dataclass(frozen=True)
class CameraSpec:
    role: str
    serial: str


def depth_in_millimeters(raw: np.ndarray, sensor_scale_mm: float) -> tuple[np.ndarray, dict]:
    """Describe the converted payload separately from the sensor's native units."""
    scale = float(sensor_scale_mm)
    if not np.isfinite(scale) or scale <= 0:
        raise ValueError("sensor depth scale must be positive and finite")
    depth = np.rint(raw.astype(np.float32) * scale).clip(0, 65535).astype(np.uint16)[..., None]
    return depth, {"depth_scale_mm_per_unit": 1.0,
                   "source_depth_scale_mm_per_unit": scale}


class OrbbecCamera:
    def __init__(self, spec: CameraSpec, width: int, height: int, fps: int):
        self.spec, self.width, self.height, self.fps = spec, width, height, fps
        self.latest = None; self.lock = threading.Lock(); self.running = False
        self.count = 0; self.dropped = 0; self.thread = None
        self.context = None
        self.last_error: str | None = None

    def start(self) -> None:
        from pyorbbecsdk import (AlignFilter, Config, Context, OBFormat, OBFrameAggregateOutputMode,
                                 OBSensorType, OBStreamType, Pipeline)
        device = None
        # USB cameras may appear a few seconds after a service restart.
        for _ in range(20):
            self.context = Context()
            devices = self.context.query_devices()
            for idx in range(devices.get_count()):
                candidate = devices.get_device_by_index(idx)
                if candidate.get_device_info().get_serial_number() == self.spec.serial:
                    device = candidate
                    break
            if device is not None:
                break
            time.sleep(0.5)
        if device is None: raise RuntimeError(f"{self.spec.role}: serial {self.spec.serial} not found after USB discovery retry")
        pipe = Pipeline(device); cfg = Config()
        color = pipe.get_stream_profile_list(OBSensorType.COLOR_SENSOR).get_video_stream_profile(
            self.width, self.height, OBFormat.RGB, self.fps)
        # Do not use the device's default depth profile: on Gemini 335 it can
        # be a larger mode which forces an extra align/resize pass and starves
        # the third camera.  The dataset contract is explicitly 640x480@30.
        depth = pipe.get_stream_profile_list(OBSensorType.DEPTH_SENSOR).get_video_stream_profile(
            self.width, self.height, OBFormat.Y16, self.fps)
        cfg.enable_stream(color); cfg.enable_stream(depth)
        cfg.set_frame_aggregate_output_mode(OBFrameAggregateOutputMode.FULL_FRAME_REQUIRE)
        pipe.start(cfg); align = AlignFilter(align_to_stream=OBStreamType.COLOR_STREAM)
        self.running = True
        def loop():
            direct = zmq.Context.instance().socket(zmq.PUB)
            try:
                direct.setsockopt(zmq.SNDHWM, 2)
                direct.bind(f"ipc://{Path.home()}/openarm-rgbd-runtime/rgb-{self.spec.role}.ipc")
            except zmq.ZMQError as exc:
                LOG.warning("%s diagnostic RGB unavailable: %s", self.spec.role, exc)
                direct.close(0)
                direct = None
            topic = f"rgb/{self.spec.role}".encode()
            try:
                while self.running:
                    frames = pipe.wait_for_frames(100)
                    chest = self.spec.role == "chest"
                    if not frames:
                        if chest: emit("wait_timeout")
                        continue
                    ids = ()
                    if chest:
                        original = (frames.get_color_frame(), frames.get_depth_frame())
                        ids = tuple(int(f.get_index()) if f else -1 for f in original)
                        emit("dequeue", *ids)
                        del original
                    frames = align.process(frames)
                    if not frames:
                        if chest: emit("align_drop", *ids)
                        continue
                    rgb, dep = frames.get_color_frame(), frames.get_depth_frame()
                    if not rgb or not dep:
                        if chest: emit("incomplete", *ids)
                        continue
                    rgb_np = np.frombuffer(rgb.get_data(), np.uint8).reshape(rgb.get_height(), rgb.get_width(), 3).copy()
                    raw = np.frombuffer(dep.get_data(), np.uint16).reshape(dep.get_height(), dep.get_width())
                    depth_mm, depth_units = depth_in_millimeters(raw, dep.get_depth_scale())
                    if rgb_np.shape[:2] != depth_mm.shape[:2]:
                        if chest: emit("shape_drop", *ids)
                        self.dropped += 1; continue
                    header = {"schema_version": 1, "role": self.spec.role, "frame_sequence": self.count,
                              "width": int(rgb_np.shape[1]), "height": int(rgb_np.shape[0]),
                              "aligned_depth_to_rgb": True, "rgb_device_timestamp_us": int(rgb.get_timestamp_us()),
                              "depth_device_timestamp_us": int(dep.get_timestamp_us()),
                              "host_monotonic_ns": time.monotonic_ns(), "host_realtime_ns": time.time_ns(),
                              "rgb_format": "rgb8", "depth_unit": "mm", "rgb_dtype": "uint8", "depth_dtype": "uint16",
                              "rgb_stride_bytes": int(rgb_np.strides[0]), "depth_stride_bytes": int(depth_mm.strides[0]),
                              **depth_units,
                              "rgb_depth_pair_delta_us": abs(int(rgb.get_timestamp_us()) - int(dep.get_timestamp_us()))}
                    if chest:
                        header["sdk_frame_ids"] = ids
                        emit("aligned", *ids, self.count, header["host_realtime_ns"], at=header["host_monotonic_ns"])
                    with self.lock: self.latest = (header, rgb_np, depth_mm)
                    self.count += 1
                    if direct is not None:
                        try:
                            direct.send_multipart([topic, json.dumps(header).encode(), rgb_np],
                                                  flags=zmq.NOBLOCK, copy=False)
                        except zmq.Again:
                            pass
                        except zmq.ZMQError as exc:
                            LOG.warning("%s diagnostic RGB disabled: %s", self.spec.role, exc)
                            direct.close(0)
                            direct = None
            except Exception as exc:
                self.last_error = repr(exc)
                LOG.exception("%s capture thread stopped", self.spec.role)
            finally:
                if direct is not None:
                    direct.close(0)
                pipe.stop()
        self.thread = threading.Thread(target=loop, daemon=True, name=f"orbbec-{self.spec.role}")
        self.thread.start()

    def get(self):
        with self.lock: return self.latest

    def stop(self):
        self.running = False
        if self.thread: self.thread.join(timeout=2.0)


class DepthSpooler:
    """Append lossless RGB-D frames to NVMe without blocking camera dispatch.

    HEVC lossless depth encoding is too CPU-heavy for three 30 Hz streams on
    this Jetson.  Raw sequential chunks sustain NVMe throughput and retain
    every source frame; a later offline converter can inject them into a
    LeRobot depth-video representation without affecting teleoperation.
    """
    def __init__(self, roles: tuple[str, ...]):
        self.available_roles = tuple(roles)
        self.roles = roles
        self.root: str | None = None
        self.data: dict[str, object] = {}
        self.rgb: dict[str, object] = {}
        self.meta: dict[str, object] = {}
        self.queues: dict[str, queue.Queue] = {}
        self.workers: dict[str, threading.Thread] = {}
        self.last_sequence = {role: -1 for role in roles}
        self.written = {role: 0 for role in roles}
        self.dropped = {role: 0 for role in roles}
        self.error: str | None = None
        self.stop_sent = set()

    def _fail(self, reason: str) -> None:
        if self.error is None:
            self.error = reason
            LOG.error("RGB-D spool stopped: %s", reason)
            try:
                ERROR_MARKER.write_text(reason + "\n", encoding="utf-8")
            except OSError:
                LOG.exception("failed to write RGB-D error marker")
        ACTIVE_MARKER.unlink(missing_ok=True)

    def _close(self) -> bool:
        if self.root is None:
            return True
        # Put a sentinel AFTER accepted frames. Previously every stop silently
        # discarded up to eight queued frames per camera.
        for role, item_queue in self.queues.items():
            if role not in self.stop_sent and self.workers[role].is_alive():
                try:
                    item_queue.put(None, timeout=.2)
                    self.stop_sent.add(role)
                except queue.Full:
                    return False
        deadline = time.monotonic() + 2.0
        for worker in self.workers.values():
            worker.join(timeout=max(0, deadline-time.monotonic()))
        if any(worker.is_alive() for worker in self.workers.values()):
            return False  # Never close files underneath a live writer.
        for stream in [*self.data.values(), *self.rgb.values(), *self.meta.values()]:
            try:
                stream.flush()
                os.fsync(stream.fileno())
                stream.close()
            except OSError as exc:
                self._fail(f"RGB-D flush failed: {exc}")
                try:
                    stream.close()
                except OSError:
                    pass
        receipt = Path(self.root) / "rgbd-complete.json"
        temporary = receipt.with_suffix(".tmp")
        try:
            temporary.write_text(json.dumps({"dataset_root": self.root,
                "camera_roles": list(self.roles),
                "complete": self.error is None and not any(self.dropped.values()),
                "written": self.written, "dropped": self.dropped, "error": self.error,
                "queue_full_frames": self.queue_full_frames,
                "closed_unix_s": time.time()}, ensure_ascii=False), encoding="utf-8")
            temporary.replace(receipt)
        except OSError as exc:
            self._fail(f"RGB-D receipt write failed: {exc}")
        self.root = None; self.data = {}; self.rgb = {}; self.meta = {}; self.queues = {}; self.workers = {}
        self.stop_sent = set()
        return True

    def _writer(self, role: str) -> None:
        item_queue = self.queues[role]
        while True:
            item = item_queue.get()
            if item is None:
                return
            try:
                header, rgb, depth = item
                rgb_offset = self.rgb[role].tell(); depth_offset = self.data[role].tell()
                self.rgb[role].write(rgb.tobytes()); self.data[role].write(depth.tobytes())
                record = dict(header)
                record.update({"rgb_storage": "rgb24", "rgb_offset_bytes": rgb_offset,
                               "rgb_nbytes": int(rgb.nbytes), "storage": "u16le",
                               "offset_bytes": depth_offset, "nbytes": int(depth.nbytes)})
                self.meta[role].write(json.dumps(record) + "\n")
                if not self.written[role]:
                    for stream in (self.rgb[role], self.data[role], self.meta[role]):
                        stream.flush()
                if role == "chest" and "sdk_frame_ids" in header:
                    emit("written", *header["sdk_frame_ids"], header["frame_sequence"])
                self.written[role] += 1
                self.latest_written[role] = header["host_realtime_ns"]
            except (OSError, ValueError) as exc:
                self._fail(f"{role} RGB-D write failed: {exc}")
                return

    def update(self, latest: dict) -> None:
        try:
            with ACTIVE_MARKER.open(encoding="utf-8") as f:
                root = f.read().strip()
        except FileNotFoundError:
            if self.root is not None:
                self._close()
            return
        if not root:
            return
        if root != self.root:
            if self.root is not None:
                if not self._close():
                    return
            try:
                config = Path(root) / "capture-config.json"
                roles = json.loads(config.read_text(encoding="utf-8"))["camera_roles"] if config.exists() else list(self.available_roles)
                if (not isinstance(roles, list) or not roles or any(not isinstance(r, str) for r in roles)
                        or len(set(roles)) != len(roles) or not set(roles).issubset(self.available_roles)):
                    raise ValueError("invalid selected camera roles")
                self.roles = tuple(roles)
            except (OSError, ValueError, KeyError, TypeError) as exc:
                self.error = None
                self._fail(f"RGB-D capture configuration invalid: {exc}")
                return
            out = os.path.join(root, "depth_raw")
            os.makedirs(out, exist_ok=True)
            rgb_out = os.path.join(root, "rgb_raw")
            os.makedirs(rgb_out, exist_ok=True)
            self.root = root
            publish(Path(root) / "camera-owner.json", {"pid": os.getpid()})
            self.since = time.monotonic_ns()
            self.latest_written = {}
            self.queue_full_frames = {role: [] for role in self.roles}
            self.preparing = True
            self.next_progress = 0
            self.error = None
            self.data = {role: open(os.path.join(out, f"{role}.u16le"), "ab", buffering=1024 * 1024) for role in self.roles}
            self.rgb = {role: open(os.path.join(rgb_out, f"{role}.rgb24"), "ab", buffering=1024 * 1024) for role in self.roles}
            self.meta = {role: open(os.path.join(out, f"{role}.jsonl"), "a", buffering=1024 * 1024) for role in self.roles}
            self.queues = {role: queue.Queue(maxsize=8) for role in self.roles}
            self.workers = {role: threading.Thread(target=self._writer, args=(role,), daemon=True,
                                                    name=f"rgbd-spool-{role}") for role in self.roles}
            for worker in self.workers.values(): worker.start()
            self.last_sequence = {role: -1 for role in self.roles}
            self.written = {role: 0 for role in self.roles}
            self.dropped = {role: 0 for role in self.roles}
        for role, (header, rgb, depth) in latest.items():
            if role not in self.queues:
                continue
            if header["host_monotonic_ns"] < self.since:
                continue
            if header["frame_sequence"] == self.last_sequence[role]:
                continue
            try:
                self.queues[role].put_nowait((header, rgb, depth))
                if role == "chest" and "sdk_frame_ids" in header:
                    seq = header["frame_sequence"]
                    if self.last_sequence[role] >= 0 and seq > self.last_sequence[role]+1:
                        emit("latest_gap", self.last_sequence[role]+1, seq-1)
                    emit("enqueue", *header["sdk_frame_ids"], seq)
                self.last_sequence[role] = header["frame_sequence"]
            except queue.Full:
                # Never stall capture.  A queue overflow is explicit in the
                # health log and makes the episode invalid for training.
                events = self.queue_full_frames[role]
                if not events or events[-1]["sequence"] != header["frame_sequence"]:
                    if role == "chest" and "sdk_frame_ids" in header:
                        emit("queue_full", *header["sdk_frame_ids"], header["frame_sequence"])
                    events.append({"sequence": header["frame_sequence"], "unix_ns": header["host_realtime_ns"]})
                self.dropped[role] += 1
        if self.preparing and time.monotonic() >= self.next_progress:
            self.preparing = not (Path(root) / "capture-ready.json").exists()
            try:
                publish(Path(root) / "camera-progress.json", dict(self.latest_written))
            except OSError as exc:
                self._fail(f"RGB-D progress write failed: {exc}")
            self.next_progress = time.monotonic() + .08


def load_specs(path: str) -> list[CameraSpec]:
    with open(path, encoding="utf-8") as f: raw = yaml.safe_load(f)
    roles = raw.get("cameras", {})
    expected = ("left_wrist", "right_wrist", "chest")
    if set(roles) != set(expected): raise ValueError(f"camera roles must be {expected}")
    serials = [roles[role].get("serial") for role in expected]
    if any(not value for value in serials) or len(set(serials)) != 3: raise ValueError("camera serials must be complete and unique")
    return [CameraSpec(role, roles[role]["serial"]) for role in expected]


def write_status(payload: dict) -> None:
    """Publish a tiny local health contract for the session recorder.

    This is deliberately a file rather than another network API: it never
    participates in teleoperation and a failed diagnostic write must never
    interrupt camera capture.
    """
    try:
        temporary = STATUS_FILE.with_suffix(".tmp")
        temporary.write_text(json.dumps(payload, ensure_ascii=False), encoding="utf-8")
        temporary.replace(STATUS_FILE)
    except OSError:
        LOG.exception("failed to publish camera health status")


def main() -> None:
    p = argparse.ArgumentParser(); p.add_argument("--config", required=True)
    p.add_argument("--ipc", default="ipc:///tmp/openarm_rgbd_raw.ipc")
    p.add_argument("--preview-port", type=int, default=5556); p.add_argument("--fps", type=int, default=30)
    # Preview is deliberately best-effort.  Ten FPS remains responsive for
    # teleoperation while leaving the 30 FPS RGB-D recording path priority.
    p.add_argument("--preview-fps", type=int, default=15); p.add_argument("--record-preview-fps", type=int, default=10)
    p.add_argument("--quality", type=int, default=75)
    p.add_argument("--preview-half-size", action="store_true", help="Halve JPEG preview dimensions on slow links")
    # Kept for command-line compatibility only.  Per-frame metadata belongs
    # beside the RGB-D payload inside each dataset and is written by
    # DepthSpooler.  Never append it globally while the camera service is idle.
    p.add_argument("--metadata-dir", default=None, help=argparse.SUPPRESS)
    args = p.parse_args(); logging.basicConfig(level=logging.INFO, format="%(asctime)s %(levelname)s %(message)s")
    # A duplicate process must never unlink the active owner's IPC socket.
    # Hold this descriptor for the complete lifetime of the camera service.
    service_lock = SERVICE_LOCK.open("w")
    try:
        fcntl.flock(service_lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except BlockingIOError:
        raise SystemExit("OpenArm RGB-D camera service is already running")
    # exec below first releases all native SDK/USB handles, including stuck
    # native capture threads. Waiting in the new process gives USB time to
    # settle before any Pipeline is opened. The PID remains stable.
    delay = min(60, max(0, float(os.environ.pop("OPENARM_RGBD_RECOVERY_DELAY", "0"))))
    if delay:
        LOG.warning("camera recovery: waiting %.0f seconds for USB release", delay)
        time.sleep(delay)
    # Load the SDK tap only in this camera owner. Other SDK consumers keep the vendor library.
    import ctypes
    import importlib.util
    sdk_package = importlib.util.find_spec("pyorbbecsdk")
    trace_sdk = Path(sdk_package.origin).with_name("libOpenArmOrbbecTrace.so")
    if trace_sdk.is_file():
        chest = next((s for s in load_specs(args.config) if s.role == "chest"), None)
        if chest:
            os.environ["OPENARM_TRACE_CHEST_SERIAL"] = chest.serial
            ctypes.CDLL(str(trace_sdk), mode=ctypes.RTLD_GLOBAL)
    try: os.unlink(args.ipc.removeprefix("ipc://"))
    except FileNotFoundError: pass
    cameras = [OrbbecCamera(s, 640, 480, args.fps) for s in load_specs(args.config)]
    for camera in cameras:
        try:
            camera.start()
        except Exception as exc:
            camera.last_error = repr(exc)
            LOG.exception("%s startup failed; will retry when idle", camera.spec.role)
    depth_spooler = DepthSpooler(tuple(camera.spec.role for camera in cameras))
    # Expose paired frames on demand to the local maturity capture worker.
    # The conventional preview and recorder can operate independently.
    try:
        from maturity_frame_socket import serve_snapshots
        serve_snapshots(cameras)
    except Exception:
        LOG.exception("Maturity snapshot interface unavailable")
    ctx = zmq.Context(); raw = ctx.socket(zmq.PUB); raw.setsockopt(zmq.SNDHWM, 12); raw.bind(args.ipc)
    preview = ctx.socket(zmq.PUB); preview.setsockopt(zmq.SNDHWM, 1); preview.setsockopt(zmq.LINGER, 0)
    preview.bind(f"tcp://*:{args.preview_port}")
    last_seq = {c.spec.role: -1 for c in cameras}; next_preview = 0.0; sent = 0; report = time.monotonic()
    report_counts = {c.spec.role: 0 for c in cameras}
    recovery = RecoveryPolicy()
    restart_requested = False
    encoder = ThreadPoolExecutor(max_workers=1, thread_name_prefix="preview-jpeg")
    pending_preview = None
    try:
        while True:
            latest = {}
            for camera in cameras:
                item = camera.get()
                if not frame_is_fresh(item, time.monotonic_ns()): continue
                header, rgb, depth = item; latest[camera.spec.role] = item
                if header["frame_sequence"] != last_seq[camera.spec.role]:
                    try:
                        # RGB-only subscribers are the production recording
                        # path.  They must never pay for a second Python copy
                        # of Depth: the camera owner spools exact uint16 data
                        # directly to NVMe below.
                        raw.send_multipart([f"rgb/{camera.spec.role}".encode(), json.dumps(header).encode(), rgb], flags=zmq.NOBLOCK, copy=False)
                    except zmq.Again:
                        camera.dropped += 1
                    last_seq[camera.spec.role] = header["frame_sequence"]
            now = time.monotonic()
            depth_spooler.update(latest)
            recording = ACTIVE_MARKER.exists()
            effective_preview_fps = args.record_preview_fps if recording else args.preview_fps
            if pending_preview is not None and pending_preview.done():
                payload = pending_preview.result()
                pending_preview = None
                if payload is not None:
                    try:
                        preview.send(payload, flags=zmq.NOBLOCK)
                        sent += 1
                    except zmq.Again:
                        pass
            if pending_preview is None and now >= next_preview:
                pending_preview = encoder.submit(encoded_preview, cameras, args.quality, args.preview_half_size)
                next_preview = now + 1.0 / effective_preview_fps
            if now - report >= 2:
                elapsed = now - report
                status = {}
                for camera in cameras:
                    item = camera.get()
                    header = item[0] if item else None
                    age_ms = None if header is None else (time.monotonic_ns() - header["host_monotonic_ns"]) / 1e6
                    status[camera.spec.role] = {
                        "rgbd_fps": round((camera.count - report_counts[camera.spec.role]) / elapsed, 1),
                        "age_ms": None if age_ms is None else round(age_ms, 1),
                        "pair_us": None if header is None else header["rgb_depth_pair_delta_us"],
                        "drop": camera.dropped, "healthy": frame_is_fresh(item, time.monotonic_ns()),
                        "error": camera.last_error,
                    }
                    report_counts[camera.spec.role] = camera.count
                unhealthy = [role for role, value in status.items() if not value["healthy"]]
                if recording and unhealthy:
                    LOG.warning("camera gap during recording: %s", unhealthy)
                LOG.info("capture=%s preview_fps=%.1f rgbd_spool=%s spool_drop=%s spool_error=%s", status,
                         sent / elapsed, depth_spooler.written, depth_spooler.dropped, depth_spooler.error)
                write_status({
                    "schema_version": 1,
                    "updated_unix_s": time.time(),
                    "recording_active": recording, "spool_root": depth_spooler.root,
                    "cameras": status,
                    "preview_fps": round(sent / elapsed, 1),
                    "spool_written": depth_spooler.written,
                    "spool_drop": depth_spooler.dropped,
                    "spool_error": depth_spooler.error,
                })
                report, sent = now, 0
                if recovery.due(now, not unhealthy, ACTIVE_MARKER.exists(),
                                depth_spooler.root is not None):
                    LOG.error("camera stream stalled: %s; restarting SDK owner after writer drain", unhealthy)
                    restart_requested = True
                    break
            time.sleep(0.001)
    except KeyboardInterrupt: pass
    finally:
        encoder.shutdown(wait=True)
        for camera in cameras: camera.stop()
        depth_spooler._close()
        STATUS_FILE.unlink(missing_ok=True)
        raw.close(0); preview.close(0); ctx.term()
    if restart_requested:
        attempt = min(4, int(os.environ.get("OPENARM_RGBD_RECOVERY_ATTEMPT", "0")) + 1)
        os.environ["OPENARM_RGBD_RECOVERY_ATTEMPT"] = str(attempt)
        os.environ["OPENARM_RGBD_RECOVERY_DELAY"] = str(min(60, 12 * 2 ** (attempt - 1)))
        os.execv(sys.executable, [sys.executable, *sys.argv])

if __name__ == "__main__": main()
