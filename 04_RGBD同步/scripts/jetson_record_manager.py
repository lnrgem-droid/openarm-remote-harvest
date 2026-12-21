#!/usr/bin/env python3
"""Jetson-local lifecycle manager for LeRobot RGB-D recording.

The host viewer can only request start/stop/status through this narrow ZMQ
control socket.  It cannot access CAN, camera devices, or ROS commands.
"""
from __future__ import annotations

import argparse
from functools import wraps
import json
import os
import pty
import select
import shutil
import signal
import socket
import tempfile
import uuid
import subprocess
import threading
import time
from pathlib import Path

import zmq
from trace_event import emit
from episode_trace import RAWFILE, TraceHub, export as export_trace
from episode_sync import LABEL, PAIR_FILE, analyze, readiness


def synchronized(method):
    @wraps(method)
    def call(self, *args, **kwargs):
        with self._lock:
            return method(self, *args, **kwargs)
    return call


# Keep legacy groups readable without mixing their reversed arm roles into new data.
TASK_GROUPS = {
    "LEFT_PICK_ONE": "left_pick",
    "RIGHT_PULL_LOG": "right_pull",
    "RIGHT_PUSH_LOG": "right_push",
    "LEFT_GRASP_LOG": "left",
    "RIGHT_PICK_ONE": "right",
}
GROUP_SIDES = {"left_pick": "left", "right_pull": "right", "right_push": "right",
               "left": "left", "right": "right"}
EPISODE_GROUPS = (*GROUP_SIDES, "test")


class Recorder:
    def __init__(self, root: Path, *, runtime_dir: Path | None = None, storage_root: Path | None = None) -> None:
        runtime_dir = runtime_dir or Path(os.environ.get("OPENARM_RGBD_RUNTIME", "/home/nvidia/openarm-rgbd-runtime"))
        self.root = root
        self.camera_roles = ("left_wrist", "right_wrist", "chest")
        self.process: subprocess.Popen[bytes] | None = None
        self.pty_master: int | None = None
        self.started: float | None = None
        self.last_log = "idle"
        self.dataset_root: str | None = None
        self.log_path = runtime_dir / "record-last.log"
        self.trace_capture = None
        self.trace_error = None
        self.active_marker = Path("/tmp/openarm-rgbd-recording.active")
        self.error_marker = Path("/tmp/openarm-rgbd-recording.error")
        self.waiting = []
        self.spool_requested = False
        self.phase = "idle"
        self.stop_reason: str | None = None
        self._generation = 0
        self._stop_requested = threading.Event()
        self._lock = threading.RLock()
        self.motion_token = None
        self.min_free_gb = 10.0
        self.session_root: Path | None = None
        self.session_id: str | None = None
        self.session_started: float | None = None
        self.next_episode_by_task = dict.fromkeys(EPISODE_GROUPS, 1)
        self.active_episode: dict | None = None
        self.last_discarded: dict | None = None
        self.last_episode: dict | None = None
        self.allowed_storage_root = storage_root or Path(os.environ.get("OPENARM_DATASET_ROOT", "/home/nvidia/datasets"))
        self.storage_mountpoint = None
        self.storage_uuid = None
        storage_config = root / "config" / "recording_storage.json"
        if storage_root is None and storage_config.exists():
            config = json.loads(storage_config.read_text(encoding="utf-8"))
            self.allowed_storage_root = Path(config["storage_root"])
            self.storage_mountpoint = Path(config["mountpoint"])
            self.storage_uuid = str(config["uuid"])
            if (not self.allowed_storage_root.is_absolute() or not self.storage_mountpoint.is_absolute()
                    or self.storage_mountpoint.resolve() not in self.allowed_storage_root.resolve().parents
                    or not self.storage_uuid):
                raise ValueError("移动硬盘保存配置无效")
        self.session_base = self.allowed_storage_root / "openarm_harvest_sessions"
        self.camera_status_path = Path("/tmp/openarm-rgbd-camera-status.json")
        self.session_state_path = runtime_dir / "active-session.json"
        self._restore_session()

    def _restore_session(self) -> None:
        """Recover the batch and any episode still awaiting its operator label."""
        try:
            state = json.loads(self.session_state_path.read_text(encoding="utf-8"))
            root = Path(state["session_root"])
            if not root.is_dir() or not (root / "episodes").is_dir():
                return
            self._load_session(root, recovery_episode=state.get("active_episode"),
                               recovery_numbers=state.get("next_episode_by_task"))
        except (OSError, KeyError, TypeError, ValueError, json.JSONDecodeError):
            return

    def _storage_error(self) -> str | None:
        if self.storage_mountpoint is None:
            return None
        try:
            result = subprocess.run(
                ["findmnt", "--json", "--target", str(self.storage_mountpoint),
                 "--output", "TARGET,UUID"], capture_output=True, text=True, timeout=2, check=True)
            mounted = json.loads(result.stdout)["filesystems"][0]
            if (Path(mounted["target"]).resolve() == self.storage_mountpoint.resolve()
                    and str(mounted.get("uuid", "")).lower() == self.storage_uuid.lower()):
                return None
        except (OSError, subprocess.SubprocessError, ValueError, KeyError, IndexError):
            pass
        return f"采集硬盘未就绪，请连接并挂载指定硬盘至 {self.storage_mountpoint}（UUID {self.storage_uuid}）"

    def _require_storage(self) -> None:
        error = self._storage_error()
        if error:
            raise ValueError(error)

    def _safe_storage_path(self, value: str | Path, *, create: bool = False) -> Path:
        self._require_storage()
        path = Path(value).expanduser()
        if not path.is_absolute():
            raise ValueError("Jetson 保存目录必须使用绝对路径")
        path = path.resolve(strict=False)
        allowed = self.allowed_storage_root.resolve()
        if path != allowed and allowed not in path.parents:
            raise ValueError(f"保存目录必须位于 {allowed} 内")
        if create:
            path.mkdir(parents=True, exist_ok=True)
        if not path.is_dir():
            raise ValueError(f"目录不存在：{path}")
        if not os.access(path, os.W_OK):
            raise ValueError(f"目录不可写：{path}")
        return path

    def _read_episode_sequence(self, root: Path) -> dict:
        path = root / ".episode-sequence.json"
        if not path.exists():
            return {"schema_version": 1, "batch_uid": uuid.uuid4().hex, "next_episode_by_task": {}}
        value = json.loads(path.read_text(encoding="utf-8"))
        if (not isinstance(value, dict) or not isinstance(value.get("batch_uid"), str)
                or not isinstance(value.get("next_episode_by_task"), dict)
                or any(type(n) is not int or n < 1 for n in value["next_episode_by_task"].values())):
            raise ValueError("批次编号账本损坏；请修复后继续，不能重用历史编号")
        return value

    def _persist_episode_sequence(self) -> None:
        """Keep a durable high-water mark even after data is archived or deleted."""
        value = self._read_episode_sequence(self.session_root)
        numbers = value["next_episode_by_task"]
        for group, number in self.next_episode_by_task.items():
            numbers[group] = max(numbers.get(group, 1), number)
        if self.active_episode:
            group = self.active_episode.get("task_group") or self._task_group(str(self.active_episode.get("task", "")))
            try:
                number = int(self.active_episode.get("episode_number") or
                             str(self.active_episode.get("episode_id", "")).rsplit("_", 1)[-1])
            except (TypeError, ValueError):
                number = self.next_episode_by_task.get(group, 1)
            numbers[group] = max(numbers.get(group, 1), number + 1)
        self._write_json(self.session_root / ".episode-sequence.json", value)

    def _load_session(self, root: Path, *, recovery_episode: dict | None = None,
                      recovery_numbers: dict | None = None) -> None:
        root = self._safe_storage_path(root)
        manifest_path = root / "session.json"
        episodes_root = root / "episodes"
        if not manifest_path.is_file() or not episodes_root.is_dir():
            raise ValueError("所选目录不是有效的 OpenArm 采集批次")
        manifest = json.loads(manifest_path.read_text(encoding="utf-8"))
        if not isinstance(manifest, dict):
            raise ValueError("采集批次元数据必须是 JSON 对象")
        sequence = self._read_episode_sequence(root)
        self.session_root = root
        self.session_id = str(manifest.get("session_id") or root.name)
        self.session_started = float(manifest.get("session_started_unix_s") or root.stat().st_mtime)
        self.session_base = root.parent
        self.last_discarded = None
        self.last_episode = None
        self.active_episode = None
        self.next_episode_by_task = dict.fromkeys(EPISODE_GROUPS, 1)
        for numbers in (sequence["next_episode_by_task"], recovery_numbers or {}):
            for group, number in numbers.items():
                if group in self.next_episode_by_task and type(number) is int and number > 0:
                    self.next_episode_by_task[group] = max(self.next_episode_by_task[group], number)
        # Old sessions may still contain identities whose directories were removed.
        for episode in manifest.get("episodes", []):
            if not isinstance(episode, dict):
                continue
            group, number = episode.get("task_group"), episode.get("episode_number")
            if group in self.next_episode_by_task and type(number) is int and number > 0:
                self.next_episode_by_task[group] = max(self.next_episode_by_task[group], number + 1)
        pending = {}
        if isinstance(recovery_episode, dict):
            pending[str(recovery_episode.get("episode_root", ""))] = recovery_episode
        for metadata in episodes_root.rglob("episode.pending.json"):
            try:
                value = json.loads(metadata.read_text(encoding="utf-8"))
                previous = pending.get(str(metadata.parent), {})
                if isinstance(value, dict) and int(value.get("pending_revision", 0)) >= int(previous.get("pending_revision", 0)):
                    pending[str(metadata.parent)] = value
            except (OSError, ValueError):
                continue
        for path, episode in sorted(pending.items()):
            directory = Path(path).resolve()
            if (episodes_root.resolve() not in directory.parents or not directory.is_dir()
                    or (directory / "episode.json").exists()):
                continue
            try:
                group = directory.parent.name
                number = int(directory.name.removeprefix("episode_"))
                if group not in self.next_episode_by_task:
                    continue
                episode.update(episode_root=str(directory), lerobot_root=str(directory / "lerobot"),
                               task_group=group, episode_number=number)
                episode.setdefault("capture_interrupted", "recorder manager restarted before episode was saved")
                episode.setdefault("capture_ended_unix_s", episode.get("stop_requested_unix_s", time.time()))
                self.active_episode = episode
                self.dataset_root = str(directory / "lerobot")
                self.phase = "awaiting_result"
                self.stop_reason = episode.get("stop_reason") or episode["capture_interrupted"]
                break
            except (TypeError, ValueError):
                continue
        for metadata in episodes_root.rglob("episode.json"):
            try:
                episode = json.loads(metadata.read_text(encoding="utf-8"))
                if not isinstance(episode, dict):
                    continue
                group = str(episode.get("task_group") or self._task_group(str(episode.get("task", ""))))
                number = int(str(episode.get("episode_id", "")).rsplit("_", 1)[-1])
                if group in self.next_episode_by_task:
                    self.next_episode_by_task[group] = max(self.next_episode_by_task[group], number + 1)
            except (OSError, ValueError, TypeError, json.JSONDecodeError):
                continue
        for group in self.next_episode_by_task:
            for directory in (episodes_root / group).glob("episode_*"):
                if self.active_episode and str(directory) == self.active_episode["episode_root"]:
                    continue
                try:
                    number = int(directory.name.removeprefix("episode_"))
                    self.next_episode_by_task[group] = max(self.next_episode_by_task[group], number + 1)
                except ValueError:
                    continue
        if self.active_episode:
            self.next_episode_by_task[self.active_episode["task_group"]] = self.active_episode["episode_number"]
        # Reopening an intentionally closed batch is explicit and recoverable.
        manifest["session_ended_unix_s"] = None
        self._write_json(manifest_path, manifest)
        self._persist_session()

    def session_catalog(self) -> dict:
        self._require_storage()
        sessions = []
        allowed = self.allowed_storage_root.resolve()
        for manifest_path in allowed.rglob("session.json"):
            root = manifest_path.parent
            try:
                value = json.loads(manifest_path.read_text(encoding="utf-8"))
                if not isinstance(value, dict):
                    continue
                if not (root / "episodes").is_dir():
                    continue
                counts = dict.fromkeys(GROUP_SIDES, 0)
                for metadata in (root / "episodes").rglob("episode.json"):
                    try:
                        episode = json.loads(metadata.read_text(encoding="utf-8"))
                        if not isinstance(episode, dict):
                            continue
                        group = str(episode.get("task_group", ""))
                        if group in counts:
                            counts[group] += 1
                    except (OSError, json.JSONDecodeError):
                        continue
                sessions.append({
                    "session_id": str(value.get("session_id") or root.name),
                    "session_root": str(root),
                    "session_started_unix_s": value.get("session_started_unix_s", root.stat().st_mtime),
                    "closed": value.get("session_ended_unix_s") is not None,
                    "episode_counts": counts,
                })
            except (OSError, json.JSONDecodeError):
                continue
        sessions.sort(key=lambda item: float(item["session_started_unix_s"]), reverse=True)
        return {
            "ok": True,
            "allowed_storage_root": str(allowed),
            "default_storage_base": str(self.session_base),
            "current_session_root": None if self.session_root is None else str(self.session_root),
            "sessions": sessions[:100],
            **self.status(),
        }

    def _persist_session(self) -> None:
        if self.session_root is None:
            self.session_state_path.unlink(missing_ok=True)
            return
        self._persist_episode_sequence()
        self._write_json(self.session_state_path, {
            "session_id": self.session_id, "session_root": str(self.session_root),
            "session_started_unix_s": self.session_started,
            "next_episode_by_task": self.next_episode_by_task,
            "active_episode": self.active_episode,
        })

    def _persist_pending_episode(self) -> None:
        """Keep both local episode evidence and the runtime recovery pointer."""
        if self.active_episode is None:
            return
        self.active_episode["pending_revision"] = int(self.active_episode.get("pending_revision", 0)) + 1
        errors = []
        try:
            self._write_json(Path(self.active_episode["episode_root"]) / "episode.pending.json", self.active_episode)
        except (OSError, KeyError) as exc:
            errors.append(str(exc))
        try:
            self._persist_session()
        except OSError as exc:
            errors.append(str(exc))
        if errors:
            self.active_episode["metadata_error"] = "; ".join(errors)
            self.last_log = (self.last_log + "\n待保存记录写入失败，保留本条供重试：" + "; ".join(errors))[-4000:]
            raise OSError("; ".join(errors))

    def _preserve_pending_episode(self) -> None:
        try:
            self._persist_pending_episode()
        except OSError:
            pass  # Keep the episode open in memory; never advance on a write failure.

    @synchronized
    def status(self) -> dict:
        process = self.process
        process_alive = process is not None and process.poll() is None
        # The process exiting does NOT mean its camera files and metadata
        # have finished sealing. Keep the batch locked until finalization.
        running = process_alive or self.active_episode is not None or getattr(self, "_finalizing", False)
        if not running:
            self.active_marker.unlink(missing_ok=True)
            if self.dataset_root and not Path(self.dataset_root).exists():
                self.dataset_root = None
            if self.phase in {"starting", "recording", "stopping"}:
                returncode = None if process is None else process.returncode
                cancelled_start = bool(self.stop_reason and self.stop_reason.endswith(" during startup"))
                self.phase = "idle" if returncode in {None, 0} or cancelled_start else "error"
        free_gb = self._free_gb()
        # Compute duration on the recorder host; the console clock may differ.
        recording_start = (self.active_episode or {}).get("recording_started_unix_s")
        recording_elapsed = (max(0.0, time.time() - float(recording_start))
                             if self.phase == "recording" and recording_start is not None else None)
        hub = getattr(self, "trace_hub", None)
        return {"running": running, "phase": self.phase,
                "trace_observed_last_2s": hub.recent_counts() if hub is not None else {},
                "recording_elapsed_s": recording_elapsed,
                "recording_policy": "manual_result",
                "supports_discard": True, "last_discarded": self.last_discarded,
                "pairing_version": 1, "waiting_for": list(self.waiting),
                "recording_active": process_alive and self.phase == "recording",
                "capture_interrupted": (self.active_episode or {}).get("capture_interrupted"),
                "stop_reason": self.stop_reason, "free_gb": round(free_gb, 1),
                "started_unix_s": self.started, "dataset_root": self.dataset_root,
                "last_log": self.last_log[-240:],
                "session_id": self.session_id,
                "session_root": None if self.session_root is None else str(self.session_root),
                "session_started_unix_s": self.session_started,
                "next_episode_by_task": dict(self.next_episode_by_task),
                "active_episode": dict(self.active_episode) if self.active_episode else None,
                "last_episode": dict(self.last_episode) if self.last_episode else None,
                "task_statistics": self._task_statistics(),
                "supported_tasks": list(TASK_GROUPS),
                "camera_health": self._camera_health()}

    def _free_gb(self):
        if self._storage_error():
            return 0.0
        # A chosen directory may be a different mounted disk.
        path = self.session_root or self.allowed_storage_root
        while not path.exists() and path != path.parent:
            path = path.parent
        return shutil.disk_usage(path).free / (1024 ** 3)

    def _task_statistics(self) -> dict:
        """Return persisted result counts, never UI click counts.

        The host may restart at any time.  Scanning sealed episode metadata
        makes the displayed counters recoverable and ensures only successfully
        finalized, valid episodes contribute to the large training counter.
        """
        values = {group: {"valid_success": 0, "failure": 0, "aborted": 0}
                  for group in GROUP_SIDES}
        if self.session_root is None:
            return values
        for directory, children, files in os.walk(self.session_root / "episodes"):
            if "episode.json" not in files:
                continue
            # A sealed episode's descendants contain capture data.
            children.clear()
            metadata = Path(directory) / "episode.json"
            try:
                episode = json.loads(metadata.read_text(encoding="utf-8"))
                if not isinstance(episode, dict):
                    continue
            except (OSError, json.JSONDecodeError):
                continue
            task = str(episode.get("task", ""))
            side = self._task_group(task)
            if side not in values:
                continue
            result = episode.get("result")
            if result == "success" and episode.get("valid") is True:
                values[side]["valid_success"] += 1
            elif result == "failure":
                values[side]["failure"] += 1
            elif result == "aborted":
                values[side]["aborted"] += 1
        return values

    @staticmethod
    def _task_group(task: str) -> str:
        for code, group in TASK_GROUPS.items():
            if task == code or task.startswith(code + ". "):
                return group
        return "test"

    def _camera_health(self) -> dict:
        try:
            value = json.loads(self.camera_status_path.read_text(encoding="utf-8"))
            age_s = time.time() - float(value.get("updated_unix_s", 0))
            cameras = value.get("cameras", {})
            healthy = 0 <= age_s <= 5 and set(cameras) == {"left_wrist", "right_wrist", "chest"} and all(
                bool(cameras[role].get("healthy")) for role in cameras)
            return {"ok": healthy, "age_s": round(age_s, 1), "detail": value}
        except Exception as exc:
            return {"ok": False, "age_s": None, "error": str(exc)}

    def _write_json(self, path: Path, value: dict) -> None:
        if self.allowed_storage_root.resolve() in path.resolve().parents:
            self._require_storage()
        path.parent.mkdir(parents=True, exist_ok=True)
        temporary = path.with_suffix(path.suffix + ".tmp")
        temporary.write_text(json.dumps(value, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
        temporary.replace(path)

    def _write_session_manifest(self) -> None:
        if self.session_root is None:
            return
        manifest_path = self.session_root / "session.json"
        previous = json.loads(manifest_path.read_text(encoding="utf-8")) if manifest_path.exists() else {}
        episodes = []
        for metadata in sorted((self.session_root / "episodes").rglob("episode.json")):
            try:
                episodes.append(json.loads(metadata.read_text(encoding="utf-8")))
            except (OSError, json.JSONDecodeError):
                continue
        self._write_json(self.session_root / "session.json", {
            "schema_version": 1,
            "session_id": self.session_id,
            "session_started_unix_s": self.session_started,
            "session_ended_unix_s": None,
            "storage_contract": (
                "Each episode contains 30 Hz OpenArm state/action staging plus "
                "lossless RGB-D sidecars; convert and validate before official training."
            ),
            "episode_layout": {
                "left_pick": "episodes/left_pick/episode_NNNN",
                "right_pull": "episodes/right_pull/episode_NNNN",
                "right_push": "episodes/right_push/episode_NNNN",
                "left": "episodes/left/episode_NNNN",
                "right": "episodes/right/episode_NNNN",
                "test": "episodes/test/episode_NNNN (not formal training data)",
            },
            "camera_roles": ["left_wrist", "right_wrist", "chest"],
            "episodes": episodes,
            "archives": previous.get("archives", []),
        })

    def _drain_loop(
        self,
        process: subprocess.Popen[bytes],
        master: int,
        generation: int,
        episode_log_path: Path | None,
    ) -> None:
        try:
            self._drain_output(process, master, generation, episode_log_path)
        finally:
            os.close(master)
            with self._lock:
                if self.pty_master == master:
                    self.pty_master = None

    def _drain_output(self, process, master, generation, episode_log_path):
        """Continuously drain the PTY so logging can never block recording."""
        while process.poll() is None or select.select([master], [], [], 0)[0]:
            if generation != self._generation:
                return
            if not select.select([master], [], [], 0.25)[0]:
                continue
            try:
                chunk = os.read(master, 4096).decode(errors="replace")
            except OSError:
                break
            with self._lock:
                self.last_log = (self.last_log + chunk)[-4000:]
            self.log_path.parent.mkdir(parents=True, exist_ok=True)
            with self.log_path.open("a", encoding="utf-8") as log:
                log.write(chunk)
            # Keep the exact recorder output beside the episode as well.  The
            # global record-last.log is overwritten by the next recording and
            # cannot explain an older failed seal during dataset review.
            if episode_log_path is not None:
                with episode_log_path.open("a", encoding="utf-8") as log:
                    log.write(chunk)

    def _activate_depth_spool(self, dataset_path: Path, generation: int) -> None:
        """Enable depth only after LeRobot has claimed its empty root."""
        deadline = time.monotonic() + 30.0
        while time.monotonic() < deadline:
            if (generation != self._generation or self._stop_requested.is_set()
                    or self.process is None or self.process.poll() is not None):
                return
            if dataset_path.is_dir():
                with self._lock:
                    if self._stop_requested.is_set() or generation != self._generation:
                        return
                    roles = (self.active_episode or {}).get("camera_roles", list(self.camera_roles))
                    if not self.spool_requested:
                        self._write_json(dataset_path / "capture-config.json", {
                            "schema_version": 1, "camera_roles": roles, "pairing_version": 1,
                        })
                        if self.active_episode is not None:
                            self.trace_error = None
                            try:
                                if getattr(self, "trace_hub", None) is not None:
                                    self.trace_capture = self.trace_hub.begin(dataset_path)
                                else:
                                    self.trace_error = "诊断监听器未启动"
                            except OSError as exc:
                                self.trace_error = str(exc)
                        temporary = self.active_marker.with_suffix(".tmp")
                        temporary.write_text(str(dataset_path) + "\n", encoding="utf-8")
                        temporary.replace(self.active_marker)
                        self.spool_requested = True
                    self.waiting = readiness(dataset_path, time.time_ns(), roles)
                    if not self.waiting:
                        self._write_json(dataset_path / "capture-ready.json", {"unix_ns": time.time_ns()})
                        self.phase = "recording"
                        if self.active_episode is not None:
                            self.active_episode["recording_started_unix_s"] = time.time()
                            self._preserve_pending_episode()
                        return
            time.sleep(0.05)
        with self._lock:
            if generation == self._generation and not self._stop_requested.is_set():
                self._request_stop("准备超时，等待：" + "、".join(self.waiting))

    def _finalize_episode(self, returncode: int | None) -> None:
        episode = self.active_episode
        if episode is None:
            return
        if episode.get("requested_result") == "discard":
            self._move_to_trash(episode)
            return
        ended = episode.setdefault("capture_ended_unix_s", time.time())
        requested = episode.get("requested_result")
        result = requested if requested in {"success", "failure", "aborted"} else None
        if result is None:
            episode.setdefault("capture_interrupted", self.stop_reason or f"recorder exited (code {returncode}) before operator saved result")
        end_health = self._camera_health()
        requested_start = float(episode["started_unix_s"])
        recording_start = float(episode.get("recording_started_unix_s", requested_start))
        recording_stop = float(episode.get("stop_requested_unix_s", ended))
        # Global health is a lagging snapshot and may describe the previous
        # episode. Eligibility requires this dataset's writer-close receipt.
        spool = {}
        dataset = Path(episode.get("lerobot_root", Path(episode["episode_root"]) / "lerobot"))
        try:
            spool = json.loads((dataset / "rgbd-complete.json").read_text())
        except (OSError, ValueError):
            pass
        spool_written = spool.get("written", {})
        spool_drop = spool.get("dropped", {})
        roles = episode.get("camera_roles", list(self.camera_roles))
        frame_values = [int(spool_written.get(role, 0)) for role in roles]
        frame_spread = max(frame_values) - min(frame_values) if frame_values else 0
        # "valid" is a collection eligibility flag, not a claim that the
        # grasp succeeded.  A successful operator label is necessary but not
        # sufficient: all selected source streams must have frames, be healthy,
        # and report no camera-owner queue loss.  Full OpenArm validation and
        # RGB-D-to-LeRobot conversion remain an explicit offline step.
        try:
            if spool.get("dataset_root") != str(dataset):
                raise ValueError("本条相机写入完成回执缺失或不匹配")
            plan, _ = analyze(dataset, roles, episode.get("stop_unix_ns"))
            quality = plan["quality"]
            extra = []
            if min(frame_values, default=0) < 30:
                extra.append("相机有效帧不足 30 帧")
            if episode.get("capture_interrupted") or returncode != 0:
                extra.append(episode.get("capture_interrupted") or f"关节记录退出码 {returncode}")
            extra.extend([] if (dataset / "capture-ready.json").is_file() else ["本条未完成准备"])
            if extra:
                quality["message"] = ("数据不完整，建议复核或补录" if quality["usable"] else quality["message"]) + "；" + "；".join(extra)
                quality["usable"] = False
                quality["errors"].extend(extra)
            # Diagnostic failures never change operator labels or sync eligibility.
            trace = getattr(self, "trace_capture", None)
            try:
                if trace is not None:
                    trace.finish()
                    self.trace_capture = None
                diagnostics = export_trace(dataset, plan, (trace.error if trace else None)
                                           or getattr(self, "trace_error", None), retain_pending=True)
                quality["diagnostic_report"] = "sync-diagnostics.json"
                faults = diagnostics["anomalies"]
                if faults:
                    quality["message"] += "；最早异常环节：" + "、".join(f["first_abnormal"] for f in faults)
            except Exception as exc:
                quality["diagnostic_error"] = str(exc)
            self._write_json(dataset / PAIR_FILE, plan)
        except (OSError, ValueError, TypeError, KeyError) as exc:
            quality = {"usable": False, "message": f"数据不完整，建议复核或补录：{exc}"}
        valid = result == "success" and quality["usable"]
        episode.update({
            "ended_unix_s": ended,
            "startup_duration_s": round(max(0.0, recording_start - requested_start), 3),
            "duration_s": round(max(0.0, recording_stop - recording_start), 3),
            "finalization_duration_s": round(max(0.0, ended - recording_stop), 3),
            "result": result,
            "valid": valid, "data_quality": quality,
            "recorder_returncode": returncode,
            "stop_reason": self.stop_reason,
            "camera_health_at_end": end_health,
            "rgbd_spool_frame_count": dict(spool_written),
            "rgbd_spool_frame_spread": frame_spread,
            "rgbd_writer_receipt": spool,
            "collection_eligibility": "eligible" if valid else "needs_offline_review",
        })
        if result == "failure" and not episode.get("failure_code"):
            episode["failure_code"] = "unspecified_failure"
        if result is None:
            self.phase = "awaiting_result"
            self._preserve_pending_episode()
            return
        episode["finalized_unix_s"] = time.time()
        episode.pop("metadata_error", None)
        self._write_json(Path(episode["episode_root"]) / "episode.json", episode)
        if quality.get("diagnostic_report") and not diagnostics.get("capture_error"):
            try:
                (dataset / RAWFILE).unlink(missing_ok=True)
            except OSError as exc:
                self.last_log += f"\n诊断报告已保存，完整元数据暂留：{exc}"
        self.last_episode = dict(episode)
        self.active_episode = None
        group = str(episode.get("task_group") or self._task_group(str(episode.get("task", ""))))
        number = int(episode.get("episode_number") or episode["episode_id"].rsplit("_", 1)[-1])
        self.next_episode_by_task[group] = max(self.next_episode_by_task[group], number + 1)
        self.phase = "idle" if returncode in {None, 0} else "error"
        # episode.json is the durable commit. A stale pending file or session
        # summary must never resurrect or save this same episode twice.
        try:
            (Path(episode["episode_root"]) / "episode.pending.json").unlink(missing_ok=True)
            self._write_session_manifest()
            self._persist_session()
        except OSError as exc:
            self.last_log = (self.last_log + f"\n本条已保存；批次摘要更新失败，可从 episode.json 恢复：{exc}")[-4000:]
        self._release_motion_lock()

    def _motion_request(self, command, **fields):
        # Independent of ROS/Python environments; the gateway owns all motion.
        with tempfile.TemporaryDirectory(prefix="collection_ctl_") as directory:
            with socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM) as client:
                client.bind(str(Path(directory) / "client.sock")); client.settimeout(2.0)
                client.sendto(json.dumps({"command": command, **fields}).encode(), "/tmp/openarm_remote_runtime.sock")
                result = json.loads(client.recv(32768))
        if "error" in result:
            raise RuntimeError(result["error"])
        return result

    def _release_motion_lock(self):
        if self.motion_token:
            try:
                self._motion_request("collection_end", token=self.motion_token)
                self.motion_token = None
            except (OSError, ValueError, RuntimeError) as exc:
                self.last_log += f"\n录制锁释放未确认，下一次录制前重试：{exc}"

    def _clear_marker_when_recording_exits(self, process: subprocess.Popen[bytes], generation: int) -> None:
        """Never leave a camera spool attached to a completed episode."""
        returncode = process.wait()
        tail_deadline = time.monotonic() + 2.05
        if generation == self._generation:
            with self._lock:
                self.active_marker.unlink(missing_ok=True)
                self.phase = "stopping"
                if self.active_episode is not None:
                    self.active_episode.setdefault("capture_ended_unix_s", time.time())
                    if not self.active_episode.get("requested_result"):
                        self.active_episode.setdefault("capture_interrupted", self.stop_reason or f"recorder exited (code {returncode}) before operator saved result")
                    self._preserve_pending_episode()
                dataset = Path(self.dataset_root) if self.dataset_root else None
            deadline = time.monotonic() + 12.0
            while dataset and self.spool_requested and not (dataset / "rgbd-complete.json").exists():
                if time.monotonic() >= deadline:
                    # fsync on the removable drive can outlast the health heartbeat.
                    try:
                        owner = json.loads((dataset / "camera-owner.json").read_text())["pid"]
                        cmd = (Path("/proc") / str(int(owner)) / "cmdline").read_bytes()
                        if b"jetson_orbbec_rgbd_service.py" in cmd and not self.error_marker.exists():
                            time.sleep(.2)
                            continue
                    except (OSError, ValueError, KeyError):
                        pass
                    health = self._camera_health()
                    if (health.get("age_s") is None or health["age_s"] > 5
                            or health.get("detail", {}).get("spool_root") != str(dataset)):
                        break
                time.sleep(.1)
            if getattr(self, "trace_capture", None) is not None:
                time.sleep(max(0, tail_deadline-time.monotonic()))
            with self._lock:
                if generation != self._generation:
                    return
                try:
                    self._finalize_episode(returncode)
                except Exception as exc:
                    self.last_log += f"\n封装元数据失败，保留文件供恢复：{exc}"
                    self.phase = "awaiting_result"
                    if self.active_episode is not None:
                        self.active_episode["metadata_error"] = str(exc)
                        self._preserve_pending_episode()
                finally:
                    if getattr(self, "trace_capture", None) is not None:
                        self.trace_capture.finish()
                        self.trace_capture = None
                    self._finalizing = False
                    self._release_motion_lock()

    def _force_stop_after_timeout(self, process: subprocess.Popen[bytes], generation: int) -> None:
        """Escalate only the recorder process group if graceful q is ignored."""
        try:
            # A valid LeRobot shutdown may need several seconds to flush
            # parquet/video metadata and the three lossless RGB-D sidecars.
            # The UI already acknowledges the click immediately and displays
            # the STOPPING state, so allow that flush to finish cleanly before
            # escalating to SIGINT.
            process.wait(timeout=12.0)
            return
        except subprocess.TimeoutExpired:
            pass
        if generation != self._generation:
            return
        with self._lock:
            self.last_log = (self.last_log + "\nRecorder ignored q for 12 s; sent SIGINT.\n")[-4000:]
        try:
            os.killpg(process.pid, signal.SIGINT)
            process.wait(timeout=2.0)
            return
        except (ProcessLookupError, subprocess.TimeoutExpired):
            pass
        try:
            os.killpg(process.pid, signal.SIGTERM)
        except ProcessLookupError:
            pass

    @synchronized
    def _request_stop(self, reason: str) -> bool:
        process = self.process
        first_request = not self._stop_requested.is_set()
        if first_request:
            self.stop_reason = f"{reason} during startup" if self.phase == "starting" else reason
            if self.active_episode is not None:
                stop_wall = time.time_ns()
                stop_mono = time.monotonic_ns()
                self.active_episode.setdefault("stop_unix_ns", stop_wall)
                emit("stop", self.active_episode["stop_unix_ns"], at=stop_mono)
                self.active_episode.setdefault("stop_requested_unix_s", self.active_episode["stop_unix_ns"] / 1e9)
                if not self.active_episode.get("requested_result"):
                    self.active_episode.setdefault("capture_interrupted", self.stop_reason)
                self._preserve_pending_episode()
        if process is None or process.poll() is not None:
            self.active_marker.unlink(missing_ok=True)
            return False
        with self._lock:
            was_starting = self.phase == "starting"
            if self.active_episode is not None and "stop_requested_unix_s" not in self.active_episode:
                self.active_episode["stop_requested_unix_s"] = time.time()
        self._stop_requested.set()
        self.active_marker.unlink(missing_ok=True)
        with self._lock:
            self.phase = "stopping"
        if first_request and was_starting:
            # LeRobot initializes its keyboard handler late and flushes input;
            # a q sent during STARTING can therefore be lost.  There is no
            # active episode to finalize yet, so cancel the exact recorder
            # process group immediately instead of making the operator wait.
            try:
                os.killpg(process.pid, signal.SIGTERM)
            except ProcessLookupError:
                pass
            return True
        if first_request and self.pty_master is not None:
            try:
                os.write(self.pty_master, b"q")
            except OSError:
                os.killpg(process.pid, signal.SIGINT)
            threading.Thread(target=self._force_stop_after_timeout,
                             args=(process, self._generation), daemon=True,
                             name="record-stop-timeout").start()
        return True

    def _monitor(self, process: subprocess.Popen[bytes], dataset_path: Path, generation: int) -> None:
        """Stop on low disk, camera/spool error, or deletion of an active root."""
        root_seen = False
        while process.poll() is None and generation == self._generation:
            storage_error = self._storage_error()
            if storage_error:
                self._request_stop(storage_error)
                return
            root_seen = root_seen or dataset_path.exists()
            if root_seen and not dataset_path.exists():
                self._request_stop("dataset directory was removed while recording")
                return
            free_gb = self._free_gb()
            if free_gb < self.min_free_gb:
                self._request_stop(f"automatic stop: only {free_gb:.1f} GB free")
                return
            if self.error_marker.exists():
                try:
                    reason = self.error_marker.read_text(encoding="utf-8").strip()
                except OSError:
                    reason = "camera or RGB-D spool error"
                self._request_stop(reason or "camera or RGB-D spool error")
                return
            camera_health = self._camera_health()
            if self.phase == "recording" and (camera_health.get("age_s") is None or camera_health["age_s"] > 5):
                self._request_stop("相机服务心跳中断")
                return
            if self.motion_token:
                try:
                    motion = self._motion_request("status")
                    lease = motion.get("collection", {}).get("recording") or {}
                    if motion.get("state") != "RUNNING" or motion.get("fault_bits") or lease.get("token") != self.motion_token:
                        self._request_stop("automatic stop: collection motion control lost")
                        return
                except (OSError, ValueError, RuntimeError):
                    self._request_stop("automatic stop: collection motion status unavailable")
                    return
            self._stop_requested.wait(1.0)
            if self._stop_requested.is_set():
                return

    @synchronized
    def start(self, *, dataset_root: str | None = None, task: str | None = None) -> dict:
        self._require_storage()
        if (self.process is not None and self.process.poll() is None) or getattr(self, "_finalizing", False) or self.phase == "awaiting_result":
            return {"ok": False, "error": "recording is already running", **self.status()}
        free_gb = self._free_gb()
        if free_gb < 20.0:
            return {"ok": False, "error": f"only {free_gb:.1f} GB free; 20 GB required", **self.status()}
        if dataset_root is None:
            stamp = time.strftime("%Y%m%d_%H%M%S")
            self.dataset_root = str(self.allowed_storage_root / f"openarm_rgbd_{stamp}")
        else:
            destination = Path(dataset_root).resolve()
            if self.allowed_storage_root.resolve() not in destination.parents:
                raise ValueError(f"保存目录必须位于 {self.allowed_storage_root} 内")
            self.dataset_root = str(destination)
        self._generation += 1
        generation = self._generation
        self._stop_requested.clear()
        self.active_marker.unlink(missing_ok=True)
        self.error_marker.unlink(missing_ok=True)
        self.spool_requested = False
        self.waiting = ["关节状态", "遥操指令", *(LABEL[r] for r in self.camera_roles)]
        self.phase, self.stop_reason = "starting", None
        master, slave = pty.openpty()
        plugin_root = str(self.root / "lerobot_robot_openarm_bridge")
        python_path = os.environ.get("PYTHONPATH", "")
        env = os.environ | {
            "DATASET_ID": "openarm/mushroom-rgbd",
            "DATASET_ROOT": self.dataset_root,
            "TASK": task or "bimanual mushroom harvesting teleoperation",
            # LeRobot discovers locally developed robot types from import
            # paths. Make this explicit for manager-spawned (non-shell) jobs.
            "PYTHONPATH": plugin_root + (":" + python_path if python_path else ""),
        }
        command = [str(self.root / "scripts" / "record_jetson_rgbd_dataset.sh")]
        # Prepare all log files before spawning. A permissions/disk error must
        # not leave a live child with no cleanup or stop-monitor threads.
        try:
            self.log_path.parent.mkdir(parents=True, exist_ok=True)
            self.log_path.write_text("", encoding="utf-8")
            episode_log_path = None
            if self.active_episode is not None:
                episode_log_path = Path(self.active_episode["episode_root"]) / "recorder.log"
                episode_log_path.write_text("", encoding="utf-8")
            self.process = subprocess.Popen(command, stdin=slave, stdout=slave, stderr=slave,
                                            cwd=self.root, env=env, start_new_session=True)
        except Exception:
            os.close(master)
            self.phase = "error"
            raise
        finally:
            os.close(slave)
        self._finalizing = True
        self.pty_master, self.started, self.last_log = master, time.time(), "starting"
        process = self.process
        assert process is not None
        threading.Thread(target=self._drain_loop, args=(process, master, generation, episode_log_path),
                         daemon=True, name="record-log-drain").start()
        # Do not block the UI/start request: package imports can take longer
        # than camera setup.  The helper waits in the background and activates
        # raw depth only once LeRobot has created the root itself.
        dataset_path = Path(self.dataset_root)
        threading.Thread(target=self._activate_depth_spool, args=(dataset_path, generation),
                         daemon=True, name="depth-spool-activation").start()
        threading.Thread(target=self._clear_marker_when_recording_exits, args=(process, generation),
                         daemon=True, name="depth-spool-cleanup").start()
        threading.Thread(target=self._monitor, args=(process, dataset_path, generation),
                         daemon=True, name="record-health-monitor").start()
        return {"ok": True, **self.status()}

    @synchronized
    def start_session(self, mode: str = "continue", storage_base: str = "", session_root: str = "") -> dict:
        if self.status()["running"]:
            return {"ok": False, "error": "cannot create a session while an episode is running", **self.status()}
        if mode == "continue" and self.session_root is not None:
            return {"ok": True, "message": "existing session retained", **self.status()}
        if mode == "select":
            if not session_root:
                return {"ok": False, "error": "选择已有批次时必须提供目录", **self.status()}
            self._load_session(Path(session_root))
            return {"ok": True, "message": "selected session loaded", **self.status()}
        if mode not in {"new", "continue"}:
            return {"ok": False, "error": "session mode must be continue, new, or select", **self.status()}
        if mode == "continue" and self.session_root is None:
            catalog = self.session_catalog()["sessions"]
            if catalog:
                self._load_session(Path(catalog[0]["session_root"]))
                return {"ok": True, "message": "latest session resumed", **self.status()}
        if storage_base:
            self.session_base = self._safe_storage_path(storage_base, create=True)
        else:
            self.session_base = self._safe_storage_path(self.session_base, create=True)
        stamp = time.strftime("%Y%m%d_%H%M%S")
        self.session_id = f"mushroom_harvest_{stamp}"
        self.session_root = self.session_base / self.session_id
        suffix = 1
        while self.session_root.exists():
            self.session_root = self.session_base / f"{self.session_id}_{suffix:02d}"
            suffix += 1
        self.session_id = self.session_root.name
        self.session_started = time.time()
        self.next_episode_by_task = dict.fromkeys(EPISODE_GROUPS, 1)
        self.last_discarded = None
        self.last_episode = None
        self.session_root.mkdir(parents=True, exist_ok=False)
        episodes_root = self.session_root / "episodes"
        episodes_root.mkdir()
        for group in EPISODE_GROUPS:
            (episodes_root / group).mkdir()
        self._write_session_manifest()
        self._persist_session()
        return {"ok": True, "message": "session ready; no recording yet", **self.status()}

    @synchronized
    def start_episode(self, task: str, target: str = "") -> dict:
        self._require_storage()
        current = self.status()
        if current["running"] or self.active_episode is not None or self.phase in {"starting", "recording", "stopping"}:
            return {"ok": False, "error": "another episode is already active or finalizing", **current}
        if self.session_root is None:
            return {"ok": False, "error": "create a session first", **self.status()}
        if not task:
            return {"ok": False, "error": "task is required", **self.status()}
        health = self._camera_health()
        task_group = self._task_group(task)
        motion = None
        if task_group in GROUP_SIDES:
            self._release_motion_lock()
            token = uuid.uuid4().hex
            try:
                fields = {"side": GROUP_SIDES[task_group], "token": token}
                if task_group in {"left_pick", "right_pull", "right_push"}:
                    capability = self._motion_request("status").get("collection", {})
                    if capability.get("split_log_tasks_supported") is not True:
                        raise RuntimeError("控制器尚未支持左臂采摘/右臂分段采集，请更新并重启遥操")
                    fields["task"] = next(code for code, group in TASK_GROUPS.items() if group == task_group)
                motion = self._motion_request("collection_begin", **fields)
                self.motion_token = token
            except (OSError, ValueError, RuntimeError) as exc:
                # An acknowledgement can be lost after the lock was acquired.
                # Release only this request token; never somebody else's lock.
                try:
                    self._motion_request("collection_end", token=token)
                except (OSError, ValueError, RuntimeError):
                    pass
                return {"ok": False, "error": f"采集姿态未准备好：{exc}", **self.status()}
        episode_number = self.next_episode_by_task[task_group]
        episode_root = self.session_root / "episodes" / task_group / f"episode_{episode_number:04d}"
        # A power loss can leave a directory behind before episode.json was
        # sealed. Never crash the manager or overwrite it; advance to the next
        # free number and leave the incomplete directory for offline review.
        while episode_root.exists():
            episode_number += 1
            episode_root = self.session_root / "episodes" / task_group / f"episode_{episode_number:04d}"
        self.next_episode_by_task[task_group] = episode_number
        episode_id = f"{task_group}_episode_{episode_number:04d}"
        dataset_root = episode_root / "lerobot"
        try:
            episode_root.mkdir(parents=True, exist_ok=False)
        except Exception:
            self._release_motion_lock()
            raise
        self.last_discarded = None
        self.active_episode = {
            "schema_version": 2, "episode_id": episode_id,
            "episode_number": episode_number, "task_group": task_group,
            "arm_side": GROUP_SIDES.get(task_group),
            "episode_root": str(episode_root), "lerobot_root": str(dataset_root),
            "task": task, "target": target, "started_unix_s": time.time(),
            "camera_roles": list(self.camera_roles),
            "camera_health_at_start": health, "result": None, "valid": None,
            "failure_code": None,
            "collection_motion_at_start": motion.get("collection") if motion else None,
        }
        try:
            self._persist_pending_episode()
            response = self.start(dataset_root=str(dataset_root), task=task)
        except Exception as exc:
            self._release_motion_lock()
            self.phase = "awaiting_result"
            self.active_episode.update(capture_interrupted=f"recorder start failed: {exc}",
                                       failure_code="recorder_start_failed", error=str(exc),
                                       capture_ended_unix_s=time.time())
            self._preserve_pending_episode()
            return {"ok": False, "error": f"recorder start failed: {exc}", **self.status()}
        if not response.get("ok"):
            self._release_motion_lock()
            self.phase = "awaiting_result"
            self.active_episode.update(capture_interrupted=str(response.get("error", "recorder did not start")),
                                       capture_ended_unix_s=time.time())
            self._preserve_pending_episode()
            response = {**response, **self.status()}
        return response

    def _move_to_trash(self, episode):
        group, number = episode["task_group"], episode["episode_number"]
        if group not in EPISODE_GROUPS or type(number) is not int or number < 1:
            raise ValueError("条目编号无效")
        source = self.session_root / "episodes" / group / f"episode_{number:04d}"
        if (str(source) != episode["episode_root"] or self._safe_storage_path(source) != source
                or (source / "episode.json").exists()):
            raise ValueError("条目目录已改变或已经保存")
        dataset = source / "lerobot"
        if self.process is not None and self.process.poll() is None:
            raise RuntimeError("录制进程仍在写入，请稍后重试")
        if self.process is None:  # A restored pending episode may still have an orphaned writer.
            targets = {os.fsencode(dataset), os.fsencode(f"--dataset.root={dataset}")}
            for cmdline in Path("/proc").glob("[0-9]*/cmdline"):
                try:
                    if cmdline.parent.stat().st_uid != os.getuid():
                        continue
                    if targets.intersection(cmdline.read_bytes().split(b"\0")):
                        raise RuntimeError("本条录制进程仍在运行，目录保留在原位置")
                except (FileNotFoundError, ProcessLookupError):
                    continue
        if (dataset / "capture-config.json").exists() and not (dataset / "rgbd-complete.json").is_file():
            health = self._camera_health()
            detail = health.get("detail") or {}
            if (health.get("age_s") is None or not 0 <= health["age_s"] <= 5
                    or "spool_root" not in detail or detail["spool_root"] == str(dataset)):
                raise RuntimeError("相机写入结束待确认，文件保留在原位置，请稍后再点失败并删除")
        trace = getattr(self, "trace_capture", None)
        if trace is not None:
            trace.finish()
            self.trace_capture = None
        parent = self.session_root / ".trash" / group
        if parent.resolve() != parent:
            raise ValueError("回收站路径已改变")
        parent.mkdir(parents=True, exist_ok=True)
        destination = parent / source.name
        if destination.exists() or destination.is_symlink():
            raise ValueError("回收站中已有同编号条目")
        receipt = dict(episode_id=episode["episode_id"], original_root=str(source),
                       session_root=str(self.session_root), started_unix_s=episode["started_unix_s"], trash_root=str(destination), result="failure", discarded_unix_s=time.time())
        self._write_json(source / "discard.json", receipt)
        self._persist_episode_sequence()  # Reserve the number before the atomic move.
        source.rename(destination)
        self.next_episode_by_task[group] = max(self.next_episode_by_task[group], number + 1)
        self.last_discarded = receipt
        self.active_episode = None
        self.dataset_root = None
        self.phase = "idle"
        try:
            self._persist_session()
        except OSError as exc:
            self.last_log += f"\n已移入回收站，批次状态写入失败：{exc}"
        self._release_motion_lock()

    @synchronized
    def discard_episode(self, session_root, episode_id, started_unix_s):
        episode = self.active_episode
        last = self.last_discarded or {}
        if (episode is None and episode_id and (session_root, episode_id, started_unix_s)
                == (last.get("session_root"), last.get("episode_id"), last.get("started_unix_s"))):
            return {"ok": True, **self.status()}
        if (not episode or str(self.session_root) != session_root or not episode_id
                or episode.get("episode_id") != episode_id or not started_unix_s
                or episode.get("started_unix_s") != started_unix_s):
            return {"ok": False, "error": "当前条目已改变，请重新确认编号", **self.status()}
        if episode.get("requested_result") not in (None, "discard"):
            return {"ok": False, "error": "此条已选择保存", **self.status()}
        if self.phase == "stopping" and episode.get("requested_result") == "discard":
            return {"ok": True, **self.status()}
        if self.phase not in ("starting", "recording", "awaiting_result"):
            return {"ok": False, "error": "条目正在封口", **self.status()}
        episode["requested_result"] = "discard"
        self._persist_pending_episode()
        if self.phase == "awaiting_result":
            try:
                self._move_to_trash(episode)
            except (OSError, ValueError, RuntimeError) as exc:
                episode["metadata_error"] = str(exc)
                return {"ok": False, "error": str(exc), **self.status()}
            return {"ok": True, **self.status()}
        return self.stop()

    @synchronized
    def stop_episode(self, result: str, failure_code: str = "") -> dict:
        if result not in {"success", "failure", "aborted"}:
            return {"ok": False, "error": "result must be success, failure, or aborted", **self.status()}
        if self.active_episode is None:
            if self.last_episode is not None:
                return {"ok": True, "message": "episode already finalized; duplicate ignored", **self.status()}
            return {"ok": False, "error": "no active episode", **self.status()}
        if self.active_episode.get("requested_result") == "discard":
            return {"ok": False, "error": "本条已选择失败并删除，请等待或重试删除", **self.status()}
        if self.phase == "stopping" and self.active_episode.get("requested_result"):
            return {"ok": True, "message": "already stopping; duplicate ignored", **self.status()}
        if result in {"success", "failure"} and self.phase not in {"recording", "stopping", "awaiting_result"}:
            return {"ok": False, "error": "episode is still starting; wait for recording phase", **self.status()}
        # The first operator label is authoritative, including a retry after a
        # failed metadata write. Capture interruption remains a separate fact.
        if not self.active_episode.get("requested_result"):
            self.active_episode["requested_result"] = result
            self.active_episode["failure_code"] = failure_code.strip() or self.active_episode.get("failure_code")
        self._preserve_pending_episode()
        if self.phase == "awaiting_result":
            try:
                self._finalize_episode(self.active_episode.get("recorder_returncode"))
            except Exception as exc:
                self.active_episode["metadata_error"] = str(exc)
                self._preserve_pending_episode()
                return {"ok": False, "error": f"episode save failed; retry result: {exc}", **self.status()}
            return {"ok": True, "message": "episode saved", **self.status()}
        return self.stop()

    @synchronized
    def close_session(self) -> dict:
        if self.status()["running"]:
            return {"ok": False, "error": "stop the active episode before closing the session", **self.status()}
        if self.session_root is None:
            return {"ok": True, "message": "no active session", **self.status()}
        manifest = self.session_root / "session.json"
        value = json.loads(manifest.read_text(encoding="utf-8"))
        value["session_ended_unix_s"] = time.time()
        self._write_json(manifest, value)
        self.session_root = None; self.session_id = None; self.session_started = None
        self._persist_session()
        return {"ok": True, "message": "session closed", **self.status()}

    @synchronized
    def stop(self) -> dict:
        if not self.status()["running"]:
            return {"ok": False, "error": "recording is not running", **self.status()}
        if self.phase == "awaiting_result":
            return {"ok": True, "message": "capture stopped; awaiting operator result", **self.status()}
        first_request = not self._stop_requested.is_set()
        self._request_stop("operator requested stop")
        message = "stop requested; finalizing" if first_request else "already stopping; duplicate ignored"
        return {"ok": True, "message": message, **self.status()}


def dispatch_request(recorder: Recorder, request: object) -> dict:
    """Handle one request without allowing client input to kill the service."""
    if not isinstance(request, dict):
        return {"ok": False, "error": "request must be a JSON object", **recorder.status()}
    command = request.get("command")
    if command == "start":
        return recorder.start()
    if command == "stop":
        return recorder.stop()
    if command == "session_start":
        return recorder.start_session(
            str(request.get("mode", "continue")),
            str(request.get("storage_base", "")),
            str(request.get("session_root", "")),
        )
    if command == "session_catalog":
        return recorder.session_catalog()
    if command == "episode_start":
        return recorder.start_episode(str(request.get("task", "")), str(request.get("target", "")))
    if command == "episode_discard":
        return recorder.discard_episode(request.get("session_root"), request.get("episode_id"),
                                        request.get("started_unix_s"))
    if command == "episode_stop":
        return recorder.stop_episode(str(request.get("result", "aborted")), str(request.get("failure_code", "")))
    if command == "session_close":
        return recorder.close_session()
    if command == "status":
        return {"ok": True, **recorder.status()}
    return {"ok": False, "error": "commands: status, session_catalog, session_start, episode_start, episode_stop, session_close", **recorder.status()}


def main() -> None:
    parser = argparse.ArgumentParser()
    # Private wired robot LAN: host UI can request recording, but this service
    # only manages LeRobot persistence and has no CAN/ROS control interface.
    parser.add_argument("--bind", default="tcp://*:5557")
    parser.add_argument("--root", default="/home/nvidia/dev/openarm-rgbd-preview")
    args = parser.parse_args()
    recorder = Recorder(Path(args.root))
    try:
        recorder.trace_hub = TraceHub()
    except OSError as exc:
        recorder.trace_hub = None
        print(f"诊断监听器不可用: {exc}", flush=True)
    context = zmq.Context()
    socket = context.socket(zmq.REP)
    socket.setsockopt(zmq.LINGER, 0)
    socket.bind(args.bind)
    try:
        while True:
            raw = socket.recv()
            try:
                request = json.loads(raw)
                response = dispatch_request(recorder, request)
            except Exception as exc:
                # REP sockets must answer every request.  Previously one stale
                # directory or malformed request could terminate the manager,
                # making every visible UI button appear dead until a restart.
                response = {"ok": False, "error": f"recorder manager error: {type(exc).__name__}: {exc}", **recorder.status()}
            socket.send_json(response)
    finally:
        if recorder.trace_hub is not None:
            recorder.trace_hub.close()
        socket.close(0)
        context.term()


if __name__ == "__main__":
    main()
