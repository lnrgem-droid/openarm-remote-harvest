"""Own the three USB devices and capture lossless color and aligned metric depth."""
from collections import deque
from dataclasses import dataclass
import threading
import time

import numpy as np

WIDTH, HEIGHT, FPS = 640, 480, 30


@dataclass
class Frame:
    header: dict
    rgb: np.ndarray
    depth: np.ndarray


def open_devices(serials, *, allow_missing=False):
    from pyorbbecsdk import Context

    context = Context()
    devices = context.query_devices()
    found = {}
    for i in range(devices.get_count()):
        device = devices.get_device_by_index(i)
        serial = device.get_device_info().get_serial_number()
        if serial in serials.values():
            found[serial] = device
    missing = [f"{role} ({serial})" for role, serial in serials.items() if serial not in found]
    if missing and not allow_missing:
        raise RuntimeError("找不到相机 " + "、".join(missing))
    return context, {role: found[serial] for role, serial in serials.items() if serial in found}


def lens(intrinsic, distortion):
    values = {key: getattr(intrinsic, key) for key in ("width", "height", "fx", "fy", "cx", "cy")}
    values["distortion_coefficients"] = {
        key: getattr(distortion, key)
        for key in ("k1", "k2", "p1", "p2", "k3", "k4", "k5", "k6")
        if hasattr(distortion, key)
    }
    if hasattr(distortion, "model"):
        values["sdk_distortion_model"] = str(distortion.model)
    if not all(key in values["distortion_coefficients"] for key in ("k1", "k2", "p1", "p2", "k3")):
        raise RuntimeError("SDK 返回的畸变参数不完整")
    return values


def camera_settings(device):
    from pyorbbecsdk import OBPropertyID

    fields = {
        "exposure": ("OB_PROP_COLOR_EXPOSURE_INT", device.get_int_property),
        "gain": ("OB_PROP_COLOR_GAIN_INT", device.get_int_property),
        "white_balance": ("OB_PROP_COLOR_WHITE_BALANCE_INT", device.get_int_property),
        "auto_exposure": ("OB_PROP_COLOR_AUTO_EXPOSURE_BOOL", device.get_bool_property),
        "auto_white_balance": ("OB_PROP_COLOR_AUTO_WHITE_BALANCE_BOOL", device.get_bool_property),
    }
    values, unavailable = {}, {}
    for name, (prop, reader) in fields.items():
        try:
            values[name] = reader(getattr(OBPropertyID, prop))
        except Exception as exc:
            values[name] = None
            unavailable[name] = str(exc)
    return {"color": values, "unavailable": unavailable}


class Camera:
    def __init__(self, device, serial):
        self.device, self.serial = device, serial
        self.lock = threading.Lock()
        self.frames = deque(maxlen=16)
        self.stop = threading.Event()
        self.thread = None
        self.error = None
        self.metadata = None

    def start(self):
        from pyorbbecsdk import (
            AlignFilter, Config, OBFormat, OBFrameAggregateOutputMode,
            OBSensorType, OBStreamType, Pipeline,
        )

        pipe = Pipeline(self.device)
        config = Config()
        for sensor, fmt in ((OBSensorType.COLOR_SENSOR, OBFormat.RGB),
                            (OBSensorType.DEPTH_SENSOR, OBFormat.Y16)):
            profile = pipe.get_stream_profile_list(sensor).get_video_stream_profile(WIDTH, HEIGHT, fmt, FPS)
            config.enable_stream(profile)
        config.set_frame_aggregate_output_mode(OBFrameAggregateOutputMode.FULL_FRAME_REQUIRE)
        align = AlignFilter(align_to_stream=OBStreamType.COLOR_STREAM)
        pipe.start(config)
        worker = threading.Thread(target=self._read, args=(pipe, align), daemon=True)
        try:
            worker.start()
        except BaseException:
            pipe.stop()
            raise
        self.thread = worker

    def _read(self, pipe, align):
        sequence = 0
        try:
            while not self.stop.is_set():
                frames = pipe.wait_for_frames(100)
                host_stamp = time.monotonic_ns()
                unix_stamp = time.time_ns()
                if not frames:
                    continue
                frames = align.process(frames)
                if not frames:
                    continue
                rgb, depth = frames.get_color_frame(), frames.get_depth_frame()
                if not rgb or not depth:
                    continue
                if any((f.get_width(), f.get_height()) != (WIDTH, HEIGHT) for f in (rgb, depth)):
                    raise RuntimeError("彩色或对齐后的深度分辨率不是 640×480")
                if self.metadata is None:
                    params = pipe.get_camera_param()
                    color_lens = lens(params.rgb_intrinsic, params.rgb_distortion)
                    if (color_lens["width"], color_lens["height"]) != (WIDTH, HEIGHT):
                        raise RuntimeError("SDK 彩色内参分辨率与 RGB 流不一致")
                    self.metadata = {
                        "serial": self.serial,
                        "width": WIDTH, "height": HEIGHT, "fps": FPS,
                        "color_intrinsics": color_lens,
                        "native_depth_intrinsics": lens(params.depth_intrinsic, params.depth_distortion),
                        "aligned_depth_pixel_reference": "color",
                        "settings_at_stream_start": camera_settings(self.device),
                    }
                scale = float(depth.get_depth_scale())
                if not np.isfinite(scale) or scale <= 0:
                    raise RuntimeError("无效的深度比例")
                rgb_data = np.frombuffer(rgb.get_data(), np.uint8).reshape(HEIGHT, WIDTH, 3).copy()
                raw = np.frombuffer(depth.get_data(), np.uint16).reshape(HEIGHT, WIDTH)
                depth_mm = np.rint(raw.astype(np.float32) * scale).clip(0, 65535).astype(np.uint16)
                rgb_stamp = int(rgb.get_timestamp_us())
                depth_stamp = int(depth.get_timestamp_us())
                header = {
                    "sequence": sequence,
                    "valid_depth_fraction": float(np.count_nonzero(depth_mm) / depth_mm.size),
                    "host_monotonic_ns": host_stamp,
                    "host_realtime_ns": unix_stamp,
                    "rgb_device_timestamp_us": rgb_stamp,
                    "depth_device_timestamp_us": depth_stamp,
                    "rgb_depth_pair_delta_us": abs(rgb_stamp - depth_stamp),
                    "source_depth_scale_mm_per_unit": scale,
                    "depth_scale_mm_per_unit": 1.0,
                }
                with self.lock:
                    self.frames.append(Frame(header, rgb_data, depth_mm))
                sequence += 1
        except Exception as exc:
            self.error = exc
        finally:
            try:
                pipe.stop()
            except Exception as exc:
                if self.error is None:
                    self.error = exc

    def history(self):
        if self.error is not None:
            raise RuntimeError(f"相机 {self.serial} 采集失败：{self.error}")
        with self.lock:
            return list(self.frames)

    def close(self):
        if self.thread is not None:
            self.stop.set()
            self.thread.join()
