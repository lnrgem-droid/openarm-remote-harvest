"""Write a low-bandwidth RGB preview for the local browser server."""
from pathlib import Path
import threading
import time

import cv2


class PreviewFiles:
    def __init__(self, cameras, folder):
        self.cameras = cameras
        self.folder = Path(folder)
        self.stop = threading.Event()
        self.worker = threading.Thread(target=self._render, daemon=True)
        self.worker.start()

    def _render(self):
        sequences = {}
        while not self.stop.is_set():
            for role, camera in self.cameras.items():
                path = self.folder / f"{role}.jpg"
                try:
                    rows = camera.history()
                except RuntimeError:
                    rows = []
                frame = rows[-1] if rows else None
                if frame is None or time.monotonic_ns() - frame.header["host_monotonic_ns"] > 300_000_000:
                    path.unlink(missing_ok=True)
                    sequences.pop(role, None)
                    continue
                if sequences.get(role) == frame.header["sequence"]:
                    continue
                rgb = cv2.resize(frame.rgb, (320, 240), interpolation=cv2.INTER_AREA)
                ok, encoded = cv2.imencode(".jpg", cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR),
                                           [cv2.IMWRITE_JPEG_QUALITY, 70])
                if ok:
                    temp = path.with_suffix(".tmp")
                    temp.write_bytes(encoded.tobytes())
                    temp.replace(path)
                    sequences[role] = frame.header["sequence"]
            self.stop.wait(0.17)

    def close(self):
        self.stop.set()
        self.worker.join()
