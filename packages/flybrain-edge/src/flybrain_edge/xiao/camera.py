"""Read the XIAO camera's colour-feature stream over USB serial.

Line protocol from ``fly_classify_cam.ino``:

    READY fly_classify_cam 12-bin hue      once at boot
    FV,<b0>,...,<b11>                       one per frame; each b is histogram*1000 (int)
    ERR <reason>                            camera trouble

``parse_fv`` turns an ``FV`` line into a normalised float vector (sums to ~1). ``CameraStream``
opens the port, reads in a background thread, and exposes the most recent vector via
``latest()`` -- so a control loop never blocks on the serial link.
"""

from __future__ import annotations

import threading
import time

import numpy as np

try:
    import serial  # pyserial
except ImportError:  # pragma: no cover - pyserial is a dependency, but fail clearly
    serial = None


def parse_fv(line: str) -> np.ndarray | None:
    """Parse one ``FV,...`` line into a non-negative float vector, or None if it is not one."""
    line = line.strip()
    if not line.startswith("FV,"):
        return None
    try:
        vals = [int(x) for x in line[3:].split(",")]
    except ValueError:
        return None
    if not vals:
        return None
    v = np.asarray(vals, dtype=np.float64) / 1000.0
    return np.maximum(v, 0.0)


class CameraStream:
    """Background reader for the XIAO camera feature stream."""

    def __init__(self, port: str, baud: int = 115200, n_bins: int = 12):
        if serial is None:
            raise RuntimeError("pyserial is required for the camera link (pip/uv add pyserial)")
        self.port = port
        self.baud = baud
        self.n_bins = n_bins
        self._ser: "serial.Serial | None" = None
        self._thread: threading.Thread | None = None
        self._stop = threading.Event()
        self._lock = threading.Lock()
        self._latest: np.ndarray | None = None
        self._at = 0.0
        self.frames = 0
        self.errors = 0
        self.ready = False

    @property
    def n_pn(self) -> int:
        return self.n_bins

    def start(self) -> "CameraStream":
        self._ser = serial.Serial(self.port, self.baud, timeout=0.5)
        time.sleep(0.3)
        self._ser.reset_input_buffer()
        self._thread = threading.Thread(target=self._run, name="xiao-camera", daemon=True)
        self._thread.start()
        return self

    def _run(self) -> None:
        assert self._ser is not None
        while not self._stop.is_set():
            try:
                raw = self._ser.readline()
            except Exception:  # noqa: BLE001 - a read error ends the thread; latest() goes stale
                break
            if not raw:
                continue
            line = raw.decode("ascii", "replace").strip()
            if line.startswith("READY"):
                self.ready = True
                continue
            if line.startswith("ERR"):
                self.errors += 1
                continue
            v = parse_fv(line)
            if v is None:
                continue
            with self._lock:
                self._latest = v
                self._at = time.monotonic()
                self.frames += 1

    def latest(self, max_age: float = 1.0) -> np.ndarray | None:
        """The most recent feature vector, or None if none has arrived within ``max_age`` s."""
        with self._lock:
            if self._latest is None or (time.monotonic() - self._at) > max_age:
                return None
            return self._latest.copy()

    def wait_ready(self, timeout: float = 10.0) -> bool:
        """Block until the first frame arrives (or ``timeout``)."""
        t0 = time.monotonic()
        while time.monotonic() - t0 < timeout:
            if self.latest(max_age=1.0) is not None:
                return True
            time.sleep(0.05)
        return False

    def close(self) -> None:
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=1.0)
        if self._ser is not None:
            try:
                self._ser.close()
            except Exception:  # noqa: BLE001, S110 - best effort on shutdown
                pass
