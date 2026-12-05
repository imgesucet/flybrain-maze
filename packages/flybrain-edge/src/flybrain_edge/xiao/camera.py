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

import socket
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


def parse_pos(line: str) -> dict | None:
    """Parse a ``POS,<x>,<y>,<cov>[,<redx>,<redy>,<redcov>]`` line.

    Returns {x, y, coverage} (all salient pixels) and, if present, {red_x, red_y, red_coverage}
    (RED pixels only). x: -1 far LEFT .. +1 far RIGHT. y: -1 TOP .. +1 BOTTOM. coverage: 0..1."""
    line = line.strip()
    if not line.startswith("POS,"):
        return None
    try:
        vals = [int(v) for v in line[4:].split(",")]
    except ValueError:
        return None
    if len(vals) < 3:
        return None
    out = {"x": vals[0] / 1000.0, "y": vals[1] / 1000.0, "coverage": vals[2] / 1000.0}
    if len(vals) >= 6:
        out["red_x"] = vals[3] / 1000.0
        out["red_y"] = vals[4] / 1000.0
        out["red_coverage"] = vals[5] / 1000.0
    return out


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
        self._pos: dict | None = None
        self._at = 0.0
        self.frames = 0
        self.errors = 0
        self.ready = False

    @property
    def n_pn(self) -> int:
        return self.n_bins

    def latest_pos(self) -> dict | None:
        with self._lock:
            return dict(self._pos) if self._pos else None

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
            p = parse_pos(line)
            if p is not None:
                with self._lock:
                    self._pos = p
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


class TcpCameraStream:
    """Read the XIAO camera feature stream over WiFi (TCP). Same interface as ``CameraStream``.

    The XIAO runs as its own access point ("FlyCam"); join that network, then this connects to
    ``host:port`` (default 192.168.4.1:3333) and reads the same ``FV,...`` lines. It reconnects
    on its own if the link drops."""

    def __init__(self, host: str = "192.168.4.1", port: int = 3333, n_bins: int = 12):
        self.host = host
        self.port = int(port)
        self.n_bins = n_bins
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

    def start(self) -> "TcpCameraStream":
        self._thread = threading.Thread(target=self._run, name="xiao-camera-tcp", daemon=True)
        self._thread.start()
        return self

    def _run(self) -> None:
        buf = b""
        sock = None
        while not self._stop.is_set():
            if sock is None:
                try:
                    sock = socket.create_connection((self.host, self.port), timeout=3.0)
                    sock.settimeout(1.0)
                    buf = b""
                except OSError:
                    self.errors += 1
                    time.sleep(1.0)  # AP not joined yet, or camera not up
                    continue
            try:
                chunk = sock.recv(512)
            except socket.timeout:
                continue
            except OSError:
                chunk = b""
            if not chunk:  # peer closed; drop and retry
                try:
                    sock.close()
                except OSError:
                    pass
                sock = None
                continue
            buf += chunk
            while b"\n" in buf:
                raw, buf = buf.split(b"\n", 1)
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
        if sock is not None:
            try:
                sock.close()
            except OSError:
                pass

    def latest(self, max_age: float = 1.0) -> np.ndarray | None:
        with self._lock:
            if self._latest is None or (time.monotonic() - self._at) > max_age:
                return None
            return self._latest.copy()

    def wait_ready(self, timeout: float = 10.0) -> bool:
        t0 = time.monotonic()
        while time.monotonic() - t0 < timeout:
            if self.latest(max_age=1.0) is not None:
                return True
            time.sleep(0.1)
        return False

    def close(self) -> None:
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=2.0)


# Nordic UART Service, matching the firmware's BLE advertisement.
NUS_TX_UUID = "6e400003-b5a3-f393-e0a9-e50e24dcca9e"


class BleCameraStream:
    """Read the XIAO camera feature stream over Bluetooth LE. Same interface as ``CameraStream``.

    Connects to the camera advertised as ``name`` ("FlyCam") and subscribes to NUS notifications,
    each carrying one ``FV,...`` line. Uses ``bleak`` in a background asyncio thread. On macOS the
    terminal needs Bluetooth permission the first time (as the robot's BLE link does)."""

    def __init__(self, name: str = "FlyCam", n_bins: int = 12):
        self.name = name
        self.n_bins = n_bins
        self._thread: threading.Thread | None = None
        self._stop = threading.Event()
        self._lock = threading.Lock()
        self._latest: np.ndarray | None = None
        self._at = 0.0
        self._buf = b""
        self.frames = 0
        self.errors = 0
        self.ready = False

    @property
    def n_pn(self) -> int:
        return self.n_bins

    def start(self) -> "BleCameraStream":
        self._thread = threading.Thread(target=self._run, name="xiao-camera-ble", daemon=True)
        self._thread.start()
        return self

    def _handle(self, _char, data: bytearray) -> None:
        self._buf += bytes(data)
        while b"\n" in self._buf:
            raw, self._buf = self._buf.split(b"\n", 1)
            v = parse_fv(raw.decode("ascii", "replace").strip())
            if v is None:
                continue
            with self._lock:
                self._latest = v
                self._at = time.monotonic()
                self.frames += 1

    def _run(self) -> None:
        import asyncio

        try:
            from bleak import BleakClient, BleakScanner
        except ImportError:
            self.errors += 1
            return

        async def loop():
            while not self._stop.is_set():
                try:
                    dev = await BleakScanner.find_device_by_name(self.name, timeout=8.0)
                    if dev is None:
                        self.errors += 1
                        continue
                    async with BleakClient(dev) as client:
                        self.ready = True
                        await client.start_notify(NUS_TX_UUID, self._handle)
                        while not self._stop.is_set() and client.is_connected:
                            await asyncio.sleep(0.2)
                except Exception:  # noqa: BLE001 - drop and retry the scan/connect
                    self.errors += 1
                    await asyncio.sleep(1.0)

        asyncio.run(loop())

    def latest(self, max_age: float = 1.0) -> np.ndarray | None:
        with self._lock:
            if self._latest is None or (time.monotonic() - self._at) > max_age:
                return None
            return self._latest.copy()

    def wait_ready(self, timeout: float = 15.0) -> bool:
        t0 = time.monotonic()
        while time.monotonic() - t0 < timeout:
            if self.latest(max_age=1.0) is not None:
                return True
            time.sleep(0.1)
        return False

    def close(self) -> None:
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=3.0)
