"""FlyCam: a XIAO ESP32-S3 Sense camera on the dog that finds red itself and sends, over
Bluetooth (Nordic UART service), about 10 lines a second:

    FV,<12 colour bins, per mille>,<red amount 0..1000>,<red x -100..100>

red x: where the red pixels are across the image, -100 = the image's left edge (the dog's left
when the camera looks forward), +100 = right edge. A red amount under ``MIN_RED`` (or a line
with only the 12 bins) means "no red seen". Also accepted: ``RED,<amount>,<x>``.

``--camera flycam``: the circuit turns the head toward the red; the camera's lines come over
their own Bluetooth link, not through the robot.
"""

from __future__ import annotations

import asyncio
import logging
import threading
import time
from collections.abc import Callable

from .camera import FRAME_PX, PositionStore, bearing_rad

log = logging.getLogger(__name__)

NAME = "FlyCam"
NUS_TX = "6e400003-b5a3-f393-e0a9-e50e24dcca9e"  # camera -> laptop
MIN_RED = 15  # per mille of the image: less than this is "no red"
POS_WIDTH = 320  # POS lines: image width in pixels (x = 0 at the left edge); --flycam-width
POS_MAX_GAP_S = 0.6  # FV lines keep coming but no POS for this long: no red seen


def parse_flycam(line: str) -> tuple[list[int], int | None, float | None] | None:
    """-> (12 bins, red amount or None, red x or None), or None if not a FlyCam line."""
    p = [s.strip() for s in line.strip().split(",")]
    try:
        if p[0] == "FV" and len(p) >= 13:
            v = [int(float(s)) for s in p[1:] if s != ""]
            bins = v[:12]
            if len(v) >= 14:
                return bins, v[12], float(v[13])
            return bins, None, None
        if p[0] == "RED" and len(p) >= 3:
            return [], int(float(p[1])), float(p[2])
        if p[0] == "POS" and len(p) >= 7:
            # POS,x,y,coverage,red_x,red_y,red_coverage: all colours, then red only;
            # x -1000 = far left .. +1000 = far right; coverage per mille of the frame
            return ["POSC"], int(float(p[6])), float(p[4])
        if p[0] == "POS" and len(p) >= 3:  # POS,x,y[,n]: x in pixels from the left edge
            n = int(float(p[3])) if len(p) >= 4 else 1000
            return ["POS"], n, float(p[1])
    except (ValueError, IndexError):
        return None
    return None


class FlyCamReader(PositionStore):
    """Positions from FlyCam lines. A line arrives every frame and says when no red is seen,
    so the source is steady (a position older than the stale limit = camera stopped)."""

    source = "flycam"
    steady = True

    def __init__(self, *a, flip: bool = False, width: int = POS_WIDTH, body: bool = False,
                 axis: str = "x", **kw):
        super().__init__(*a, **kw)
        self.axis = axis  # "y": the camera is mounted on its side, its vertical is left/right
        self.flip = flip
        self.body = body  # camera fixed to the body (or a table), not turning with the head
        self.width = width
        self.last_pos_t: float | None = None
        self.pos_raw: tuple | None = None
        self.bins: list[int] = []
        self.red: int | None = None
        self.red_y: float | None = None
        self._buf = ""

    def record(self, t, x, y, w, h, bearing, score=None) -> None:
        super().record(t, x, y, w, h, bearing, score)
        if self.body and self.last is not None:
            # the bearing is relative to the body: the head's own angle is subtracted later
            # (corrected = raw - (pan_now - pan_then) with pan_then = 0)
            import dataclasses

            self.last = dataclasses.replace(self.last, pan=0.0)

    def feed_line(self, text: str, t: float) -> None:
        if text.strip().startswith("POS"):
            f = text.strip().split(",")
            if len(f) >= 7:
                if self.axis == "y":
                    f[4], f[5] = f[5], f[4]
                    text = ",".join(f)
                try:
                    self.red_y = float(f[5])  # -1000 top .. +1000 bottom of the image
                except ValueError:
                    pass
        r = parse_flycam(text)
        if r is None:
            return
        bins, amount, x = r
        if bins in (["POS"], ["POSC"]):  # -> -100..100
            self.last_pos_t = t
            self.pos_raw = (x, amount)
            x = x / 10.0 if bins == ["POSC"] else (x / self.width * 2 - 1) * 100
            if bins == ["POS"]:
                amount = max(amount, MIN_RED)
        elif bins and amount is None and self.last_pos_t is not None:
            self.bins = bins  # an FV line between POS lines: says "no red" only after a gap
            if t - self.last_pos_t > POS_MAX_GAP_S:
                self.record(t, 0.0, 0.0, 0, 0, None)
            return
        elif bins:
            self.bins = bins
        self.red = amount
        if amount is None or x is None or amount < MIN_RED or abs(x) > 100:
            self.record(t, 0.0, 0.0, 0, 0, None)
            return
        if self.flip:
            x = -x
        xc = x / 100.0 * FRAME_PX / 2  # pixels from the centre, negative = dog's left
        self.record(t, xc, 0.0, int(amount), int(amount), bearing_rad(xc, self.fov_deg),
                    amount / 1000.0)

    def feed(self, data: bytes, t: float) -> None:
        self._buf += data.decode("ascii", "ignore")
        text = self._buf.replace("\r", "\n")
        if "\n" not in text and parse_flycam(text) is not None:  # one notification = one line
            self._buf = ""
            self.feed_line(text, t)
            return
        *lines, self._buf = text.split("\n")
        self._buf = self._buf[-200:]
        for ln in lines:
            if ln.strip():
                self.feed_line(ln, t)


class FlyCamLink:
    """Connects to the camera over Bluetooth by name and feeds ``reader``; reconnects by
    itself. Same start/stop/error as usbcam.UsbCamera."""

    def __init__(self, reader: FlyCamReader, name: str = NAME,
                 clock: Callable[[], float] = time.monotonic):
        self.reader = reader
        self.name = name
        self.clock = clock
        self.error: str | None = None
        self.connected = False
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None
        self._first = threading.Event()

    def start(self, wait_s: float = 120.0) -> None:
        """Raises OSError if the camera is not found within ``wait_s``."""
        self._thread = threading.Thread(target=lambda: asyncio.run(self._run()),
                                        name="flycam", daemon=True)
        self._thread.start()
        if not self._first.wait(wait_s):
            raise OSError(f"no Bluetooth camera named {self.name!r} found: is it powered?")

    async def _run(self) -> None:
        from bleak import BleakClient, BleakScanner

        while not self._stop.is_set():
            try:
                dev = await BleakScanner.find_device_by_filter(
                    lambda d, adv: (d.name or adv.local_name or "") == self.name, timeout=8.0)
                if dev is None:
                    self.error = f"looking for {self.name}"
                    continue
                async with BleakClient(dev) as c:
                    await c.start_notify(
                        NUS_TX, lambda _, d: self.reader.feed(bytes(d), self.clock()))
                    self.connected, self.error = True, None
                    self._first.set()
                    while c.is_connected and not self._stop.is_set():
                        await asyncio.sleep(0.2)
            except Exception as e:  # noqa: BLE001 - keep trying; the head holds meanwhile
                self.error = f"camera Bluetooth: {e}"
                log.warning("FlyCam: %s", e)
                await asyncio.sleep(1.0)
            finally:
                self.connected = False

    def stop(self) -> bool:
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=3.0)
        return True


class FlyCamSerial:
    """The same lines over the camera's USB cable (the XIAO's USB serial port)."""

    def __init__(self, reader: FlyCamReader, port: str, baud: int = 115200,
                 clock: Callable[[], float] = time.monotonic):
        self.reader, self.port, self.baud, self.clock = reader, port, baud, clock
        self.error: str | None = None
        self.ser = None
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None

    def start(self) -> None:
        import serial

        self.ser = serial.Serial(self.port, self.baud, timeout=0.1)
        self._thread = threading.Thread(target=self._run, name="flycam-usb", daemon=True)
        self._thread.start()

    def _run(self) -> None:
        import serial

        last_data = time.monotonic()
        while not self._stop.is_set():
            try:
                data = self.ser.read(max(1, self.ser.in_waiting or 0))
                if data:
                    last_data = time.monotonic()
                    self.reader.feed(data, self.clock())
                    continue
                if time.monotonic() - last_data < 2.0:
                    continue
                self.error = "camera silent: reopening its port"
            except Exception as e:  # noqa: BLE001 - camera reset or cable moved: reopen
                self.error = f"camera cable: {e}"
            print(f"FlyCam: {self.error}", flush=True)
            try:
                self.ser.close()
            except Exception:  # noqa: BLE001, S110
                pass
            while not self._stop.is_set():
                time.sleep(0.5)
                try:
                    self.ser = serial.Serial(self.port, self.baud, timeout=0.1)
                    self.error = None
                    last_data = time.monotonic()
                    print("FlyCam: port reopened", flush=True)
                    break
                except Exception:  # noqa: BLE001 - not back yet
                    continue

    def stop(self) -> bool:
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=1.0)
        if self.ser is not None:
            try:
                self.ser.close()
            except Exception:  # noqa: BLE001, S110
                pass
        return True
