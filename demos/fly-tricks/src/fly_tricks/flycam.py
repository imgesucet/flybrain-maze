"""FlyCam: the XIAO ESP32-S3 Sense camera on the dog, read over Bluetooth (Nordic UART).

The camera sends lines like ``FV,56,210,185,101,180,251,14,0,0,0,0,0`` about 10 times a second:
12 numbers that add up to about 1000.

  uv run flybrain-bittle ble-run -- uv run python -m fly_tricks.flycam --view   # live bars
"""

from __future__ import annotations

import argparse
import asyncio
import csv
import json
import threading
import time
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

NUS_SVC = "6e400001-b5a3-f393-e0a9-e50e24dcca9e"
NUS_TX = "6e400003-b5a3-f393-e0a9-e50e24dcca9e"  # camera -> laptop


def parse(line: str):
    p = line.strip().split(",")
    if len(p) < 2 or p[0] != "FV":
        return None
    try:
        return [int(float(v)) for v in p[1:]]
    except ValueError:
        return None


class FlyCam:
    """Background Bluetooth reader. ``latest`` is (time, values) or None; ``history`` keeps
    the last few seconds. Reconnects by itself."""

    def __init__(self, name: str = "FlyCam", log_path: Path | None = None):
        self.name = name
        self.latest = None
        self.history: deque = deque(maxlen=300)
        self.connected = False
        self.n = 0
        self.status = "starting"
        self._buf = ""
        self._log = None
        if log_path:
            log_path.parent.mkdir(parents=True, exist_ok=True)
            self._log = csv.writer(open(log_path, "w", newline="", buffering=1))
        self._stop = False
        threading.Thread(target=lambda: asyncio.run(self._run()), daemon=True).start()

    def rate_hz(self) -> float:
        h = list(self.history)
        if len(h) < 2:
            return 0.0
        recent = [t for t, _ in h if t > h[-1][0] - 3]
        return (len(recent) - 1) / max(recent[-1] - recent[0], 1e-3) if len(recent) > 1 else 0.0

    def _on(self, _, data: bytearray):
        self._buf += bytes(data).decode("ascii", "ignore")
        # each notification is normally one whole line; also accept newline-split streams
        parts = self._buf.replace("\r", "\n").split("\n")
        if self._buf.endswith("\n"):
            lines, self._buf = parts, ""
        elif len(parts) == 1 and parse(parts[0]) is not None:
            lines, self._buf = parts, ""
        else:
            lines, self._buf = parts[:-1], parts[-1][-200:]
        for ln in lines:
            v = parse(ln)
            if v is None:
                continue
            t = time.time()
            self.latest = (t, v)
            self.history.append((t, v))
            self.n += 1
            if self._log:
                self._log.writerow([f"{t:.3f}", *v])

    async def _run(self):
        from bleak import BleakClient, BleakScanner

        while not self._stop:
            try:
                self.status = f"looking for {self.name}"
                dev = await BleakScanner.find_device_by_filter(
                    lambda d, adv: (d.name or adv.local_name or "") == self.name, timeout=10.0)
                if dev is None:
                    continue
                self.status = "connecting"
                async with BleakClient(dev) as c:
                    await c.start_notify(NUS_TX, self._on)
                    self.connected, self.status = True, "connected"
                    while c.is_connected and not self._stop:
                        await asyncio.sleep(0.5)
            except Exception as e:  # noqa: BLE001 - keep trying
                self.status = f"error: {e}"
                await asyncio.sleep(1.0)
            finally:
                self.connected = False


PAGE = """<!doctype html><meta charset=utf-8><title>FlyCam live</title>
<style>body{font:14px system-ui;margin:20px;background:#111;color:#eee}
#bars{display:flex;gap:6px;align-items:flex-end;height:320px;border-bottom:1px solid #555}
.b{width:48px;background:#4af;position:relative}.b span{position:absolute;top:-18px;width:100%;text-align:center;font-size:12px}
.lbl{display:flex;gap:6px}.lbl div{width:48px;text-align:center;color:#aaa}
canvas{background:#000;margin-top:16px}</style>
<h2>FlyCam over Bluetooth <small id=st></small></h2>
<div id=bars></div><div class=lbl id=lbl></div>
<canvas id=c width=720 height=220></canvas>
<script>
const N=12,bars=document.getElementById('bars'),lbl=document.getElementById('lbl');
for(let i=0;i<N;i++){bars.innerHTML+=`<div class=b id=b${i}><span></span></div>`;lbl.innerHTML+=`<div>${i}</div>`}
const cols=['#e33','#e83','#ec3','#8c3','#3c5','#3cb','#3be','#38e','#53e','#a3e','#e3c','#e37'];
async function tick(){const r=await (await fetch('/state')).json();
 document.getElementById('st').textContent=`${r.status}, ${r.rate.toFixed(1)} Hz, ${r.n} lines`;
 if(r.v){r.v.forEach((x,i)=>{const b=document.getElementById('b'+i);b.style.height=(x/1000*300)+'px';b.firstChild.textContent=x;})}
 const c=document.getElementById('c').getContext('2d');c.clearRect(0,0,720,220);
 const h=r.hist;if(h.length>1){for(let k=0;k<N;k++){c.strokeStyle=cols[k];c.beginPath();
  h.forEach((v,j)=>{const x=j/(h.length-1)*720,y=215-v[k]/1000*210;j?c.lineTo(x,y):c.moveTo(x,y)});c.stroke();}}
}
setInterval(tick,150);
</script>"""


def serve(cam: FlyCam, port: int):
    class H(BaseHTTPRequestHandler):
        def log_message(self, *a):
            pass

        def do_GET(self):
            if self.path.startswith("/state"):
                body = json.dumps({
                    "status": cam.status, "n": cam.n, "rate": cam.rate_hz(),
                    "v": cam.latest[1] if cam.latest else None,
                    "hist": [v for _, v in list(cam.history)[-100:]],
                }).encode()
                ctype = "application/json"
            else:
                body, ctype = PAGE.encode(), "text/html"
            self.send_response(200)
            self.send_header("Content-Type", ctype)
            self.end_headers()
            self.wfile.write(body)

    ThreadingHTTPServer(("127.0.0.1", port), H).serve_forever()


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("--name", default="FlyCam")
    ap.add_argument("--view", action="store_true", help="serve live bars on --http-port")
    ap.add_argument("--http-port", type=int, default=8792)
    ap.add_argument("--log", default=f"runs/flycam-{time.strftime('%Y%m%d-%H%M%S')}.csv")
    a = ap.parse_args(argv)
    cam = FlyCam(a.name, Path(a.log))
    if a.view:
        threading.Thread(target=serve, args=(cam, a.http_port), daemon=True).start()
        print(f"live view: http://127.0.0.1:{a.http_port}", flush=True)
    while True:
        time.sleep(2)
        print(f"{cam.status:12s} {cam.rate_hz():4.1f} Hz  {cam.latest[1] if cam.latest else ''}", flush=True)


if __name__ == "__main__":
    main()
