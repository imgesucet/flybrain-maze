"""BLE -> local TCP bridge for the XIAO camera.

macOS CoreBluetooth only delivers BLE notifications on the main thread, so a background-thread
reader (as a dashboard uses) gets nothing. This tiny program runs BLE on its own main thread and
re-serves every line the camera sends on a local TCP socket, so anything can read it as if the
camera were on WiFi:

    uv run flybrain-xiao-bridge                      # FlyCam -> tcp://127.0.0.1:3334
    uv run fly-classify --camera-wifi 127.0.0.1:3334 --open

It forwards the camera's bytes verbatim (the FV and POS lines), so the normal TCP reader parses
them unchanged.
"""

from __future__ import annotations

import argparse
import asyncio

NUS_TX = "6e400003-b5a3-f393-e0a9-e50e24dcca9e"


async def run(name: str, host: str, port: int) -> None:
    from bleak import BleakClient, BleakScanner

    clients: set[asyncio.StreamWriter] = set()

    async def on_client(_reader, writer):
        clients.add(writer)
        try:
            await _reader.read()  # blocks until the client disconnects
        except Exception:  # noqa: BLE001
            pass
        finally:
            clients.discard(writer)

    server = await asyncio.start_server(on_client, host, port)
    print(f"flybrain-xiao-bridge: serving tcp://{host}:{port}; looking for BLE '{name}'...", flush=True)

    def on_notify(_char, data: bytearray):
        for w in list(clients):
            try:
                w.write(bytes(data))
            except Exception:  # noqa: BLE001 - drop a dead client
                clients.discard(w)

    async with server:
        while True:
            dev = await BleakScanner.find_device_by_name(name, timeout=8.0)
            if dev is None:
                continue
            try:
                async with BleakClient(dev) as c:
                    print(f"flybrain-xiao-bridge: connected to {name}", flush=True)
                    await c.start_notify(NUS_TX, on_notify)
                    while c.is_connected:
                        await asyncio.sleep(0.2)
                print(f"flybrain-xiao-bridge: {name} disconnected, re-scanning...", flush=True)
            except Exception as e:  # noqa: BLE001
                print(f"flybrain-xiao-bridge: BLE error ({e}), retrying...", flush=True)
                await asyncio.sleep(1.0)


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(prog="flybrain-xiao-bridge", description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--name", default="FlyCam", help="camera BLE device name")
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--port", type=int, default=3334)
    a = ap.parse_args(argv)
    try:
        asyncio.run(run(a.name, a.host, a.port))
    except KeyboardInterrupt:
        pass
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
