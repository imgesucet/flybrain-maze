"""fly-chase: run the red-can chase benchmark and show every metric on a dashboard.

    uv run fly-chase --open                 # run the benchmark, open the metrics dashboard
    uv run fly-chase --print                # just print the table to the terminal
    uv run fly-chase --layouts 40 --seeds 5 # heavier run (more can start positions)

The dashboard compares the fly pursuit connectome against its shuffled-wiring controls
(rewired, random) and standard baselines (proportional, bang-bang) on: reach rate, time,
path efficiency, time-in-view and mean bearing error.
"""

from __future__ import annotations

import argparse
import json
import signal
import sys
import threading
import time
import webbrowser
from importlib import resources

from flybrain_demo_api.web import DashboardServer, FrameHub
from flybrain_models.chase_benchmark import METRIC_LABELS, MODELS, format_table, run


def build_parser() -> argparse.ArgumentParser:
    ap = argparse.ArgumentParser(prog="fly-chase", description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--layouts", type=int, default=24, help="can start positions")
    ap.add_argument("--seeds", type=int, default=3, help="repeats per layout")
    ap.add_argument("--http-port", type=int, default=8772, help="dashboard port")
    ap.add_argument("--open", action="store_true", help="open the dashboard in a browser")
    ap.add_argument("--no-open", action="store_true", help="never open a browser")
    ap.add_argument("--print", dest="print_only", action="store_true", help="print table and exit")
    return ap


def main(argv: list[str] | None = None) -> int:
    a = build_parser().parse_args(argv)
    print(f"fly-chase: running the chase benchmark ({a.layouts} layouts x {a.seeds} seeds)...",
          flush=True)
    results = run(layouts=a.layouts, seeds=a.seeds)
    print(format_table(results))
    if a.print_only:
        return 0

    frame = {
        "models": list(MODELS),
        "metrics": {k: {"label": v[0], "unit": v[1], "higher_better": v[2]}
                    for k, v in METRIC_LABELS.items()},
        "results": results,
        "layouts": a.layouts,
        "seeds": a.seeds,
    }
    hub = FrameHub()

    def on_command(cmd: dict) -> dict:
        if cmd.get("action") == "rerun":
            new = run(layouts=a.layouts, seeds=a.seeds)
            frame["results"] = new
            hub.publish(dict(frame))
            return {"ok": True}
        return {"ok": False, "error": "unknown action"}

    page = resources.files("fly_chase").joinpath("static/index.html").read_bytes()
    try:
        server = DashboardServer(hub, on_command, port=a.http_port, page=page).start()
    except OSError as e:
        print(f"fly-chase: dashboard port {a.http_port} unavailable ({e})", file=sys.stderr)
        return 5
    hub.publish(dict(frame))
    print(f"fly-chase: dashboard at {server.url}", flush=True)
    if a.open and not a.no_open:
        webbrowser.open(server.url)

    stop = threading.Event()
    signal.signal(signal.SIGINT, lambda *_: stop.set())
    signal.signal(signal.SIGTERM, lambda *_: stop.set())
    try:
        while not stop.is_set():
            stop.wait(0.2)
    finally:
        server.stop()
    return 0


if __name__ == "__main__":
    sys.exit(main())
