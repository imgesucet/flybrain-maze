"""Whole-body pursuit: the fly circuit steers the WALKING dog toward red and it walks up to it.

  uv run flybrain-bittle ble-run -- uv run python -m fly_pursuit.walk --ble BittleD0_BLE \
      --flycam-port /dev/cu.usbmodem2101 --axis y --flip

Each tick (10 Hz): the camera (on the head, head held straight) gives the red's bearing and how
much of the image is red. The pursuit circuit (LC10a -> AOTU019/025 -> DNa02, FlyWire) turns
that bearing into a turn command, as it does for the head. The body then:
  no red                         -> stop (balance)
  big turn command               -> turn in place toward the red (vtL / vtR)
  some turn command              -> walk forward-left / forward-right (wkL / wkR)
  small turn, red still small    -> walk forward (wkF)
  red fills >= --close per mille -> arrived: stop (balance)
Thresholds are the circuit's own turn command for a target at 8 and 25 deg, so every
controller (connectome, rewired, random) is judged by its own output. A gait is sent only
when the choice changes and has held for 0.4 s. Ctrl-C (or --max-s) stops and rests.
"""

from __future__ import annotations

import argparse
import math
import signal
import threading
import time

from flybrain_edge.bittle import Bittle, open_transport
from flybrain_edge.bittle import protocol as P

from .controllers import CONTROLLERS
from .flycam import FlyCamReader, FlyCamSerial

GAITS = {"stop": "balance", "spin_L": "vtL", "spin_R": "vtR", "walk_L": "trL",
         "walk_R": "trR", "forward": "trF", "arrived": "sit", "search": "sit", "wait": "sit"}
SLOW = {"walk_L": "wkL", "walk_R": "wkR", "forward": "wkF"}


def make_controller(name: str):
    return CONTROLLERS[name].make()


def main(argv=None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--ble", required=True, help="the robot's Bluetooth name, e.g. BittleD0_BLE")
    ap.add_argument("--flycam-port", required=True)
    ap.add_argument("--axis", choices=("x", "y"), default="x")
    ap.add_argument("--flip", action="store_true")
    ap.add_argument("--fov", type=float, default=60.0)
    ap.add_argument("--controller", default="connectome", choices=sorted(CONTROLLERS))
    ap.add_argument("--close", type=int, default=120, help="red per mille of the image = arrived")
    ap.add_argument("--close-y", type=float, default=550, help="red this low in the image = arrived")
    ap.add_argument("--slow", action="store_true", help="walk (wk*) instead of trot (tr*)")
    ap.add_argument("--straight-deg", type=float, default=4.0)
    ap.add_argument("--spin-deg", type=float, default=12.0)
    ap.add_argument("--max-s", type=float, default=180.0)
    ap.add_argument("--log", default=None, help="CSV of every tick (default runs/fly-walk-<controller>-<time>.csv)")
    a = ap.parse_args(argv)

    reader = FlyCamReader(fov_deg=a.fov, flip=a.flip, axis=a.axis)
    cam = FlyCamSerial(reader, a.flycam_port)
    cam.start()
    ctl = make_controller(a.controller)

    def turn_at(deg):
        ctl.reset()
        out = ctl.step(math.radians(deg), 1.0)
        ctl.reset()
        return abs(out.turn)

    t_walk, t_spin = turn_at(a.straight_deg), turn_at(a.spin_deg)
    gaits = {**GAITS, **(SLOW if a.slow else {})}
    print(f"fly-walk: controller {a.controller}; turn thresholds {t_walk:.3f} / {t_spin:.3f} rad/s",
          flush=True)

    bot = Bittle(open_transport(ble=a.ble))
    bot.connect(boot_timeout=12.0)
    print(f"fly-walk: connected to {bot.transport.description}", flush=True)
    bot.skill(P.SKILL_BALANCE, timeout=5.0)
    bot.set_joint(P.JOINT_HEAD_PAN, 0)

    stop = threading.Event()
    signal.signal(signal.SIGINT, lambda *_: stop.set())
    signal.signal(signal.SIGTERM, lambda *_: stop.set())

    import csv
    from pathlib import Path

    log_path = Path(a.log or f"runs/fly-walk-{a.controller}-{time.strftime('%Y%m%d-%H%M%S')}.csv")
    log_path.parent.mkdir(parents=True, exist_ok=True)
    log_f = open(log_path, "w", newline="", buffering=1)
    log = csv.writer(log_f)
    log.writerow(["t", "controller", "red_permille", "red_y", "bearing_deg", "turn", "state"])
    print(f"fly-walk: logging to {log_path}", flush=True)
    current, pending, pending_since = "stop", "stop", time.monotonic()
    lost_since, searched = None, False
    t0 = last_t = last_print = time.monotonic()
    try:
        while not stop.is_set() and time.monotonic() - t0 < a.max_s:
            now = time.monotonic()
            dt, last_t = now - last_t, now
            reader.pan = 0.0
            inp = reader.input(now, 0.0)
            red = reader.red or 0
            out = ctl.step(inp.bearing, dt)
            turn = out.turn
            ry = reader.red_y if reader.red_y is not None else 0.0
            if inp.bearing is None:
                if lost_since is None:
                    lost_since = now
                gone = now - lost_since
                if current in ("arrived", "wait"):
                    want = current  # stay sitting after arriving
                elif gone < 0.6 and current not in ("search",):
                    want = current  # a flicker of the camera: keep going
                elif gone < 2.5:
                    want = "stop"
                elif searched is False:
                    want, searched = "search", now  # "where did it go?": wave
                elif now - searched < 3.0:
                    want = "search"
                else:
                    want = "wait"
            elif current in ("arrived", "wait") and red >= a.close * 0.6 and abs(turn) < t_walk:
                # sitting tilts the camera, so only the red's size counts here: stay sitting
                # until the red shrinks (moved away) or moves to the side
                want = "arrived"
            elif current not in ("arrived", "wait") and (red >= a.close or ry >= a.close_y) \
                    and abs(turn) < t_spin:
                want = "arrived"
            elif abs(turn) >= t_spin:
                want = "spin_L" if turn > 0 else "spin_R"
            elif abs(turn) >= t_walk:
                want = "walk_L" if turn > 0 else "walk_R"
            else:
                want = "forward"
            if inp.bearing is not None:
                lost_since, searched = None, False
            if want != pending:
                pending, pending_since = want, now
            if pending != current and now - pending_since >= 0.2:
                current = pending
                bot.skill(gaits[current], wait=False, timeout=1.5)
            log.writerow([f"{now - t0:.2f}", a.controller, red, f"{ry:.0f}",
                          "" if inp.bearing is None else f"{math.degrees(inp.bearing):.2f}",
                          f"{turn:.3f}", current])
            if now - last_print > 0.5:
                last_print = now
                b = "-" if inp.bearing is None else f"{math.degrees(inp.bearing):+5.1f}"
                print(f"red {red:4d}  y {ry:+5.0f}  bearing {b}  turn {turn:+.3f}  -> {current}", flush=True)
            time.sleep(0.1)
    finally:
        print("fly-walk: stopping, resting", flush=True)
        try:
            bot.skill(P.SKILL_BALANCE, timeout=5.0)
            bot.close(rest=True)
        except Exception as e:  # noqa: BLE001
            print(f"fly-walk: {e}", flush=True)
        cam.stop()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
