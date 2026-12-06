"""fly-classify: a mushroom-body circuit learns a colour in one shot, then drives the dog.

The fly's mushroom body is shown ONE example of each colour (one-shot learning), then it
watches a stream of colour readings -- from the XIAO camera (--camera) or synthetic (--mock) --
classifies each and sends the mapped skill to the robot. One dashboard shows the live colour
feature the camera senses, the circuit's decision, and the action.

    uv run fly-classify --mock --open                      # synthetic colours, no hardware
    uv run fly-classify --camera /dev/cu.usbmodem101 --no-robot --open   # real camera, no dog
    uv run fly-classify --camera /dev/cu.usbmodem101 --port /dev/cu.usbserial-XXXX --i-have-space
    uv run fly-classify --benchmark                        # the comparison table, then exit

Teaching: with --mock the circuit auto-learns a clean example per colour. With --camera, point
the camera at each colour and click "Teach <colour>" on the dashboard.
"""

from __future__ import annotations

import argparse
import signal
import sys
import threading
import time
import webbrowser
from importlib import resources

import numpy as np
from flybrain_demo_api.web import DashboardServer, FrameHub
from flybrain_edge.bittle import Bittle, MockBittle, MockTransport, TransportError, open_transport
from flybrain_edge.bittle.robot import BittleError
from flybrain_models.mushroom import make_baseline

from .features import SyntheticColors


def _skill(token: str):
    return lambda bot: bot.skill(token)


ACTIONS = {
    "sit": _skill("sit"),
    "stand": lambda bot: bot.stand(),
    "walk": _skill("wkF"),
    "back": _skill("bk"),
    "left": _skill("vtL"),
    "right": _skill("vtR"),
    "rest": lambda bot: bot.rest(),
}


def parse_map(text: str) -> list[tuple[str, str]]:
    pairs = []
    for part in text.split(","):
        part = part.strip()
        if not part:
            continue
        colour, _, action = part.partition(":")
        colour, action = colour.strip(), action.strip()
        if not colour or action not in ACTIONS:
            raise ValueError(f"bad mapping {part!r}; actions: {', '.join(sorted(ACTIONS))}")
        pairs.append((colour, action))
    return pairs


def build_parser() -> argparse.ArgumentParser:
    ap = argparse.ArgumentParser(
        prog="fly-classify",
        description=__doc__,
        formatter_class=argparse.RawDescriptionHelpFormatter,
    )
    link = ap.add_mutually_exclusive_group()  # the Flydeck contract: --mock, --port, --ble
    link.add_argument("--mock", action="store_true", help="simulated robot (no hardware)")
    link.add_argument("--port", metavar="PATH", help="robot USB serial device")
    link.add_argument("--ble", nargs="?", const="", default=None, metavar="NAME", help="robot Bluetooth LE")
    ap.add_argument("--no-robot", action="store_true", help="run the camera + circuit with no robot")
    ap.add_argument("--camera", metavar="PATH", help="XIAO camera serial device (else synthetic colours)")
    ap.add_argument("--camera-wifi", metavar="HOST[:PORT]", nargs="?", const="192.168.4.1:3333",
                    help="read the XIAO camera over WiFi (join the 'FlyCam' network first)")
    ap.add_argument("--camera-ble", metavar="NAME", nargs="?", const="FlyCam",
                    help="read the XIAO camera over Bluetooth LE (device name, default FlyCam)")
    ap.add_argument("--classifier", choices=("mushroom", "no-apl", "prototype", "nn"), default="mushroom",
                    help="mushroom = the fly circuit; others are controls/baselines")
    ap.add_argument("--map", default="red:sit,blue:stand",
                    help="colour:action pairs, e.g. 'red:sit,blue:stand,green:walk'")
    ap.add_argument("--i-have-space", action="store_true", help="allow robot motion (legs move)")
    ap.add_argument("--http-port", type=int, default=8771, help="dashboard port (0 = any)")
    ap.add_argument("--open", action="store_true", help="open the dashboard in a browser")
    ap.add_argument("--no-open", action="store_true", help="never open a browser")
    ap.add_argument("--interval", type=float, default=0.3, help="seconds between decisions")
    ap.add_argument("--duration", type=float, default=None, help="stop after N seconds")
    ap.add_argument("--confidence", type=float, default=0.05, help="min margin to act")
    ap.add_argument("--noise", type=float, default=0.15, help="synthetic colour noise")
    ap.add_argument("--n-pn", type=int, default=12, help="feature length for synthetic colours")
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--benchmark", action="store_true", help="print the comparison table and exit")
    return ap


def fail(code: int, message: str) -> int:
    print(f"fly-classify: {message}", file=sys.stderr)
    return code


def main(argv: list[str] | None = None) -> int:  # noqa: C901 - one linear setup+loop, kept together
    a = build_parser().parse_args(argv)
    if a.benchmark:
        from flybrain_models.mushroom_benchmark import format_table, run
        print(format_table(run()))
        return 0
    try:
        mapping = parse_map(a.map)
    except ValueError as e:
        return fail(2, str(e))
    if not mapping:
        return fail(2, "--map is empty")
    colours = [c for c, _ in mapping]
    actions = [act for _, act in mapping]
    needs_space = any(act != "rest" for act in actions)
    use_robot = not a.no_robot
    if use_robot and needs_space and not (a.i_have_space or a.mock):
        return fail(2, "the robot will move: clear space and add --i-have-space (or --no-robot)")

    # --- the colour feature source: real camera (USB or WiFi) or synthetic -----------------
    camera = None
    if a.camera or a.camera_wifi or a.camera_ble:
        if a.camera_ble:
            from flybrain_edge.xiao import BleCameraStream
            camera = BleCameraStream(a.camera_ble)
            where = f"BLE '{a.camera_ble}'"
        elif a.camera_wifi:
            from flybrain_edge.xiao import TcpCameraStream
            host, _, port = a.camera_wifi.partition(":")
            camera = TcpCameraStream(host or "192.168.4.1", int(port or 3333))
            where = f"WiFi {host or '192.168.4.1'}:{port or 3333} (join the 'FlyCam' network)"
        else:
            from flybrain_edge.xiao import CameraStream
            camera = CameraStream(a.camera)
            where = a.camera
        try:
            camera.start()
        except Exception as e:  # noqa: BLE001 - say why the camera could not open
            return fail(4, f"cannot open camera ({where}): {e}")
        n_pn = camera.n_pn
        print(f"fly-classify: camera via {where}; waiting for the first frame...")
        if not camera.wait_ready(timeout=12.0):
            print("fly-classify: no camera frame yet (camera flashed? AP joined?)", file=sys.stderr)
        world = None
    else:
        n_pn = a.n_pn
        world = SyntheticColors(colours, n_pn=n_pn, noise=a.noise, seed=a.seed)

    clf = make_baseline(a.classifier, n_pn, len(colours), seed=a.seed) \
        if a.classifier in ("mushroom", "no-apl") else make_baseline(a.classifier, n_pn, len(colours))
    taught = [0] * len(colours)

    def teach(label: int, u) -> bool:
        if u is None:
            return False
        if a.classifier == "no-apl" and not any(taught):
            clf.calibrate_apl_off([u + np.random.default_rng(i).normal(0, 0.05, n_pn) for i in range(30)])
        clf.learn(u, label)
        taught[label] += 1
        return True

    if world is not None:  # synthetic: auto-teach one clean example per colour
        for c in range(len(colours)):
            teach(c, world.clean(c))
        print("fly-classify: taught synthetic colours: "
              + ", ".join(f"{c}->{act}" for c, act in mapping))

    # --- Safety rule 1: first Ctrl-C only asks us to finish --------------------------------
    stop = threading.Event()

    def on_signal(*_):
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        signal.signal(signal.SIGTERM, signal.SIG_IGN)
        stop.set()

    previous = signal.signal(signal.SIGINT, on_signal), signal.signal(signal.SIGTERM, on_signal)

    # --- the robot (optional) ---------------------------------------------------------------
    bot = None
    if use_robot:
        transport = MockTransport(MockBittle()) if a.mock else open_transport(port=a.port, ble=a.ble)
        bot = Bittle(transport)
        try:
            bot.connect(boot_timeout=0.5 if a.mock else 12.0)
        except (TransportError, BittleError) as e:
            try:
                transport.close()
            except Exception:  # noqa: BLE001, S110
                pass
            if camera:
                camera.close()
            signal.signal(signal.SIGINT, previous[0]); signal.signal(signal.SIGTERM, previous[1])
            return fail(4, f"cannot connect to robot: {e} (try --no-robot to sense only)")

    # --- the dashboard ----------------------------------------------------------------------
    hub = FrameHub()
    latest_feature = {"u": None}

    def on_command(cmd: dict) -> dict:
        act = cmd.get("action")
        if act == "teach":
            label = int(cmd.get("label", -1))
            if not 0 <= label < len(colours):
                return {"ok": False, "error": "bad label"}
            src = latest_feature["u"] if camera else (world.sample(label) if world else None)
            if teach(label, src):
                return {"ok": True}
            return {"ok": False, "error": "no feature to teach (point the camera at the colour)"}
        if act == "reset":
            clf.reset_readout()
            for i in range(len(taught)):
                taught[i] = 0
            return {"ok": True}
        return {"ok": False, "error": "unknown action"}

    page = resources.files("fly_classify").joinpath("static/index.html").read_bytes()
    try:
        server = DashboardServer(hub, on_command, port=a.http_port, page=page).start()
    except OSError as e:
        if bot:
            bot.close()
        if camera:
            camera.close()
        signal.signal(signal.SIGINT, previous[0]); signal.signal(signal.SIGTERM, previous[1])
        return fail(5, f"dashboard port {a.http_port} unavailable ({e})")
    print(f"fly-classify: dashboard at {server.url}", flush=True)
    if a.open and not a.no_open:
        webbrowser.open(server.url)

    source = (("camera (BLE)" if a.camera_ble else "camera (WiFi)" if a.camera_wifi
               else f"camera {a.camera}") if camera else "synthetic colours")

    # The fly pursuit connectome: turn the red can's horizontal position into a steer command,
    # so the camera dashboard also shows the fly BRAIN deciding which way to go toward the can.
    import math as _math
    brain = None
    try:
        from flybrain_models.pursuit import PursuitCircuit
        brain = PursuitCircuit.from_pack("pursuit", variant="connectome")
        FOV_HALF = _math.radians(30.0)
    except Exception as e:  # noqa: BLE001 - the colour demo still works without the brain
        print(f"fly-classify: pursuit connectome unavailable ({e}); steering panel off", file=sys.stderr)
    code = 0
    t0 = time.monotonic()
    last_sent = None
    try:
        if bot:
            bot.stand()
        while not stop.is_set():
            if a.duration is not None and time.monotonic() - t0 >= a.duration:
                break
            # get the current colour feature
            if camera:
                u = camera.latest(max_age=1.0)
                truth = None
            else:
                truth = world.random_class()
                u = world.sample(truth)
            latest_feature["u"] = u
            position = camera.latest_pos() if (camera and hasattr(camera, "latest_pos")) else None

            # fly brain: red position -> bearing -> pursuit connectome -> steer toward the can
            steering = None
            if brain is not None:
                red_cov = (position or {}).get("red_coverage", 0.0)
                if position is not None and red_cov > 0.02:
                    bearing = -float(position["red_x"]) * FOV_HALF  # +x = right of centre -> turn right
                    out = brain.step(bearing, a.interval)
                    turn = float(out.turn)
                    direction = "LEFT" if turn > 0.08 else ("RIGHT" if turn < -0.08 else "CENTER")
                    # gait decision (from fly_pursuit.walk): size says how close, turn says which way
                    if red_cov >= 0.35:          # can fills the view -> arrived
                        gait, skill = "ARRIVED", "sit"
                    elif abs(turn) > 1.0:        # big turn -> spin in place toward it
                        gait, skill = ("SPIN LEFT", "vtL") if turn > 0 else ("SPIN RIGHT", "vtR")
                    elif abs(turn) > 0.15:       # small turn -> walk while curving
                        gait, skill = ("WALK LEFT", "wkL") if turn > 0 else ("WALK RIGHT", "wkR")
                    else:                        # centred -> walk straight at it
                        gait, skill = "WALK FORWARD", "wkF"
                    steering = {"turn": round(turn, 3), "direction": direction, "gait": gait,
                                "skill": skill, "bearing_deg": round(_math.degrees(bearing), 1),
                                "locked": True, "red_coverage": round(red_cov, 3)}
                else:
                    brain.step(None, a.interval)
                    steering = {"turn": 0.0, "direction": "SEARCH", "gait": "SEARCH",
                                "skill": None, "locked": False, "red_coverage": round(red_cov, 3)}

            pred, margin, scores = (clf.predict(u) if u is not None else (-1, 0.0, np.zeros(len(colours))))
            action = actions[pred] if pred >= 0 else None
            acted = False
            if u is not None and pred >= 0 and margin >= a.confidence and any(taught):
                if bot and (action != last_sent or action in ("walk", "left", "right", "back")):
                    ACTIONS[action](bot)
                    acted = True
                last_sent = action

            hub.publish({
                "source": source,
                "classifier": a.classifier,
                "colours": colours,
                "actions": actions,
                "taught": list(taught),
                "feature": [round(float(x), 4) for x in u] if u is not None else None,
                "position": position,
                "steering": steering,
                "n_bins": n_pn,
                "pred": pred,
                "pred_name": colours[pred] if pred >= 0 else None,
                "margin": round(float(margin), 3),
                "action": action,
                "acted": acted,
                "truth_name": colours[truth] if truth is not None else None,
                "camera_frames": camera.frames if camera else None,
                "robot": (None if not bot else {
                    "link": bot.transport.description if hasattr(bot, "transport") else "robot",
                    "last_action": last_sent,
                }),
                "any_taught": any(taught),
            })
            stop.wait(a.interval)
    except Exception as e:  # noqa: BLE001 - any error must still rest the robot
        print(f"fly-classify: error: {e!r}", file=sys.stderr)
        code = 1
    finally:
        if bot:
            bot.close()
        if camera:
            camera.close()
        server.stop()
        signal.signal(signal.SIGINT, previous[0]); signal.signal(signal.SIGTERM, previous[1])
    print(f"fly-classify: done. camera frames: {camera.frames if camera else 'n/a'}. "
          + ("robot resting." if bot else "no robot."))
    return code


if __name__ == "__main__":
    sys.exit(main())
