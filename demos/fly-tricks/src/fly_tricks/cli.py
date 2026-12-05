"""fly-tricks: teach the robot dog tricks by touch (or hand gestures), one example each.

A mushroom body wired from FlyWire learns each gesture in one shot (no backprop) and keeps
every old trick. A standard MLP, trained by backprop on the same examples the same way (on the
device, no stored data), learns alongside it; the dashboard shows both answers.

uv run fly-tricks --mock --open                 # simulated robot and hand
uv run fly-tricks --port /dev/cu.usbmodem1101   # real robot over USB
uv run flybrain-bittle ble-run -- uv run fly-tricks --ble

Modes (dashboard): TEACH a trick (the next gesture is learned for it), PLAY (gestures make the
dog do the trick the fly brain recognises), QUIZ (the page names a gesture; both models answer;
live accuracy table).
"""

from __future__ import annotations

import argparse
import random
import signal
import sys
import threading
import time
import webbrowser
from importlib import resources

import numpy as np

from flybrain_demo_api import status
from flybrain_demo_api.web import DashboardServer, FrameHub
from flybrain_edge.bittle import Bittle, MockBittle, MockTransport, TransportError, open_transport
from flybrain_edge.bittle import protocol as P
from flybrain_edge.bittle.mock import wrap_deg
from flybrain_edge.bittle.robot import BittleError
from flybrain_models.escape import raw_to_proximity

from .baselines import MLP
from . import gestures as IR
from . import touch as TOUCH
from .mb import MBPack, MushroomBody

# trick slot -> (label, robot skill). Postures and arm moves only: nothing walks.
TRICKS = [
    ("Sit", "sit"),
    ("Say hi", "hi"),
    ("Stretch", "str"),
    ("Butt up", "buttUp"),
    ("Pee", "pee"),
    ("Pick up", "pick"),
    ("Head wag", "_wag"),
]
ONSET = 0.08  # IR: proximity that starts a gesture
REJECT = 0.25  # fly brain: below this MBON score it says "I don't know that one"


def build_parser():
    ap = argparse.ArgumentParser(prog="fly-tricks", description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    link = ap.add_mutually_exclusive_group()
    link.add_argument("--mock", action="store_true", help="simulated robot and hand")
    link.add_argument("--port", metavar="PATH")
    link.add_argument("--ble", nargs="?", const="", default=None, metavar="NAME")
    ap.add_argument("--http-port", type=int, default=8791)
    ap.add_argument("--open", action="store_true")
    ap.add_argument("--no-open", action="store_true")
    ap.add_argument("--sense", default="touch", choices=("touch", "ir"),
                    help="touch: the robot's own IMU (no extra hardware); ir: double IR sensor on 39/36")
    ap.add_argument("--imu", default="stream", choices=("stream", "poll"),
                    help="stream: robot prints IMU continuously ('gP', ~90 Hz on B10_250717, "
                    "best over Bluetooth); poll: ask 20x/s ('gp')")
    ap.add_argument("--log-dir", default="runs", help="raw IMU log folder (fly-tricks-<time>)")
    ap.add_argument("--pins", default="36,39", help="IR sensor pins, left first")
    ap.add_argument("--rate", type=float, default=30.0, help="sensor reads per second")
    ap.add_argument("--no-act", action="store_true", help="never move the robot (observe)")
    ap.add_argument("--duration", type=float, default=None)
    ap.add_argument("--variant", default="connectome",
                    choices=("connectome", "shuffled", "random_dense", "no_apl"))
    return ap


def fail(code, msg):
    print(f"fly-tricks: {msg}", file=sys.stderr)
    status.failed(msg)
    return code


class TouchMock(MockBittle):
    """The kit's simulated robot, plus a simulated person handling it: a touch script adds
    yaw/pitch/roll (deg) to what the IMU reports."""

    touch_fn = None
    touch_t0 = 0.0

    def touch_offset(self, now):
        if self.touch_fn is None:
            return np.zeros(3)
        t = now - self.touch_t0
        return self.touch_fn(t)

    def _print6axis(self, now: float) -> None:
        if not self.update_gyro or now - self._last_print < P.IMU_MIN_PRINT_INTERVAL_S:
            return
        self._last_print = now
        dy, dp, dr = self.touch_offset(now)
        yaw = wrap_deg(self.world_yaw - self._boot_world_yaw + dy + self.rng.gauss(0, self.imu_noise))
        pitch = self.rng.gauss(0.5, 0.2) + dp
        roll = self.rng.gauss(-0.8, 0.2) + dr
        self._emit(f"ICM:{0.05:6.2f}{-0.1:6.2f}{10.0:6.2f}{yaw:7.1f}{pitch:7.1f}{roll:7.1f}\t",
                   newline=not self.ble_framing)


def touch_script(gesture: str, seed: int):
    rng = np.random.default_rng(seed)
    t = np.arange(0, 3.4, 0.01)
    Y = TOUCH.profile(gesture, t, rng)

    def fn(tt):
        if tt < 0 or tt > t[-1]:
            return np.zeros(3)
        return np.array([np.interp(tt, t, Y[:, k]) for k in range(3)])

    return fn


def mock_script(gesture: str, seed: int):
    """A simulated hand doing one gesture, in the mock sensor's units (cm, side)."""
    g = IR.make(gesture, np.random.default_rng(seed), rate_hz=60.0, noise_sd=0.0)
    # recover distances from proximities (inverse of the 5-12 cm band) and map to the mock
    # sensor's 12-20 cm band; side from which channel is nearer
    t = g.t
    dl = 0.12 - g.prox_l * 0.07
    dr = 0.12 - g.prox_r * 0.07

    def fn(tt):
        if tt < 0 or tt > t[-1]:
            return 80.0, 0.0
        a, b = np.interp(tt, t, dl), np.interp(tt, t, dr)
        d = min(a, b)
        if d >= 0.119:
            return 80.0, 0.0
        side = float(np.clip((b - a) / 0.03, -1, 1))
        return 12.0 + (d - 0.05) / 0.07 * 8.0 + 2.0, side

    return fn


class App:
    def __init__(self, bot, mock, a):
        self.bot, self.mock, self.a = bot, mock, a
        self.pins = [int(p) for p in a.pins.split(",")]
        self.sense = a.sense
        self.S = TOUCH if a.sense == "touch" else IR
        self.mb = MushroomBody(MBPack.load(), a.variant, reject=REJECT, sense=a.sense)
        self.mlp = MLP(mode="online")
        self.lock = threading.Lock()
        self.mode = "play"
        self.teach_slot = None
        self.base = {p: 3400.0 for p in self.pins}
        self.buf_t, self.buf_l, self.buf_r = [], [], []
        self.buf_y = []  # touch: (yaw, pitch, roll) per sample
        self.rest = np.zeros(3)  # touch: resting pose, for the drawing (follows slowly when idle)
        self.last_sample_t = time.monotonic()
        self.n_samples = 0
        self.rate_hz = 0.0
        self._rate_win = []
        self.stale = False
        self.imu_log = None
        self.imu_mode = "stream"
        self.voltage = None
        self._last_kick = 0.0
        self.kicks = 0
        self.onset_t = None
        self.busy_until = 0.0
        self.log = []  # recent events for the page
        self.quiz_target = None
        self.quiz = {"fly": [0, 0], "mlp": [0, 0]}
        self.taught = {}  # slot -> examples
        self.last_kc = []
        self.pending = []  # actions from the page
        self.phase = "starting"
        self.mock_seed = 100
        self.doing = "up"  # what the robot was last told: a skill name, "_wag" or "up"
        self.doing_since = time.monotonic()

    # ---- page commands ----
    def command(self, cmd):
        act = cmd.get("action")
        with self.lock:
            if act == "teach":
                self.mode, self.teach_slot = "teach", int(cmd["slot"])
                self.say(f"Show me the gesture for '{TRICKS[self.teach_slot][0]}'")
            elif act == "play":
                self.mode, self.teach_slot = "play", None
                self.say("Play: do a gesture")
            elif act == "quiz":
                self.mode = "quiz"
                self.next_quiz()
            elif act == "zero":
                if self.buf_y:
                    self.rest = np.array(self.buf_y[-1], float)
                self.say("Zeroed: this pose is now 0°")
            elif act == "reset":
                self.mb = MushroomBody(MBPack.load(), self.a.variant, reject=REJECT, sense=self.sense)
                self.mlp = MLP(mode="online")
                self.taught, self.quiz = {}, {"fly": [0, 0], "mlp": [0, 0]}
                self.say("Forgot everything")
            elif act == "mock_gesture" and self.mock is not None:
                g = self.S.GESTURES[int(cmd["gesture"])]
                self.mock_seed += 1
                if self.sense == "touch":
                    self.mock.touch_fn = touch_script(g, self.mock_seed)
                    self.mock.touch_t0 = self.mock.clock()
                else:
                    self.mock.hand.run_script(mock_script(g, self.mock_seed), self.mock.clock())
            else:
                return {"ok": False, "error": "unknown action"}
        return {"ok": True}

    def next_quiz(self):
        taught = sorted(self.taught)
        if not taught:
            self.say("Teach some tricks first")
            self.mode = "play"
            return
        self.quiz_target = random.choice(taught)
        self.say(f"Quiz: do the gesture for '{TRICKS[self.quiz_target][0]}'")

    def say(self, text):
        self.log.insert(0, {"t": time.strftime("%H:%M:%S"), "text": text})
        del self.log[12:]

    # ---- sensor ----
    def calibrate(self, stop):
        if self.sense == "touch":
            self.phase = "calibrating: don't touch the robot (2 s)"
            status.state("calibrating", "don't touch the robot")
            stop.wait(2.0)
            ys = [(s.yaw_deg, s.pitch_deg, s.roll_deg) for s in self.bot.drain_samples()]
            if not ys:
                self.say("No IMU readings: is the robot's IMU working? (try reconnecting)")
            else:
                self.rest = np.median(np.array(ys), 0)
            self.phase = "ready"
            return
        self.phase = "calibrating: keep hands away (2 s)"
        status.state("calibrating", "keep hands away")
        vals = {p: [] for p in self.pins}
        t0 = time.monotonic()
        while time.monotonic() - t0 < 2.0 and not stop.is_set():
            for s in self.bot.drain_analog():
                for p in self.pins:
                    vals[p].append(s.values.get(p, 0))
            stop.wait(0.05)
        for p in self.pins:
            if vals[p]:
                self.base[p] = float(np.median(vals[p]))
        low = [p for p in self.pins if self.base[p] < 1500]
        if low:
            self.say(f"Sensor pin(s) {low} read low: check the IR sensor is on socket 39/36")
        self.phase = "ready"

    def tick(self):
        if self.sense == "touch":
            return self.tick_touch()
        now = time.monotonic()
        for s in self.bot.drain_analog():
            pl = raw_to_proximity(s.values.get(self.pins[0], 3400), self.base[self.pins[0]])
            pr = raw_to_proximity(s.values.get(self.pins[1], 3400), self.base[self.pins[1]])
            self.buf_t.append(s.t)
            self.buf_l.append(pl)
            self.buf_r.append(pr)
            if self.onset_t is None and s.t > self.busy_until and max(pl, pr) > ONSET:
                self.onset_t = s.t
        cut = now - 6.0
        while self.buf_t and self.buf_t[0] < cut:
            self.buf_t.pop(0), self.buf_l.pop(0), self.buf_r.pop(0)
        if self.onset_t is not None and now - self.onset_t >= WINDOW_S - PRE_S:
            x = IR.encode(np.array(self.buf_t), np.array(self.buf_l), np.array(self.buf_r), self.onset_t)
            self.onset_t = None
            self.busy_until = now + 0.4
            self.gesture(x)

    def link_ok(self) -> bool:
        """False once Bluetooth has dropped (bleak's client says so; Bittle.connected does not)."""
        c = getattr(self.bot.transport, "_client", None)
        if c is not None and not getattr(c, "is_connected", True):
            if not getattr(self, "_link_lost", False):
                self._link_lost = True
                self.say("BLUETOOTH LINK LOST. Check the battery and that the Petoi phone app is "
                         "closed, then restart (Ctrl-C in the terminal)")
                print("fly-tricks: Bluetooth link lost", file=sys.stderr, flush=True)
            return False
        return self.bot.connected

    def tick_touch(self):
        now = time.monotonic()
        samples = self.bot.drain_samples()
        if samples:
            self.last_sample_t = now
            self.n_samples += len(samples)
            self._rate_win.append((now, len(samples)))
        self._rate_win = [(t, n) for t, n in self._rate_win if now - t < 2.0]
        self.rate_hz = sum(n for _, n in self._rate_win) / 2.0
        was = self.stale
        self.stale = now - self.last_sample_t > 1.5 or not self.link_ok()
        if self.stale and not was:
            self.say("No data from the robot: asking it to stream again")
            status.state("attention", "no IMU data from the robot")
        if self.stale and self.link_ok() and now - self._last_kick > 2.0 and self.sense == "touch":
            # the firmware stops printing sometimes (e.g. after its fall recovery): ask again;
            # after 3 failed tries fall back to asking for each reading
            self._last_kick = now
            self.kicks += 1
            try:
                if self.imu_mode == "stream" and self.kicks <= 3:
                    self.bot.stream_imu(True)
                elif self.imu_mode == "stream":
                    self.imu_mode = "poll"
                    self.say("Streaming does not restart: switching to asking for each reading")
                    self.bot.poll_imu(8.0)
            except Exception as e:  # noqa: BLE001
                self.say(f"Could not reach the robot: {e}")
        elif was and not self.stale:
            self.kicks = 0
            self.say("Data from the robot again")
        for s in samples:
            y = np.array([s.yaw_deg, s.pitch_deg, s.roll_deg])
            if self.imu_log is not None:
                self.imu_log.write(f"{s.t:.4f},{y[0]:.2f},{y[1]:.2f},{y[2]:.2f}\n")
            if self.onset_t is None and s.t > self.busy_until:  # idle: let 0 follow slowly
                d = y - self.rest
                d[0] = (d[0] + 180) % 360 - 180
                self.rest = self.rest + 0.01 * d
            if self.onset_t is None and s.t > self.busy_until and len(self.buf_y) >= 3:
                ref = np.median(np.array(self.buf_y[-6:]), 0)
                d = y - ref
                d[0] = (d[0] + 180) % 360 - 180
                if np.abs(d).max() > TOUCH.ONSET_DEG:
                    self.onset_t = s.t
                    self.base = ref
            self.buf_t.append(s.t)
            self.buf_y.append(y)
        cut = now - 8.0
        while self.buf_t and self.buf_t[0] < cut:
            self.buf_t.pop(0), self.buf_y.pop(0)
        if self.onset_t is not None and now - self.onset_t >= TOUCH.WINDOW_S - TOUCH.PRE_S:
            x = TOUCH.encode(np.array(self.buf_t), np.array(self.buf_y), self.onset_t, base=self.base)
            self.onset_t = None
            self.busy_until = now + 0.6
            self.gesture(x)

    def gesture(self, x):
        with self.lock:
            kc = self.mb.kc_code(x)
            self.last_kc = np.flatnonzero(kc).tolist()
            self.last_x = x.round(3).tolist()
            if self.mode == "teach" and self.teach_slot is not None:
                slot = self.teach_slot
                t0 = time.perf_counter()
                self.mb.learn(x, slot)
                t_mb = (time.perf_counter() - t0) * 1e3
                t0 = time.perf_counter()
                self.mlp.learn(x, slot)
                t_mlp = (time.perf_counter() - t0) * 1e3
                self.taught[slot] = self.taught.get(slot, 0) + 1
                self.say(f"Learned '{TRICKS[slot][0]}' (example {self.taught[slot]}): "
                         f"fly brain {t_mb:.2f} ms, MLP {t_mlp:.1f} ms")
                self.mode, self.teach_slot = "play", None
                return
            fly, score = self.mb.predict(x)
            mlp, _ = self.mlp.predict(x)
            name = lambda s: TRICKS[s][0] if s is not None else "don't know"  # noqa: E731
            if self.mode == "quiz" and self.quiz_target is not None:
                tgt = self.quiz_target
                self.quiz["fly"][0] += fly == tgt
                self.quiz["mlp"][0] += mlp == tgt
                self.quiz["fly"][1] += 1
                self.quiz["mlp"][1] += 1
                self.say(f"Quiz '{name(tgt)}': fly brain said {name(fly)}"
                         f" {'OK' if fly == tgt else 'X'}, MLP said {name(mlp)} {'OK' if mlp == tgt else 'X'}")
                self.next_quiz()
            else:
                self.say(f"Fly brain: {name(fly)} (score {score:.2f}) | MLP: {name(mlp)}")
            act = fly
        if act is not None and not self.a.no_act:
            self.busy_until = float("inf")  # no new gesture until the trick is done
            threading.Thread(target=self.perform, args=(act,), daemon=True).start()

    def perform(self, slot):
        label, skill = TRICKS[slot]
        self.phase = f"doing: {label}"
        self.doing, self.doing_since = skill, time.monotonic()
        if self.sense == "ir":
            self.bot.pause_analog(True)
        try:
            if skill == "_wag":
                for ang in (30, -30, 30, -30):
                    self.bot.set_joint(P.JOINT_HEAD_PAN, ang)
                    time.sleep(0.35)
                self.bot.set_joint(P.JOINT_HEAD_PAN, 0)
            else:
                self.bot.skill(skill)
                time.sleep(1.8)
            self.bot.stand()
            self.doing, self.doing_since = "up", time.monotonic()
        finally:
            if self.sense == "ir":
                self.bot.drain_analog()
                self.bot.pause_analog(False)
                self.busy_until = time.monotonic() + 0.6
            else:  # the trick itself moved the IMU: let the robot settle first
                self.busy_until = time.monotonic() + 1.5
            self.phase = "ready"

    def _hand(self):
        if self.mock is None:
            return None
        if self.sense == "touch":
            now = self.mock.clock()
            on = self.mock.touch_fn is not None and 0.3 < now - self.mock.touch_t0 < 3.0
            return {"touch": bool(on)}
        d, side = self.mock.hand.state(self.mock.clock())
        return {"cm": round(d, 1), "side": round(side, 2)}

    def _imu(self):
        if not self.buf_y:
            return [0, 0, 0]
        d = self.buf_y[-1] - self.rest
        d[0] = (d[0] + 180) % 360 - 180
        return [round(float(v), 1) for v in d]

    def _trace_imu(self, n):
        if self.sense != "touch" or not self.buf_y:
            return []
        Y = np.array(self.buf_y[-n:]) - self.rest
        Y[:, 0] = (Y[:, 0] + 180) % 360 - 180
        return np.clip(Y / 30.0, -1, 1).round(3).T.tolist()

    def frame(self):
        with self.lock:
            n = 90
            return {
                "phase": self.phase,
                "mode": self.mode,
                "teach_slot": self.teach_slot,
                "tricks": [t[0] for t in TRICKS],
                "gestures": list(self.S.GESTURES),
                "sense": self.sense,
                "stale": self.stale,
                "rate_hz": round(self.rate_hz, 1),
                "voltage": self.voltage,
                "low_power": self.bot.low_power,
                "imu": self._imu(),
                "trace_imu": self._trace_imu(n),
                "taught": self.taught,
                "trace_l": [round(v, 3) for v in self.buf_l[-n:]],
                "trace_r": [round(v, 3) for v in self.buf_r[-n:]],
                "kc": self.last_kc,
                "n_kc": self.mb.n_kc,
                "variant": self.mb.variant,
                "quiz": self.quiz,
                "quiz_target": TRICKS[self.quiz_target][0] if self.mode == "quiz" and self.quiz_target is not None else None,
                "log": self.log,
                "mock": self.mock is not None,
                "doing": self.doing,
                "doing_t": round(time.monotonic() - self.doing_since, 2),
                "hand": self._hand(),
                "prox": [round(self.buf_l[-1], 3), round(self.buf_r[-1], 3)] if self.buf_l else [0, 0],
                "cost": {"fly_learn_ops": self.mb.k, "mlp_learn_macs": self.mlp.train_macs},
            }


def main(argv=None):
    a = build_parser().parse_args(argv)
    stop = threading.Event()

    def on_signal(*_):
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        signal.signal(signal.SIGTERM, signal.SIG_IGN)
        stop.set()

    prev = signal.signal(signal.SIGINT, on_signal), signal.signal(signal.SIGTERM, on_signal)
    try:
        MBPack.load()
    except FileNotFoundError:
        return fail(3, "mushroom-body pack missing: run `uv run python -m fly_tricks.build_pack`")

    status.state("connecting")
    mock = (TouchMock() if a.sense == "touch" else MockBittle()) if a.mock else None
    transport = MockTransport(mock) if a.mock else open_transport(port=a.port, ble=a.ble)
    bot = Bittle(transport)
    try:
        bot.connect(boot_timeout=0.5 if a.mock else 12.0)
    except (TransportError, BittleError) as e:
        try:
            transport.close()
        except Exception:  # noqa: BLE001, S110
            pass
        return fail(4, f"cannot connect: {e}")

    app = App(bot, mock, a)
    hub = FrameHub()
    page = resources.files("fly_tricks").joinpath("static/index.html").read_bytes()
    try:
        server = DashboardServer(hub, app.command, port=a.http_port, page=page).start()
    except OSError as e:
        bot.close()
        return fail(5, f"dashboard port {a.http_port} unavailable ({e})")
    print(f"fly-tricks: dashboard at {server.url}", flush=True)
    if a.open and not a.no_open:
        webbrowser.open(server.url)

    code = 0
    t0 = time.monotonic()
    try:
        status.ready(server.url)
        try:
            app.voltage = bot.read_voltage()
        except Exception:  # noqa: BLE001
            app.voltage = None
        print(f"fly-tricks: battery {app.voltage} V" if app.voltage else "fly-tricks: battery voltage unknown", flush=True)
        if not a.no_act:
            bot.stand()
        if a.sense == "touch":
            import os
            stamp = time.strftime("%Y%m%d-%H%M%S")
            d = os.path.join(a.log_dir, f"fly-tricks-{stamp}")
            os.makedirs(d, exist_ok=True)
            app.imu_log = open(os.path.join(d, "imu.csv"), "w", buffering=1)  # noqa: SIM115
            app.imu_log.write("t,yaw,pitch,roll\n")
            print(f"fly-tricks: logging raw IMU to {d}/imu.csv", flush=True)
            app.imu_mode = a.imu
            if a.imu == "stream":
                bot.stream_imu(True)
            else:
                bot.poll_imu(20.0)
        else:
            bot.poll_analog(app.pins, a.rate)
        app.calibrate(stop)
        app.say("Ready. Pick a trick and press Teach, then tilt, turn or rock the robot once." if a.sense == "touch" else "Ready. Pick a trick and press Teach, then do a gesture over the sensor.")
        status.state("running")
        last_pub = 0.0
        while not stop.is_set():
            if a.duration is not None and time.monotonic() - t0 >= a.duration:
                break
            app.tick()
            if time.monotonic() - last_pub > 0.05:
                hub.publish(app.frame())
                last_pub = time.monotonic()
            stop.wait(0.02)
    except Exception as e:  # noqa: BLE001
        status.failed(f"error: {e}")
        print(f"fly-tricks: error: {e!r}; resting the robot", file=sys.stderr)
        code = 1
    finally:
        try:
            bot.stop_poll_analog()
            bot.stop_poll_imu()
            if a.sense == "touch" and a.imu == "stream" and bot.connected:
                bot.stream_imu(False)
        except Exception:  # noqa: BLE001, S110
            pass
        bot.close()
        server.stop()
        signal.signal(signal.SIGINT, prev[0])
        signal.signal(signal.SIGTERM, prev[1])
    print("fly-tricks: done, robot resting")
    return code


if __name__ == "__main__":
    sys.exit(main())
