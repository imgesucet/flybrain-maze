"""Chase benchmark: does the fly pursuit connectome drive the dog to a red can better than
shuffled-wiring controls and standard baselines?

A compact 2D arena. The dog starts at the origin facing +x; a can sits somewhere in front. Each
frame the camera reports the can's BEARING relative to the dog's heading (with noise, delay and
a field of view, as the real camera does). A steering model turns that bearing into a turn
command; the dog also walks forward whenever the can is roughly ahead and still far. The run
ends when the dog reaches the can (within CATCH_RADIUS) or TIME_LIMIT elapses.

Models compared (all steer from the same bearing):

* ``connectome``  -- the 265-neuron FlyWire pursuit circuit (LC10a->AOTU->DNa02).
* ``rewired``     -- CONTROL: same neurons, same degrees, wiring shuffled.
* ``random``      -- CONTROL: same size/density/sign ratio, random wiring.
* ``proportional``-- BASELINE: turn = k * bearing (one tuned gain).
* ``bang-bang``   -- BASELINE: full turn toward the can outside a dead zone.

Metrics per model (mean over many start layouts x seeds):

* ``reach_rate``    -- fraction of runs that reach the can before the time limit.
* ``time_s``        -- mean time to reach it (reached runs only).
* ``path_efficiency``-- straight-line distance / path length (1.0 = perfect bee-line).
* ``in_view``       -- fraction of frames the can was within the field of view.
* ``mean_bearing``  -- mean |bearing error| in degrees while chasing.

The honest expectation (docs/models.md): the connectome should clearly beat the rewired/random
controls (the wiring matters), and be in the same ballpark as the tuned baselines.
"""

from __future__ import annotations

import math

import numpy as np

from .pursuit import BangBangSteer, ProportionalSteer, PursuitCircuit

MODELS = ("connectome", "rewired", "random", "proportional", "bang-bang")

ARENA = 3.0          # metres; cans start within this range
CATCH_RADIUS = 0.25  # m; "reached the can"
WALK_SPEED = 0.18    # m/s forward (Bittle is slow)
TIME_LIMIT = 25.0    # s
DT = 1.0 / 15.0      # s per camera frame (~15 Hz)
FOV = math.radians(30.0)   # half field of view
TURN_LIMIT = math.radians(90.0)  # rad/s
WALK_GATE = math.radians(35.0)   # only walk forward when the can is within this of dead ahead


def _make_model(name: str, seed: int):
    if name in ("connectome", "rewired", "random"):
        return PursuitCircuit.from_pack("pursuit", variant=name, seed=seed)
    if name == "proportional":
        return ProportionalSteer()
    if name == "bang-bang":
        return BangBangSteer()
    raise ValueError(name)


def _wrap(a: float) -> float:
    return (a + math.pi) % (2 * math.pi) - math.pi


def _run_once(name: str, can_xy, seed: int) -> dict:
    model = _make_model(name, seed)
    rng = np.random.default_rng(seed + 7919)
    dog = np.array([0.0, 0.0])
    heading = 0.0
    path_len = 0.0
    start_dist = float(np.hypot(*can_xy))
    frames = in_view = 0
    bearing_acc = 0.0
    reached = False
    t = 0.0
    while t < TIME_LIMIT:
        rel = can_xy - dog
        dist = float(np.hypot(*rel))
        if dist <= CATCH_RADIUS:
            reached = True
            break
        true_bearing = _wrap(math.atan2(rel[1], rel[0]) - heading)
        seen = abs(true_bearing) <= FOV
        frames += 1
        in_view += int(seen)
        bearing_acc += abs(true_bearing)
        # camera: bearing with noise when in view, else "no target"
        meas = (true_bearing + math.radians(2.0) * rng.standard_normal()) if seen else None
        out = model.step(meas, DT)
        turn = max(-TURN_LIMIT, min(TURN_LIMIT, out.turn))
        heading = _wrap(heading + turn * DT)
        # walk forward only when the can is roughly ahead (and seen)
        if seen and abs(true_bearing) < WALK_GATE:
            step = WALK_SPEED * DT
            nxt = dog + step * np.array([math.cos(heading), math.sin(heading)])
            path_len += float(np.hypot(*(nxt - dog)))
            dog = nxt
        t += DT
    return {
        "reached": reached,
        "time_s": t if reached else None,
        "path_eff": min(1.0, max(0.0, start_dist - CATCH_RADIUS) / path_len)
        if (reached and path_len > 0) else 0.0,
        "in_view": in_view / frames if frames else 0.0,
        "mean_bearing_deg": math.degrees(bearing_acc / frames) if frames else 0.0,
    }


def _direction_accuracy(name: str, seed: int) -> dict:
    """Open-loop 'does it find the target?' test. Present the can at a grid of bearings across
    the field of view, hold it for a short settle, and check the turn command points TOWARD it
    (sign match). Returns overall accuracy and, separately, for targets to the LEFT and RIGHT.
    Shuffled wiring should fall toward chance (~50%)."""
    model = _make_model(name, seed)
    bearings = [b for b in np.linspace(-FOV, FOV, 25) if abs(b) > math.radians(2)]
    correct = left_ok = right_ok = left_n = right_n = 0
    for b in bearings:
        if hasattr(model, "reset"):
            model.reset()
        out = None
        for _ in range(8):  # ~0.5 s settle at this bearing
            out = model.step(float(b), DT)
        hit = (out.turn > 0) == (b > 0) and abs(out.turn) > 1e-6  # turn toward the target
        correct += int(hit)
        if b > 0:
            left_n += 1; left_ok += int(hit)
        else:
            right_n += 1; right_ok += int(hit)
    return {
        "accuracy": correct / len(bearings),
        "left": left_ok / max(left_n, 1),
        "right": right_ok / max(right_n, 1),
    }


def _layouts(n: int, rng):
    """n start positions for the can: a spread of distances and bearings in front of the dog."""
    out = []
    for _ in range(n):
        d = rng.uniform(1.0, ARENA)
        b = rng.uniform(math.radians(-70), math.radians(70))  # can may start off to the side
        out.append(np.array([d * math.cos(b), d * math.sin(b)]))
    return out


def run(layouts: int = 24, seeds: int = 3) -> dict:
    """Return {model: {metric: value}} averaged over layouts x seeds."""
    rng = np.random.default_rng(0)
    cans = _layouts(layouts, rng)
    results: dict = {}
    for name in MODELS:
        runs = [_run_once(name, can, s) for can in cans for s in range(seeds)]
        reached = [r for r in runs if r["reached"]]
        acc = [_direction_accuracy(name, s) for s in range(seeds)]
        results[name] = {
            "find_accuracy": float(np.mean([a["accuracy"] for a in acc])),
            "reach_rate": len(reached) / len(runs),
            "time_s": float(np.mean([r["time_s"] for r in reached])) if reached else float("nan"),
            "path_efficiency": float(np.mean([r["path_eff"] for r in reached])) if reached else 0.0,
            "in_view": float(np.mean([r["in_view"] for r in runs])),
            "mean_bearing_deg": float(np.mean([r["mean_bearing_deg"] for r in runs])),
        }
    return results


METRIC_LABELS = {
    "find_accuracy": ("find-target accuracy", "%", True),
    "reach_rate": ("reached the can", "%", True),
    "time_s": ("mean time (s)", "s", False),
    "path_efficiency": ("path efficiency", "%", True),
    "in_view": ("can in view", "%", True),
    "mean_bearing_deg": ("mean |bearing|", "deg", False),
}


def format_table(results: dict) -> str:
    cols = list(METRIC_LABELS)
    head = f"{'model':14s} | " + " ".join(f"{METRIC_LABELS[c][0]:>16s}" for c in cols)
    lines = [head, "-" * len(head)]
    for name in MODELS:
        r = results[name]
        cells = []
        for c in cols:
            v = r[c]
            if c in ("find_accuracy", "reach_rate", "path_efficiency", "in_view"):
                cells.append(f"{v*100:>15.0f}%")
            elif c == "time_s":
                cells.append(f"{v:>16.1f}" if not math.isnan(v) else f"{'--':>16s}")
            else:
                cells.append(f"{v:>16.1f}")
        lines.append(f"{name:14s} | " + " ".join(cells))
    return "\n".join(lines)


if __name__ == "__main__":
    print(format_table(run()))
