"""Hand gestures over the Bittle's double infrared sensor, simulated, and turned into one
fixed-length input vector (the "odour" the mushroom body sees).

Sensor model: the kit's (flybrain_models.escape_tasks.sensor_raw): ~3400 raw with nothing in
range, ~0 with a hand at 5 cm, graded between 5 and 12 cm, Gaussian noise. Two channels,
left and right, a few cm apart; a hand on one side is 1.5-4 cm further from the other channel.

A gesture is a hand distance profile per channel over a ~2 s window. Every sample is drawn with
random speed, depth, timing, lateral offset, sample rate (12 Hz Bluetooth or 28 Hz USB) and
noise, so two examples of one gesture are never the same, and a "person" (seed) has their own
style (speed and depth bias), which is what one-shot learning has to cope with.
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from flybrain_models.escape import raw_to_proximity
from flybrain_models.escape_tasks import sensor_raw

GESTURES = (
    "swipe_lr",  # hand passes the left channel, then the right
    "swipe_rl",
    "tap",  # quick in and out, both channels
    "double_tap",
    "hold",  # comes in and stays
    "poke_left",  # only the left channel
    "poke_right",
)
FAR = 0.30  # m, hand out of range
WINDOW_S = 1.8  # length of the gesture window the encoder sees
PRE_S = 0.15  # window starts this long before the onset
N_BINS = 12  # time bins per channel


@dataclass
class Gesture:
    name: str
    t: np.ndarray
    prox_l: np.ndarray
    prox_r: np.ndarray


def _dip(t, t0, dur, depth, sharp=8.0):
    """Hand distance: comes in to ``depth`` at t0, leaves after ``dur`` (smooth edges)."""
    rise = 1 / (1 + np.exp(-(t - t0) * sharp / max(dur, 0.05) * 4))
    fall = 1 / (1 + np.exp((t - t0 - dur) * sharp / max(dur, 0.05) * 4))
    return FAR - (FAR - depth) * rise * fall


def make(name: str, rng: np.random.Generator, style: dict | None = None,
         rate_hz: float | None = None, noise_sd: float | None = None) -> Gesture:
    st = style or {}
    speed = st.get("speed", 1.0) * rng.uniform(0.75, 1.3)  # >1 = faster
    depth = np.clip(st.get("depth", 0.06) + rng.normal(0, 0.008), 0.035, 0.095)
    rate = rate_hz or rng.choice([12.0, 28.0])
    sd = noise_sd if noise_sd is not None else rng.choice([25.0, 50.0])
    dur = 2.4
    n = int(dur * rate)
    t = np.sort(rng.uniform(0, dur, n)) if rng.random() < 0.3 else np.linspace(0, dur, n)
    t0 = 0.4 + rng.uniform(-0.05, 0.1)
    off = rng.uniform(0.02, 0.045)  # extra distance to the far channel for a lateral hand
    if name in ("swipe_lr", "swipe_rl"):
        pass_dur = 0.35 / speed
        lag = rng.uniform(0.12, 0.25) / speed
        a = _dip(t, t0, pass_dur, depth)
        b = _dip(t, t0 + lag, pass_dur, depth + rng.uniform(-0.005, 0.01))
        d_l, d_r = (a, b) if name == "swipe_lr" else (b, a)
    elif name in ("tap", "double_tap"):
        tap = 0.22 / speed
        d = _dip(t, t0, tap, depth, sharp=10)
        if name == "double_tap":
            gap = rng.uniform(0.18, 0.32) / speed
            d = np.minimum(d, _dip(t, t0 + tap + gap, tap, depth + rng.normal(0, 0.004), sharp=10))
        skew = rng.uniform(-0.006, 0.006)
        d_l, d_r = d + max(skew, 0), d + max(-skew, 0)
    elif name == "hold":
        d = _dip(t, t0, rng.uniform(1.0, 1.4), depth, sharp=4)
        skew = rng.uniform(-0.006, 0.006)
        d_l, d_r = d + max(skew, 0), d + max(-skew, 0)
    elif name in ("poke_left", "poke_right"):
        d = _dip(t, t0, rng.uniform(0.35, 0.6) / speed, depth, sharp=8)
        far = d + off + 0.05
        d_l, d_r = (d, far) if name == "poke_left" else (far, d)
    else:
        raise ValueError(name)
    raw_l = sensor_raw(d_l, rng, sd)
    raw_r = sensor_raw(d_r, rng, sd)
    pl = np.array([raw_to_proximity(x) for x in raw_l])
    pr = np.array([raw_to_proximity(x) for x in raw_r])
    return Gesture(name, t, pl, pr)


def onset(t: np.ndarray, pl: np.ndarray, pr: np.ndarray, thr: float = 0.08) -> float | None:
    above = np.flatnonzero(np.maximum(pl, pr) > thr)
    return float(t[above[0]]) if len(above) else None


def encode(t: np.ndarray, pl: np.ndarray, pr: np.ndarray, t_on: float | None = None) -> np.ndarray:
    """Gesture window -> input vector of 4 * N_BINS = 48 values in [0, 1]:
    left and right proximity, and left and right rise rate, each binned over the window.
    48 inputs: one per olfactory glomerulus channel of the mushroom body model."""
    if t_on is None:
        t_on = onset(t, pl, pr)
    if t_on is None:
        return np.zeros(4 * N_BINS)
    edges = np.linspace(t_on - PRE_S, t_on - PRE_S + WINDOW_S, N_BINS + 1)
    grid = np.linspace(edges[0], edges[-1], N_BINS * 8)
    gl = np.interp(grid, t, pl, left=0, right=0)
    gr = np.interp(grid, t, pr, left=0, right=0)
    dl = np.clip(np.gradient(gl, grid) / 6.0, 0, 1)
    dr = np.clip(np.gradient(gr, grid) / 6.0, 0, 1)
    out = [x.reshape(N_BINS, 8).mean(1) for x in (gl, gr, dl, dr)]
    return np.concatenate(out)


def encode_gesture(g: Gesture) -> np.ndarray:
    return encode(g.t, g.prox_l, g.prox_r)


def person_style(rng: np.random.Generator) -> dict:
    return {"speed": rng.uniform(0.7, 1.4), "depth": rng.uniform(0.045, 0.08)}


def dataset(n_per_class: int, seed: int, style: dict | None = None, names=GESTURES):
    rng = np.random.default_rng(seed)
    X, y = [], []
    for c, name in enumerate(names):
        for _ in range(n_per_class):
            X.append(encode_gesture(make(name, rng, style)))
            y.append(c)
    return np.array(X), np.array(y)
