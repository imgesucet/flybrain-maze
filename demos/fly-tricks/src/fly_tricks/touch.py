"""Touch gestures: you handle the standing dog, its IMU (yaw, pitch, roll) feels it.

Seven gestures, each gentle and about 1-2 s long:
  tilt_left / tilt_right   roll the body 12-25 deg to one side and let go
  nose_down / nose_up      press the head down / lift the front 10-20 deg
  turn_left / turn_right   rotate the dog on the floor 25-50 deg and back
  rock                     rock it side to side two or three times

Simulated with random amplitude, speed, hold time, timing, IMU rate (5 Hz is the firmware's
print limit; ~18 Hz polled over USB on B10_250330) and noise; each "person" has a style.

Encoding (48 values, one per input channel of the mushroom body): the window starts 0.3 s before
the onset and lasts 2.4 s, cut in 8 bins; for roll, pitch and yaw (relative to the pose before
the onset, divided by 30 deg) the positive and negative parts go to separate channels
(6 channels x 8 bins), like ON and OFF cells.
"""

from __future__ import annotations

import numpy as np

GESTURES = ("tilt_left", "tilt_right", "nose_down", "nose_up", "turn_left", "turn_right", "rock")
PRE_S = 0.3
WINDOW_S = 2.4
N_BINS = 8
SCALE_DEG = 30.0
ONSET_DEG = 6.0
AXES = ("yaw", "pitch", "roll")


def _bump(t, t0, rise, hold, fall):
    """0 -> 1 -> 0 with cosine ramps."""
    y = np.zeros_like(t)
    a = (t >= t0) & (t < t0 + rise)
    y[a] = 0.5 - 0.5 * np.cos(np.pi * (t[a] - t0) / rise)
    b = (t >= t0 + rise) & (t < t0 + rise + hold)
    y[b] = 1.0
    c = (t >= t0 + rise + hold) & (t < t0 + rise + hold + fall)
    y[c] = 0.5 + 0.5 * np.cos(np.pi * (t[c] - t0 - rise - hold) / fall)
    return y


def profile(name: str, t: np.ndarray, rng: np.random.Generator, style: dict | None = None):
    """(n, 3) yaw, pitch, roll in degrees for one gesture starting at about 0.5 s."""
    st = style or {}
    amp = st.get("amp", 1.0) * rng.uniform(0.75, 1.3)
    sp = st.get("speed", 1.0) * rng.uniform(0.75, 1.3)
    t0 = 0.5 + rng.uniform(-0.05, 0.1)
    rise, hold, fall = rng.uniform(0.25, 0.45) / sp, rng.uniform(0.2, 0.7) / sp, rng.uniform(0.25, 0.5) / sp
    b = _bump(t, t0, rise, hold, fall)
    Y = np.zeros((len(t), 3))
    if name in ("tilt_left", "tilt_right"):
        Y[:, 2] = (1 if name == "tilt_left" else -1) * 18 * amp * b
        Y[:, 1] = rng.normal(0, 2) * b  # a little pitch leaks in
    elif name in ("nose_down", "nose_up"):
        Y[:, 1] = (-1 if name == "nose_down" else 1) * 15 * amp * b
        Y[:, 2] = rng.normal(0, 2) * b
    elif name in ("turn_left", "turn_right"):
        Y[:, 0] = (1 if name == "turn_left" else -1) * 38 * amp * b
        Y[:, 2] = rng.normal(0, 1.5) * b
    elif name == "rock":
        period = rng.uniform(0.45, 0.7) / sp
        n = rng.integers(2, 4)
        tt = t - t0
        env = (tt >= 0) & (tt <= n * period)
        Y[:, 2] = np.where(env, 14 * amp * np.sin(2 * np.pi * tt / period), 0.0)
    else:
        raise ValueError(name)
    return Y


def make(name, rng, style=None, rate_hz=None, noise_deg=None):
    rate = rate_hz or rng.choice([5.0, 12.0, 18.0])
    dur = 3.4
    t = np.sort(rng.uniform(0, dur, int(dur * rate))) if rng.random() < 0.3 else np.arange(0, dur, 1 / rate)
    Y = profile(name, t, rng, style)
    sd = noise_deg if noise_deg is not None else rng.uniform(0.2, 0.8)
    Y = Y + rng.normal(0, sd, Y.shape) + rng.normal(0, 1.5, 3)  # noise + a resting offset
    return t, Y


def onset(t, Y, base=None):
    base = Y[: max(1, min(3, len(Y)))].mean(0) if base is None else base
    dev = np.abs(Y - base).max(1)
    i = np.flatnonzero(dev > ONSET_DEG)
    return float(t[i[0]]) if len(i) else None


def encode(t, Y, t_on=None, base=None):
    """(t, Y[n,3] yaw/pitch/roll deg) -> 48 values in [0, 1]."""
    t = np.asarray(t, float)
    Y = np.asarray(Y, float)
    if t_on is None:
        t_on = onset(t, Y, base)
    if t_on is None or len(t) < 2:
        return np.zeros(6 * N_BINS)
    pre = t < t_on - 0.05
    if base is None:
        base = Y[pre][-5:].mean(0) if pre.any() else Y[0]
    rel = Y - base
    rel[:, 0] = (rel[:, 0] + 180) % 360 - 180  # yaw wraps
    lo = t_on - PRE_S
    grid = np.linspace(lo, lo + WINDOW_S, N_BINS * 6)
    out = []
    for k in range(3):
        g = np.interp(grid, t, rel[:, k], left=0.0, right=rel[-1, k]) / SCALE_DEG
        g = g.reshape(N_BINS, 6).mean(1)
        out += [np.clip(g, 0, 1), np.clip(-g, 0, 1)]
    return np.concatenate(out)


def encode_gesture(g):
    t, Y = g
    return encode(t, Y)


def person_style(rng):
    return {"amp": rng.uniform(0.7, 1.3), "speed": rng.uniform(0.7, 1.4)}


def dataset(n_per_class, seed, style=None, names=GESTURES):
    rng = np.random.default_rng(seed)
    X, y = [], []
    for c, name in enumerate(names):
        for _ in range(n_per_class):
            X.append(encode_gesture(make(name, rng, style)))
            y.append(c)
    return np.array(X), np.array(y)
