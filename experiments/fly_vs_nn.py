"""Fly brain vs standard neural networks on the escape reflex.

Same task, same sensor input, same scoring as the starter kit's escape benchmark
(flybrain_models.escape_tasks). We add the "normal network" baselines the kit lacks:

  * GRU (16 hidden units), trained by backprop
  * MLP on a sliding window of the last 6 readings (32 hidden units), trained by backprop

and ask four questions:

  1. Accuracy:      hit rate, false alarms / min, reaction time on the held-out benchmark
  2. Data hunger:   how many labelled training episodes each model needs
  3. Robustness:    the benchmark has a noisy sensor (80 vs 25 raw sd) never seen in training
  4. Cost:          trained parameters, multiply-adds per sensor reading, bytes on the chip

The fly circuit (351 neurons, 2212 synapses from FlyWire v783) has 11 fitted global scalars;
every synapse weight comes from the connectome. Controls: the same circuit rewired
(degree-preserving shuffle) and a random graph of the same size, with the same 11 scalars.

Run:  uv run --with torch python experiments/fly_vs_nn.py [--quick]
Writes experiments/results/fly_vs_nn.json and prints a table.
"""

from __future__ import annotations

import argparse
import json
import math
import time
from pathlib import Path

import numpy as np
import torch
from torch import nn

from flybrain_models.escape import (
    REFRACTORY_S,
    V_REF,
    EscapeCircuit,
    LoomingRateThreshold,
    ProximityThreshold,
    _side,
    _Trigger,
    raw_to_proximity,
)
from flybrain_models.escape_fit import loss_of, summarize
from flybrain_models.escape_tasks import (
    benchmark_set,
    episode_set,
    run_episode,
    score_episode,
    training_set,
)

OUT = Path(__file__).parent / "results"
POS_WINDOW = 0.25  # s after t_gt labelled "escape now"
WIN = 6  # MLP window
torch.set_num_threads(4)


# ---- features (the same derived inputs the circuit gets: proximity and its rise rate) ----
def features(ep) -> np.ndarray:
    pl = np.array([raw_to_proximity(r) for r in ep.raw_l])
    pr = np.array([raw_to_proximity(r) for r in ep.raw_r])
    dt = np.diff(ep.t, prepend=ep.t[0])
    safe = np.where(dt > 0, dt, 1.0)
    vl = np.where(dt > 0, np.maximum(0, np.diff(pl, prepend=pl[0]) / safe), 0) / V_REF
    vr = np.where(dt > 0, np.maximum(0, np.diff(pr, prepend=pr[0]) / safe), 0) / V_REF
    return np.stack([pl, pr, np.clip(vl, 0, 5), np.clip(vr, 0, 5), dt * 10], 1).astype(np.float32)


def labels(ep) -> tuple[np.ndarray, np.ndarray]:
    y = np.zeros(len(ep.t), np.float32)
    m = np.ones(len(ep.t), np.float32)
    if ep.threat is None:
        m[:] = 0
    elif ep.threat and ep.t_gt is not None:
        y[(ep.t >= ep.t_gt) & (ep.t <= ep.t_gt + POS_WINDOW)] = 1
        # after the positive window the escape already happened: don't care
        m[ep.t > ep.t_gt + POS_WINDOW] = 0
    return y, m


class GRUNet(nn.Module):
    def __init__(self, h=16):
        super().__init__()
        self.rnn = nn.GRU(5, h, batch_first=True)
        self.out = nn.Linear(h, 1)

    def forward(self, x):
        return self.out(self.rnn(x)[0]).squeeze(-1)

    def macs_per_step(self):
        h = self.rnn.hidden_size
        return 3 * (5 * h + h * h) + h


class WindowMLP(nn.Module):
    def __init__(self, h=32):
        super().__init__()
        self.net = nn.Sequential(nn.Linear(5 * WIN, h), nn.ReLU(), nn.Linear(h, h), nn.ReLU(), nn.Linear(h, 1))

    def forward(self, x):  # x: (B, T, 5) -> causal windows
        pad = torch.cat([x[:, :1].expand(-1, WIN - 1, -1), x], 1)
        w = pad.unfold(1, WIN, 1)  # (B, T, 5, WIN)
        return self.net(w.flatten(2)).squeeze(-1)

    def macs_per_step(self):
        return sum(m.in_features * m.out_features for m in self.net if isinstance(m, nn.Linear))


def n_params(m):
    return sum(p.numel() for p in m.parameters())


def pad_batch(eps):
    T = max(len(e.t) for e in eps)
    X = np.zeros((len(eps), T, 5), np.float32)
    Y = np.zeros((len(eps), T), np.float32)
    M = np.zeros((len(eps), T), np.float32)
    for i, e in enumerate(eps):
        n = len(e.t)
        X[i, :n] = features(e)
        Y[i, :n], M[i, :n] = labels(e)
    return torch.tensor(X), torch.tensor(Y), torch.tensor(M)


def train(kind, eps, seed, epochs):
    torch.manual_seed(seed)
    net = GRUNet() if kind == "gru" else WindowMLP()
    X, Y, M = pad_batch(eps)
    pos = float((Y * M).sum())
    neg = float(((1 - Y) * M).sum())
    w_pos = neg / max(pos, 1.0)
    opt = torch.optim.Adam(net.parameters(), lr=1e-2)
    for _ in range(epochs):
        opt.zero_grad()
        logit = net(X)
        loss = nn.functional.binary_cross_entropy_with_logits(
            logit, Y, weight=M * (1 + (w_pos - 1) * Y), reduction="sum"
        ) / M.sum()
        loss.backward()
        opt.step()
    return net


def probs(net, ep):
    with torch.no_grad():
        return torch.sigmoid(net(torch.tensor(features(ep))[None]))[0].numpy()


def evaluate_probs(eps, P, threshold):
    scores = []
    for ep, p in zip(eps, P, strict=True):
        trig = _Trigger(threshold, REFRACTORY_S)
        prev, tt, ss = 0.0, [], []
        for i, ti in enumerate(ep.t):
            if trig(p[i], ti - prev):
                tt.append(float(ti))
                ss.append(_side(raw_to_proximity(ep.raw_l[i]), raw_to_proximity(ep.raw_r[i])))
            prev = ti
        s = score_episode(ep, {"triggers": tt, "sides": ss, "sides_gf": ss})
        s["lateral"] = ep.kind == "approach" and ep.side != 0
        s["noise"] = ep.meta.get("noise")
        scores.append(s)
    return scores


def split(scores):
    out = {"all": summarize(scores)}
    for nz in ("normal", "noisy"):
        out[nz] = summarize([s for s in scores if s["noise"] == nz])
    return out


def fit_nn(kind, train_eps, seed, epochs):
    net = train(kind, train_eps, seed, epochs)
    P = [probs(net, e) for e in train_eps]
    best = min(
        np.linspace(0.3, 0.95, 14),
        key=lambda th: loss_of(summarize(evaluate_probs(train_eps, P, th))),
    )
    return net, float(best)


def eval_nn(net, th, bench):
    return split(evaluate_probs(bench, [probs(net, e) for e in bench], th))


def eval_model(model, bench):
    scores = []
    for ep in bench:
        s = score_episode(ep, run_episode(model, ep))
        s["lateral"] = ep.kind == "approach" and ep.side != 0
        s["noise"] = ep.meta.get("noise")
        scores.append(s)
    return split(scores)


def step_time_us(fn, n=2000):
    t0 = time.perf_counter()
    for _ in range(n):
        fn()
    return 1e6 * (time.perf_counter() - t0) / n


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("--quick", action="store_true")
    a = ap.parse_args(argv)
    OUT.mkdir(exist_ok=True)
    bench = benchmark_set()
    if a.quick:
        bench = bench[::4]
    train66 = training_set()
    big = train66 + episode_set(seed=3003, reps=3, speeds=(0.15, 0.3, 0.45, 0.6, 0.9, 1.2), noises=("normal",))
    seeds = [0, 1] if a.quick else [0, 1, 2]
    epochs = 150 if a.quick else 400
    res = {"bench_episodes": len(bench), "models": {}, "data_curve": {}}

    # --- fly circuit and its controls (no training beyond the kit's 11 scalars) ---
    circ = EscapeCircuit.from_pack()
    res["models"]["fly_connectome"] = {
        "scores": eval_model(circ, bench),
        "trained_params": circ.n_params_fitted,
        "fixed_connectome_weights": circ.n_synapse_weights,
        "macs_per_step": circ.n_synapse_weights * math.ceil(0.036 / 0.01),  # ~3 substeps at 28 Hz
        "train_episodes": len(train66),
        "us_per_step_laptop": step_time_us(lambda: circ.step(0.2, 0.1, 0.036)),
    }
    for var, s in (("rewired", 0), ("random", 0)):
        m = EscapeCircuit.from_pack(variant=var, seed=s)
        res["models"][f"fly_{var}"] = {"scores": eval_model(m, bench), "trained_params": 11}
    for name, cls in (("prox_threshold", ProximityThreshold), ("looming_threshold", LoomingRateThreshold)):
        res["models"][name] = {"scores": eval_model(cls(), bench), "trained_params": 1, "macs_per_step": 2}
    print("fly done", flush=True)

    # --- standard networks, full training set and the bigger one ---
    for kind in ("gru", "mlp"):
        for tag, eps in (("66", train66), ("big", big)):
            runs = []
            for sd in seeds:
                net, th = fit_nn(kind, eps, sd, epochs)
                runs.append(eval_nn(net, th, bench))
            res["models"][f"{kind}_{tag}"] = {
                "scores": _mean_runs(runs),
                "seeds": len(seeds),
                "trained_params": n_params(net),
                "macs_per_step": net.macs_per_step(),
                "train_episodes": len(eps),
            }
            print(kind, tag, res["models"][f"{kind}_{tag}"]["scores"]["all"], flush=True)

    # --- data curve: train on N episodes (stratified random subsets) ---
    rng = np.random.default_rng(0)
    for kind in ("gru", "mlp"):
        curve = {}
        for n in (4, 8, 16, 33, 66):
            runs = []
            for sd in seeds:
                idx = rng.choice(len(train66), n, replace=False)
                net, th = fit_nn(kind, [train66[i] for i in idx], sd, epochs)
                runs.append(eval_nn(net, th, bench))
            curve[n] = _mean_runs(runs)
            print(kind, n, curve[n]["all"], flush=True)
        res["data_curve"][kind] = curve

    (OUT / "fly_vs_nn.json").write_text(json.dumps(res, indent=1, default=float))
    print_table(res)


def _mean_runs(runs):
    out = {}
    for k in runs[0]:
        out[k] = {m: float(np.nanmean([r[k][m] for r in runs])) for m in runs[0][k]}
    return out


def print_table(res):
    print(f"\nheld-out benchmark: {res['bench_episodes']} episodes (half with a noisier sensor never seen in training)")
    print(f"{'model':20s} {'hit':>6s} {'FA/min':>7s} {'ms':>6s} {'noisy hit':>9s} {'noisy FA':>9s} {'params':>7s} {'MACs':>7s}")
    for k, v in res["models"].items():
        s = v["scores"]
        print(
            f"{k:20s} {s['all']['hit_rate']:6.2f} {s['all']['fa_per_min']:7.2f} {s['all']['latency_ms']:6.0f}"
            f" {s['noisy']['hit_rate']:9.2f} {s['noisy']['fa_per_min']:9.2f}"
            f" {v.get('trained_params', '-')!s:>7s} {v.get('macs_per_step', '-')!s:>7s}"
        )
    for kind, c in res["data_curve"].items():
        print(kind, "data curve:", {n: round(v["all"]["hit_rate"], 2) for n, v in c.items()})


if __name__ == "__main__":
    main()
