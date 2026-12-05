"""Benchmark: does the mushroom-body circuit classify better than its controls and a baseline?

For each difficulty regime we draw per-colour "signatures", teach every classifier the same
``shots`` noisy examples per colour, then score classification accuracy on fresh noisy
observations. Averaged over seeds. The regimes vary how hard telling the colours apart is:

* **easy**  -- few colours, well separated, low noise (the live demo's setting).
* **medium**-- more colours, some correlation, more noise.
* **hard**  -- many correlated colours, high noise (where decorrelation should help, or not).

The honest expectation (``docs/models.md``): on easy low-dimensional colour the fly circuit
does NOT beat a simple centroid baseline, and the evidence that connectome structure helps a
reservoir is mixed. The point of the table is to MEASURE it, per the hackathon rules.

Classifiers compared:

* ``mushroom``  -- the fly circuit (sparse random KC expansion + APL winner-take-all).
* ``no-apl``    -- control: same expansion, APL off (dense KC code).
* ``prototype`` -- standard baseline: nearest class centroid on the raw input.
* ``nn``        -- standard baseline: 1-NN on the raw input.
"""

from __future__ import annotations

import numpy as np

from .mushroom import make_baseline

CLASSIFIERS = ("mushroom", "no-apl", "prototype", "nn")

REGIMES = {
    #           n_classes  n_pn  noise  corr
    "easy":    (2,         12,   0.15,  0.0),
    "medium":  (4,         18,   0.25,  0.4),
    "hard":    (6,         24,   0.35,  0.6),
}


def _make_world(n_classes, n_pn, corr, rng):
    base = rng.random(n_pn)
    sig = np.array([corr * base + (1 - corr) * rng.random(n_pn) for _ in range(n_classes)])
    return sig


def _accuracy(clf_name, sig, noise, shots, n_test, rng):
    n_classes, n_pn = sig.shape
    clf = make_baseline(clf_name, n_pn, n_classes, seed=int(rng.integers(1 << 30))) \
        if clf_name in ("mushroom", "no-apl") else make_baseline(clf_name, n_pn, n_classes)

    def obs(c):
        return np.maximum(sig[c] + rng.normal(0, noise, n_pn), 0.0)

    if clf_name == "no-apl":
        clf.calibrate_apl_off([obs(c) for c in range(n_classes) for _ in range(30)])
    for c in range(n_classes):
        for _ in range(shots):
            clf.learn(obs(c), c)
    hits = sum(clf.predict(obs(c))[0] == c for c in range(n_classes) for _ in range(n_test))
    return hits / (n_classes * n_test)


def run(shots_list=(1, 5), seeds=12, n_test=120) -> dict:
    """Return {regime: {shots: {classifier: mean_accuracy}}}."""
    out: dict = {}
    for regime, (n_classes, n_pn, noise, corr) in REGIMES.items():
        out[regime] = {}
        for shots in shots_list:
            acc = {name: [] for name in CLASSIFIERS}
            for s in range(seeds):
                rng = np.random.default_rng(1000 * s + shots)
                sig = _make_world(n_classes, n_pn, corr, rng)
                for name in CLASSIFIERS:
                    acc[name].append(_accuracy(name, sig, noise, shots, n_test, rng))
            out[regime][shots] = {name: float(np.mean(v)) for name, v in acc.items()}
    return out


def format_table(results: dict) -> str:
    """A text table: rows = regime x shots, columns = classifier accuracy."""
    header = f"{'regime':8s} {'shots':>5s} | " + " ".join(f"{c:>10s}" for c in CLASSIFIERS)
    lines = [header, "-" * len(header)]
    for regime, by_shots in results.items():
        for shots, accs in by_shots.items():
            best = max(accs.values())
            cells = []
            for c in CLASSIFIERS:
                v = accs[c]
                cells.append(f"{v:>9.1%}{'*' if abs(v - best) < 1e-9 else ' '}")
            lines.append(f"{regime:8s} {shots:>5d} | " + " ".join(cells))
    lines.append("")
    lines.append("* = best in row. 'mushroom' is the fly circuit; 'no-apl' its control; "
                 "'prototype'/'nn' standard baselines.")
    return "\n".join(lines)


if __name__ == "__main__":
    print(format_table(run()))
