"""Mushroom body (MB) one-shot learner wired from the FlyWire connectome.

Fly anatomy -> model:

  projection neurons (PNs, ~50 glomeruli)  --connectome counts-->  Kenyon cells (KCs, ~2000)
  APL (one giant inhibitory neuron, gets input from all KCs, inhibits all KCs) -> keep top ~5 %
  KC -> MBON (one output neuron per learned trick), plastic: dopamine pairs the active KCs with
  the trick being taught, in ONE exposure (no gradient, no epochs).

  input vector (48 values)  ->  one value per glomerulus  ->  every PN of that glomerulus fires
  at that rate  ->  KC drive = C @ pn  (C = PN->KC synapse counts from FlyWire)  ->  APL
  winner-take-most (top k)  ->  binary KC code  ->  MBON score per trick.

Learning a trick: w[trick] += kc_code (and stays frozen for every other trick, as only the
compartment whose dopamine neuron fired changes). That is why old tricks are not forgotten.
Recall: score = w[trick] . kc / |w[trick]|; below ``reject`` it answers "unknown".

Controls for "does the wiring matter" (rule 1):
  * shuffled: same PN->KC matrix with each KC's inputs reassigned to random glomeruli
    (degree-preserving per KC; claws per KC kept)
  * random_dense: a dense Gaussian projection of the same size (a standard random-features net)
  * no_apl: the connectome without APL sparsening (every positively driven KC stays on)
"""

from __future__ import annotations

from dataclasses import dataclass, field
from importlib import resources
from pathlib import Path

import numpy as np

PACK_FILE = "mb_pack.npz"


@dataclass
class MBPack:
    pn_kc: np.ndarray  # (n_kc, n_glom) synapse counts, glomerulus-pooled
    glomeruli: list[str]
    kc_types: list[str]
    meta: dict = field(default_factory=dict)

    @classmethod
    def load(cls, path: str | Path | None = None) -> MBPack:
        p = Path(path) if path else Path(str(resources.files("fly_tricks") / PACK_FILE))
        z = np.load(p, allow_pickle=True)
        return cls(z["pn_kc"].astype(np.float32), list(z["glomeruli"]), list(z["kc_types"]),
                   dict(z["meta"].item()))


_FEATURE_ORDER: dict[str, np.ndarray] = {}


def sense_module(sense: str):
    """The input sense: "touch" (IMU, built into the robot) or "ir" (double IR sensor)."""
    from . import gestures, touch

    return {"touch": touch, "ir": gestures}[sense]


def feature_order(sense: str = "touch") -> np.ndarray:
    """The 48 input features, most variable first, measured once on simulated gestures from a
    seed that neither the benchmark nor the demo uses."""
    if sense not in _FEATURE_ORDER:
        X, _ = sense_module(sense).dataset(30, seed=7)
        _FEATURE_ORDER[sense] = np.argsort(-X.var(0))
    return _FEATURE_ORDER[sense]


def glom_mapping(pn_kc: np.ndarray, sense: str = "touch") -> np.ndarray:
    """Which feature drives each glomerulus. Like the fly, whose richest glomeruli (read by the
    most KCs) carry the most important odours, the glomeruli read by most KCs in FlyWire get the
    most informative features. Glomeruli beyond 48 reuse features (wrap around). The same
    mapping is used for every wiring variant, so controls differ only in the wiring."""
    rich = np.argsort(-(pn_kc > 0).sum(0))
    order = feature_order(sense)
    m = np.empty(pn_kc.shape[1], int)
    m[rich] = order[np.arange(len(rich)) % len(order)]
    return m


def glom_inputs(x: np.ndarray, mapping: np.ndarray) -> np.ndarray:
    """Features -> glomeruli, then the antennal-lobe step: subtract the mean across glomeruli
    (lateral inhibition by local neurons), so the KC code depends on the input's pattern, not
    its overall strength."""
    g = np.asarray(x, dtype=np.float32)[..., mapping]
    return g - g.mean(-1, keepdims=True)


class MushroomBody:
    def __init__(self, pack: MBPack, variant: str = "connectome", seed: int = 0,
                 sparsity: float = 0.05, reject: float = 0.0, sense: str = "touch"):
        self.variant = variant
        rng = np.random.default_rng(seed)
        self.mapping = glom_mapping(pack.pn_kc, sense)
        C = pack.pn_kc.copy()
        n_kc, n_g = C.shape
        if variant == "shuffled":
            for i in range(n_kc):  # each KC keeps its claw counts, glomeruli reassigned
                C[i] = C[i, rng.permutation(n_g)]
        elif variant == "random_dense":
            C = rng.normal(0, 1, size=C.shape).astype(np.float32)
        self.C = C / np.maximum(np.abs(C).sum(1, keepdims=True), 1e-6)  # per-KC normalisation
        self.n_kc, self.n_glom = n_kc, n_g
        self.k = n_kc if variant == "no_apl" else max(1, int(round(sparsity * n_kc)))
        self.reject = reject
        self.W = np.zeros((0, n_kc), np.float32)  # KC -> MBON, one row per trick
        self.names: list[str] = []

    # --- the circuit -----------------------------------------------------------------------
    def kc_code(self, x: np.ndarray) -> np.ndarray:
        drive = self.C @ glom_inputs(x, self.mapping)
        if self.variant == "no_apl":
            return (drive > 0).astype(np.float32)
        code = np.zeros(self.n_kc, np.float32)
        code[np.argpartition(-drive, self.k - 1)[: self.k]] = 1.0  # APL: only the top k stay on
        return code

    def learn(self, x: np.ndarray, name: str) -> None:
        """One exposure: dopamine for this trick's compartment pairs it with the active KCs."""
        if name not in self.names:
            self.names.append(name)
            self.W = np.vstack([self.W, np.zeros((1, self.n_kc), np.float32)])
        self.W[self.names.index(name)] += self.kc_code(x)

    def scores(self, x: np.ndarray) -> np.ndarray:
        if not self.names:
            return np.zeros(0)
        kc = self.kc_code(x)
        norm = np.linalg.norm(self.W, axis=1) * np.sqrt(max(kc.sum(), 1))
        return (self.W @ kc) / np.maximum(norm, 1e-6)

    def predict(self, x: np.ndarray) -> tuple[str | None, float]:
        s = self.scores(x)
        if len(s) == 0:
            return None, 0.0
        i = int(np.argmax(s))
        return (self.names[i] if s[i] >= self.reject else None), float(s[i])

    # --- cost --------------------------------------------------------------------------------
    def cost(self, n_tricks: int) -> dict:
        nnz = int(np.count_nonzero(self.C))
        return {
            "fixed_weights_from_connectome": nnz if self.variant != "random_dense" else 0,
            "learned_weights_per_trick_bits": self.n_kc,  # binary-able: counts of a few shots
            "macs_inference": nnz + self.k * n_tricks,
            "ops_learning_one_trick": self.k,  # add 1 to k weights
            "memory_bytes_int8": nnz + self.n_kc * n_tricks,
        }
