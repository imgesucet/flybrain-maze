"""Fly mushroom body: one-shot classification of a sensory input into an action.

This is the fly's learn-and-decide circuit. A small number of projection neurons (PNs, here
the camera's feature vector) fan out onto a much larger layer of Kenyon cells (KCs) through a
SPARSE, RANDOM wiring: each KC samples only a handful of PNs. A single wide-field inhibitory
neuron (APL) feeds back on the KCs and keeps only a small fraction of them active at once
(a "coding level" of a few percent). The sparse, high-dimensional KC code is then read out by a
few mushroom-body output neurons (MBONs), one per action, whose KC->MBON synapses are set by
ONE exposure: when the circuit is shown an example of a class, the KCs it lit up have their
synapses onto that class's MBON strengthened. Afterwards the input drives the MBON whose KC
pattern it most overlaps, and that MBON picks the action.

What comes from the connectome / biology (the architecture, not fitted):

* **Sparse random expansion.** Real KCs each receive input from about 6-7 randomly chosen PN
  glomeruli (Caron et al. 2013; Zheng et al. 2022, hemibrain), with no structure to reuse
  across individuals -- the randomness is the point, it decorrelates inputs so that one-shot
  learning generalises. ``CLAWS`` (PNs per KC) and the random projection model this directly.
* **APL gain control.** The single APL neuron pools all KC activity and inhibits them back,
  implementing an approximate winner-take-all that fixes the coding level near a few percent
  (Lin et al. 2014; Amin et al. 2020). ``CODING_LEVEL`` sets the fraction of KCs kept.
* **One-shot MBON plasticity.** KC->MBON synapses change after a single pairing of the KC
  pattern with a reinforcement signal (dopaminergic, Hige et al. 2015; Aso et al. 2014). Here
  ``learn`` potentiates the active KCs' synapses onto the taught class's MBON in one shot.

Only the random projection has free numbers (the wiring seed, CLAWS, CODING_LEVEL, N_KC), all
of them structural choices motivated above, none fitted to a task. The readout is set by
exposure, not trained by gradient descent.

Controls and baselines (``make_baseline``), so "does the brain matter?" is measurable:

* ``no_apl``: the same random expansion WITHOUT the APL winner-take-all (every KC above a fixed
  threshold stays on). Tests whether the sparse code, not just the expansion, carries the win.
* ``PrototypeReadout``: the standard baseline -- a nearest-centroid classifier on the raw PN
  input (one mean vector per class, argmax cosine). No expansion, no KCs.
* ``NearestNeighbour``: 1-NN on the raw PN input against every taught example.

The input ``u`` is any non-negative feature vector (a colour histogram, a mean RGB, a flattened
low-res frame). It is L2-normalised on the way in so brightness does not dominate.
"""

from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np

CLAWS = 6  # PN inputs sampled by each KC (hemibrain: ~6-7)
CODING_LEVEL = 0.05  # fraction of KCs the APL leaves active (a few percent in the fly)
N_KC = 2000  # Kenyon cells; the fly has ~2000 per hemisphere


def _normalise(u: np.ndarray) -> np.ndarray:
    u = np.asarray(u, dtype=np.float64).ravel()
    u = np.maximum(u, 0.0)  # PN rates are non-negative
    n = np.linalg.norm(u)
    return u / n if n > 0 else u


@dataclass
class MushroomBody:
    """Sparse random KC expansion + APL gain control + one-shot MBON readout.

    ``no_apl=True`` is the control that drops the winner-take-all (fixed-threshold KCs)."""

    n_pn: int
    n_classes: int
    n_kc: int = N_KC
    claws: int = CLAWS
    coding_level: float = CODING_LEVEL
    no_apl: bool = False
    seed: int = 0
    _w_pn_kc: np.ndarray = field(init=False, repr=False)
    _w_kc_mbon: np.ndarray = field(init=False, repr=False)
    _kc_thresh: np.ndarray = field(init=False, repr=False)
    _trained: list = field(init=False, repr=False, default_factory=list)

    def __post_init__(self) -> None:
        rng = np.random.default_rng(self.seed)
        # each KC samples `claws` random PNs with positive weights -> sparse random projection
        w = np.zeros((self.n_kc, self.n_pn))
        for k in range(self.n_kc):
            claws = min(self.claws, self.n_pn)
            idx = rng.choice(self.n_pn, size=claws, replace=False)
            w[k, idx] = rng.uniform(0.5, 1.5, size=claws)
        self._w_pn_kc = w
        self._w_kc_mbon = np.zeros((self.n_classes, self.n_kc))
        self._kc_thresh = np.zeros(self.n_kc)  # only used by the no_apl control
        self.reset_readout()

    @property
    def variant(self) -> str:
        return "no-apl" if self.no_apl else "connectome"

    @property
    def n_active_kc(self) -> int:
        return max(1, round(self.coding_level * self.n_kc))

    def reset_readout(self) -> None:
        self._w_kc_mbon[:] = 0.0
        self._trained = []

    def kc(self, u: np.ndarray) -> np.ndarray:
        """Kenyon-cell activity for input ``u`` after APL gain control.

        APL on (default): keep the top ``coding_level`` fraction of KCs, as a sparse code.
        APL off (``no_apl``): every KC above a fixed per-cell threshold stays on (dense)."""
        x = self._w_pn_kc @ _normalise(u)
        if self.no_apl:
            return np.maximum(x - self._kc_thresh, 0.0)
        k = self.n_active_kc
        act = np.zeros_like(x)
        winners = np.argpartition(x, -k)[-k:]  # APL: approximate winner-take-all
        act[winners] = x[winners]
        return act

    def calibrate_apl_off(self, samples: np.ndarray) -> None:
        """For the no_apl control only: set each KC's threshold to its mean drive over some
        example inputs, so roughly half fire -- a dense code to contrast with the sparse one."""
        drives = np.array([self._w_pn_kc @ _normalise(s) for s in samples])
        self._kc_thresh = drives.mean(axis=0)

    def learn(self, u: np.ndarray, label: int) -> None:
        """One-shot: strengthen the active KCs' synapses onto ``label``'s MBON by their activity."""
        a = self.kc(u)
        n = np.linalg.norm(a)
        if n > 0:
            self._w_kc_mbon[label] += a / n
        self._trained.append((label, _normalise(u)))

    def mbon(self, u: np.ndarray) -> np.ndarray:
        """MBON activations (one per class) for input ``u``."""
        return self._w_kc_mbon @ self.kc(u)

    def predict(self, u: np.ndarray) -> tuple[int, float, np.ndarray]:
        """Return (class, confidence, mbon scores). Confidence is the softmax margin of the top
        class; 0.0 before anything is taught."""
        s = self.mbon(u)
        if not np.any(s):
            return -1, 0.0, s
        e = np.exp(s - s.max())
        p = e / e.sum()
        top = int(np.argmax(p))
        second = float(np.sort(p)[-2]) if p.size > 1 else 0.0
        return top, float(p[top] - second), s

    @property
    def n_synapse_weights(self) -> int:
        return int(np.count_nonzero(self._w_pn_kc) + np.count_nonzero(self._w_kc_mbon))


class PrototypeReadout:
    """Standard baseline: nearest class centroid on the raw PN input (argmax cosine)."""

    variant = "prototype"
    n_synapse_weights = 0

    def __init__(self, n_pn: int, n_classes: int):
        self.n_pn = n_pn
        self.n_classes = n_classes
        self._sum = np.zeros((n_classes, n_pn))
        self._count = np.zeros(n_classes)

    def reset_readout(self) -> None:
        self._sum[:] = 0.0
        self._count[:] = 0.0

    def learn(self, u: np.ndarray, label: int) -> None:
        self._sum[label] += _normalise(u)
        self._count[label] += 1

    def _centroids(self) -> np.ndarray:
        c = self._sum / np.maximum(self._count[:, None], 1.0)
        return c

    def predict(self, u: np.ndarray) -> tuple[int, float, np.ndarray]:
        if not np.any(self._count):
            return -1, 0.0, np.zeros(self.n_classes)
        c = self._centroids()
        norms = np.linalg.norm(c, axis=1)
        s = (c @ _normalise(u)) / np.maximum(norms, 1e-9)
        s = np.where(self._count > 0, s, -np.inf)
        top = int(np.argmax(s))
        finite = s[np.isfinite(s)]
        margin = float(top is not None) and (
            float(np.sort(finite)[-1] - (np.sort(finite)[-2] if finite.size > 1 else 0.0))
        )
        return top, float(margin), np.where(np.isfinite(s), s, 0.0)


class NearestNeighbour:
    """Baseline: 1-NN on the raw PN input against every taught example (argmax cosine)."""

    variant = "nn"
    n_synapse_weights = 0

    def __init__(self, n_pn: int, n_classes: int):
        self.n_pn = n_pn
        self.n_classes = n_classes
        self._examples: list[tuple[int, np.ndarray]] = []

    def reset_readout(self) -> None:
        self._examples = []

    def learn(self, u: np.ndarray, label: int) -> None:
        self._examples.append((label, _normalise(u)))

    def predict(self, u: np.ndarray) -> tuple[int, float, np.ndarray]:
        if not self._examples:
            return -1, 0.0, np.zeros(self.n_classes)
        q = _normalise(u)
        sims = np.array([e @ q for _, e in self._examples])
        best = int(np.argmax(sims))
        label = self._examples[best][0]
        scores = np.full(self.n_classes, -1.0)
        for (lab, _), s in zip(self._examples, sims):
            scores[lab] = max(scores[lab], s)
        ordered = np.sort(scores[scores > -1.0])
        margin = float(ordered[-1] - ordered[-2]) if ordered.size > 1 else 1.0
        return label, margin, scores


def make_baseline(name: str, n_pn: int, n_classes: int, **kw):
    """``name`` in {"mushroom", "no-apl", "prototype", "nn"}."""
    if name == "mushroom":
        return MushroomBody(n_pn, n_classes, **kw)
    if name == "no-apl":
        return MushroomBody(n_pn, n_classes, no_apl=True, **kw)
    if name == "prototype":
        return PrototypeReadout(n_pn, n_classes)
    if name == "nn":
        return NearestNeighbour(n_pn, n_classes)
    raise ValueError(f"unknown classifier {name!r}; use mushroom | no-apl | prototype | nn")
