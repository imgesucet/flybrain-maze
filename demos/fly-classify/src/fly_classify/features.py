"""Where the circuit's input comes from.

The mushroom body takes a non-negative feature vector (think: a colour histogram). Today the
only source is ``SyntheticColors`` -- fixed random "signatures" per colour with added noise, so
the whole learn-and-act loop runs with no camera. The real sources drop in here later behind
the same ``.sample()`` interface:

* **Webcam / XIAO colour frame** -> an N-bin hue (or mean-RGB) histogram, L2 handled downstream.
* **XIAO grayscale frame** -> a flattened low-res patch (colours then differ by brightness).

Keeping this behind one tiny interface is the point: the classifier and the robot code do not
change when the pixels become real.
"""

from __future__ import annotations

import numpy as np


class SyntheticColors:
    """Fixed per-colour signatures + Gaussian noise. ``n_pn`` is the feature length."""

    def __init__(self, names: list[str], n_pn: int = 12, noise: float = 0.15, seed: int = 0):
        self.names = list(names)
        self.n_pn = int(n_pn)
        self.noise = float(noise)
        self._rng = np.random.default_rng(seed)
        # one fixed signature per colour (what a clean observation looks like)
        self.signatures = self._rng.random((len(names), n_pn))

    def clean(self, cls: int) -> np.ndarray:
        """The noise-free signature of class ``cls`` (used for one-shot teaching)."""
        return self.signatures[cls].copy()

    def sample(self, cls: int) -> np.ndarray:
        """A noisy observation of class ``cls`` (what the 'camera' reports at run time)."""
        return np.maximum(self.signatures[cls] + self._rng.normal(0, self.noise, self.n_pn), 0.0)

    def random_class(self) -> int:
        return int(self._rng.integers(len(self.names)))
