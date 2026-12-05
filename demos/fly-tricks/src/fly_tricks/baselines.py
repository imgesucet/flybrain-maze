"""Standard baselines for teaching tricks: a small MLP trained by backprop (numpy, so it runs
live next to the fly circuit), and 1-nearest-neighbour on the raw input.

MLP modes:
  * "online": what a device does without storing data: when a new trick is taught, train on
    that trick's new examples only (as many epochs as you like). Classic catastrophic forgetting.
  * "replay": store every example ever shown and retrain from scratch on all of them each time a
    trick is added (the normal deep-learning recipe; memory and compute grow with the data).
"""

from __future__ import annotations

import numpy as np


class MLP:
    def __init__(self, n_in=48, hidden=64, mode="online", epochs=200, lr=0.05, seed=0):
        self.n_in, self.h, self.mode, self.epochs, self.lr = n_in, hidden, mode, epochs, lr
        self.rng = np.random.default_rng(seed)
        self.names: list[str] = []
        self.X: list[np.ndarray] = []
        self.y: list[int] = []
        self.train_macs = 0
        self._init(0)

    def _init(self, n_out):
        r = self.rng
        self.W1 = r.normal(0, np.sqrt(2 / self.n_in), (self.h, self.n_in))
        self.b1 = np.zeros(self.h)
        self.W2 = r.normal(0, np.sqrt(1 / self.h), (n_out, self.h))
        self.b2 = np.zeros(n_out)

    def _grow(self):
        n_out = len(self.names)
        add = n_out - self.W2.shape[0]
        if add > 0:
            self.W2 = np.vstack([self.W2, self.rng.normal(0, np.sqrt(1 / self.h), (add, self.h))])
            self.b2 = np.concatenate([self.b2, np.zeros(add)])

    def _fwd(self, X):
        H = np.maximum(0, X @ self.W1.T + self.b1)
        Z = H @ self.W2.T + self.b2
        Z = Z - Z.max(1, keepdims=True)
        P = np.exp(Z)
        return H, P / P.sum(1, keepdims=True)

    def _train(self, X, y):
        Y = np.eye(len(self.names))[y]
        n = len(X)
        for _ in range(self.epochs):
            H, P = self._fwd(X)
            G = (P - Y) / n
            gW2, gb2 = G.T @ H, G.sum(0)
            GH = (G @ self.W2) * (H > 0)
            gW1, gb1 = GH.T @ X, GH.sum(0)
            for p, g in ((self.W1, gW1), (self.b1, gb1), (self.W2, gW2), (self.b2, gb2)):
                p -= self.lr * g
            self.train_macs += 3 * n * (self.W1.size + self.W2.size)

    def learn(self, x, name):
        if name not in self.names:
            self.names.append(name)
            if self.mode == "replay":
                self._init(len(self.names))
            else:
                self._grow()
        c = self.names.index(name)
        self.X.append(np.asarray(x, float))
        self.y.append(c)
        if self.mode == "replay":
            self._init(len(self.names))
            self._train(np.array(self.X), np.array(self.y))
        else:
            self._train(np.asarray(x, float)[None], np.array([c]))

    def predict(self, x):
        if not self.names:
            return None, 0.0
        _, P = self._fwd(np.asarray(x, float)[None])
        i = int(np.argmax(P[0]))
        return self.names[i], float(P[0, i])

    def cost(self, n_tricks):
        params = self.W1.size + self.b1.size + self.W2.size + self.b2.size
        stored = len(self.X) * self.n_in if self.mode == "replay" else 0
        return {
            "trained_params": int(params),
            "macs_inference": int(self.W1.size + self.W2.size),
            "macs_learning_total": int(self.train_macs),
            "memory_bytes_int8": int(params + stored),
        }


class NearestNeighbour:
    def __init__(self):
        self.X, self.names = [], []

    def learn(self, x, name):
        self.X.append(np.asarray(x, float))
        self.names.append(name)

    def predict(self, x):
        if not self.X:
            return None, 0.0
        d = np.linalg.norm(np.array(self.X) - x, axis=1)
        i = int(np.argmin(d))
        return self.names[i], float(-d[i])

    def cost(self, n_tricks):
        n = len(self.X)
        return {"macs_inference": n * 48, "macs_learning_total": 0, "memory_bytes_int8": n * 48}
