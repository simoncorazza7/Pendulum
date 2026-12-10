"""Small multilayer perceptrons in NumPy with hand-written backpropagation, Adam, a running observation normaliser, and a
JSON format the PC programs load. No autodiff library: every gradient here is checked against finite differences in
py/test_ml.py.

    y = W_L tanh(... tanh(W_1 x + b_1) ...) + b_L          (weights stored as (in, out): x @ W + b)
"""

from __future__ import annotations

import json
import math

import numpy as np


def orthogonal(rng: np.random.Generator, n_in: int, n_out: int, gain: float) -> np.ndarray:
    a = rng.standard_normal((max(n_in, n_out), min(n_in, n_out)))
    q, r = np.linalg.qr(a)
    q = q * np.sign(np.diag(r))
    w = q if n_in >= n_out else q.T
    return (gain * w[:n_in, :n_out]).astype(np.float64)


class MLP:
    """tanh hidden layers, linear output. Parameters in self.W, self.b (lists); float64 unless astype() (the trainers
    use float32; the files and the PC programs float64)."""

    def __init__(self, sizes: list[int], rng: np.random.Generator | None = None, out_gain: float = 1.0,
                 hidden_gain: float = math.sqrt(2)):
        self.sizes = list(sizes)
        rng = rng or np.random.default_rng(0)
        self.W, self.b = [], []
        for i, (n_in, n_out) in enumerate(zip(sizes[:-1], sizes[1:])):
            last = i == len(sizes) - 2
            self.W.append(orthogonal(rng, n_in, n_out, out_gain if last else hidden_gain))
            self.b.append(np.zeros(n_out))

    # --- inference and training -------------------------------------------------------------------------------------
    def forward(self, x: np.ndarray, keep: bool = False):
        hs = [x]
        h = x
        L = len(self.W)
        for i in range(L):
            z = h @ self.W[i] + self.b[i]
            h = np.tanh(z) if i < L - 1 else z
            if keep:
                hs.append(h)
        return (h, hs) if keep else h

    def backward(self, hs: list, dy: np.ndarray, need_dx: bool = False):
        """Gradients of sum(dy * y) w.r.t. the parameters (and the input): hs from forward(keep=True)."""
        L = len(self.W)
        gW, gb = [None] * L, [None] * L
        g = dy
        for i in range(L - 1, -1, -1):
            h_in = hs[i]
            # (g^T h)^T, not h^T g: OpenBLAS takes ~50x longer for (narrow x batch) @ (batch x wide) than for the
            # transposed product (measured 2026-12-09: 48 ms vs 0.9 ms at 42 x 4096 x 256)
            gW[i] = np.ascontiguousarray((g.T @ h_in).T)
            gb[i] = g.sum(axis=0)
            if i > 0 or need_dx:
                g = g @ self.W[i].T
                if i > 0:
                    g = g * (1.0 - hs[i] ** 2)                     # tanh' at layer i-1's output
        return (gW, gb, g) if need_dx else (gW, gb)

    def params(self) -> list[np.ndarray]:
        return self.W + self.b

    def astype(self, dtype) -> "MLP":
        """In place (training runs in float32: NumPy's elementwise functions are 2-3x faster there)."""
        self.W = [w.astype(dtype) for w in self.W]
        self.b = [b.astype(dtype) for b in self.b]
        return self

    def n_params(self) -> int:
        return sum(p.size for p in self.params())

    # --- files ------------------------------------------------------------------------------------------------------
    def to_dict(self) -> dict:
        return {"sizes": self.sizes, "W": [w.tolist() for w in self.W], "b": [b.tolist() for b in self.b]}

    @classmethod
    def from_dict(cls, d: dict) -> "MLP":
        m = cls.__new__(cls)
        m.sizes = list(d["sizes"])
        m.W = [np.array(w, float) for w in d["W"]]
        m.b = [np.array(b, float) for b in d["b"]]
        for i, (w, b) in enumerate(zip(m.W, m.b)):
            if w.shape != (m.sizes[i], m.sizes[i + 1]) or b.shape != (m.sizes[i + 1],):
                raise ValueError(f"layer {i}: shape {w.shape}/{b.shape} does not match sizes {m.sizes}")
        return m


class Adam:
    def __init__(self, params: list[np.ndarray], lr: float = 3e-4, b1: float = 0.9, b2: float = 0.999, eps: float = 1e-8,
                 max_norm: float | None = 0.5):
        self.p, self.lr, self.b1, self.b2, self.eps, self.max_norm = params, lr, b1, b2, eps, max_norm
        self.m = [np.zeros_like(p) for p in params]
        self.v = [np.zeros_like(p) for p in params]
        self.t = 0

    def step(self, grads: list[np.ndarray]) -> float:
        """One update in place (the arrays in params are modified). Returns the gradient norm before clipping."""
        norm = math.sqrt(sum(float(np.sum(g * g)) for g in grads))
        scale = self.max_norm / norm if self.max_norm and norm > self.max_norm else 1.0
        self.t += 1
        c1 = 1 - self.b1 ** self.t
        c2 = 1 - self.b2 ** self.t
        for p, g, m, v in zip(self.p, grads, self.m, self.v):
            g = g * scale
            m *= self.b1
            m += (1 - self.b1) * g
            v *= self.b2
            v += (1 - self.b2) * g * g
            p -= self.lr * (m / c1) / (np.sqrt(v / c2) + self.eps)
        return norm


class Normaliser:
    """Running mean and variance of the observations (parallel Welford); frozen once saved."""

    def __init__(self, n: int, clip: float = 10.0):
        self.mean = np.zeros(n)
        self.var = np.ones(n)
        self.count = 1e-4
        self.clip = clip

    def update(self, x: np.ndarray) -> None:
        bm, bv, bc = x.mean(axis=0), x.var(axis=0), x.shape[0]
        d = bm - self.mean
        tot = self.count + bc
        self.mean = self.mean + d * bc / tot
        self.var = (self.var * self.count + bv * bc + d * d * self.count * bc / tot) / tot
        self.count = tot

    def __call__(self, x: np.ndarray) -> np.ndarray:
        return np.clip((x - self.mean) / np.sqrt(self.var + 1e-8), -self.clip, self.clip)

    def to_dict(self) -> dict:
        return {"mean": self.mean.tolist(), "var": self.var.tolist(), "count": self.count, "clip": self.clip}

    @classmethod
    def from_dict(cls, d: dict) -> "Normaliser":
        n = cls(len(d["mean"]), d.get("clip", 10.0))
        n.mean, n.var, n.count = np.array(d["mean"]), np.array(d["var"]), float(d["count"])
        return n


def save(path, **parts) -> None:
    """A policy file: JSON of the parts (each a dict, or something with to_dict())."""
    out = {k: (v.to_dict() if hasattr(v, "to_dict") else v) for k, v in parts.items()}
    with open(path, "w", encoding="utf-8") as f:
        json.dump(out, f)


def load(path) -> dict:
    with open(path, encoding="utf-8") as f:
        return json.load(f)
