"""The PC-side output chain every learned controller's command goes through before it is sent (and in training).

    command -> notch (ctrl.notch_f 28.2 Hz, Q 2; primed on the first sample) -> v_max taper -> +-a_lim

It is pendel.control.pid_step's own chain after u_raw (notch, then the saturation with the authority taper toward
+-v_max), so a learned controller leaves the rig exactly the limits the Pi's PID keeps:
  - the Pi clamps a remote reply only to +-a_max (src/runtime/balance.cpp); it does NOT keep the cart below
    balance.v_max 0.42 m/s (70 % of the 0.6 m/s that Stage 0.9 proved step-safe). The taper here does;
  - the notch keeps the command out of the ~28 Hz drive-side mode, as on the Pi (docs/notch.md).
Vectorised (Shield, K engagements) for the simulations and plain Python (ScalarShield) for the PC programs; the test
checks the two and pid_step against each other.
"""

from __future__ import annotations

import math

import numpy as np

NOTCH_F, NOTCH_Q = 28.2, 2.0                # Hz, quality factor (ctrl.notch_f, ctrl.notch_q)
V_MAX, V_TAPER = 0.42, 0.25                 # m/s (balance.v_max), fraction of v_max over which authority tapers


def notch_coeffs(f0: float, q: float, dt: float) -> tuple:
    """pendel.control.notch_coeffs (RBJ notch, bilinear with prewarp): (b0, b1, b2, a1, a2)."""
    w = 2.0 * math.pi * f0 * dt
    c = math.cos(w)
    alpha = math.sin(w) / (2.0 * q)
    n = 1.0 + alpha
    return 1.0 / n, -2.0 * c / n, 1.0 / n, -2.0 * c / n, (1.0 - alpha) / n


class Shield:
    """K engagements. reset(idx) at a new engagement; apply(u, v) every tick (u: the controller's raw command)."""

    def __init__(self, K: int, a_lim: float = 7.0, v_max: float = V_MAX, v_taper: float = V_TAPER,
                 notch_f: float = NOTCH_F, notch_q: float = NOTCH_Q, ts: float = 0.002):
        self.a_lim, self.v_max, self.w = a_lim, v_max, v_taper * v_max
        self.c = notch_coeffs(notch_f, notch_q, ts) if notch_f > 0 else None
        self.h = np.zeros((4, K))                       # x1, x2, y1, y2
        self.primed = np.zeros(K, bool)

    def reset(self, idx) -> None:
        self.primed[idx] = False

    def apply(self, u: np.ndarray, v: np.ndarray) -> np.ndarray:
        if self.c is not None:
            p = ~self.primed
            if p.any():
                self.h[:, p] = u[p]
                self.primed[p] = True
            b0, b1, b2, a1, a2 = self.c
            x1, x2, y1, y2 = self.h
            y = b0 * u + b1 * x1 + b2 * x2 - a1 * y1 - a2 * y2
            self.h = np.stack([u, x1, y, y1])
            u = y
        hi = self.a_lim * np.clip((self.v_max - v) / self.w, 0.0, 1.0)
        lo = -self.a_lim * np.clip((self.v_max + v) / self.w, 0.0, 1.0)
        return np.minimum(hi, np.maximum(lo, u))


class ScalarShield:
    """One engagement, plain Python (the PC programs: a numpy call per scalar costs more than the whole chain)."""

    def __init__(self, a_lim: float = 7.0, v_max: float = V_MAX, v_taper: float = V_TAPER, notch_f: float = NOTCH_F,
                 notch_q: float = NOTCH_Q, ts: float = 0.002):
        self.a_lim, self.v_max, self.w = a_lim, v_max, v_taper * v_max
        self.c = notch_coeffs(notch_f, notch_q, ts) if notch_f > 0 else None
        self.reset()

    def reset(self) -> None:
        self.h = None

    def apply(self, u: float, v: float) -> float:
        if self.c is not None:
            if self.h is None:
                self.h = (u, u, u, u)
            b0, b1, b2, a1, a2 = self.c
            x1, x2, y1, y2 = self.h
            y = b0 * u + b1 * x1 + b2 * x2 - a1 * y1 - a2 * y2
            self.h = (u, x1, y, y1)
            u = y
        hi = self.a_lim * min(1.0, max(0.0, (self.v_max - v) / self.w))
        lo = -self.a_lim * min(1.0, max(0.0, (self.v_max + v) / self.w))
        return min(hi, max(lo, u))
