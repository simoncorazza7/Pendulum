"""The yardsticks, as RigSim controllers: the rig's own remote PID (py/remote_ctrl.py) and the same PID on the state
predicted over the delay (py/remote_pred.py), vectorised over K engagements.

Both are pendel.control.cascade_step exactly (the v_max taper, the conditional integration, the Stage 3b cart loop with
its integral), with the Pi's PARAMS of 2026-12-08 (meta.json of logs/2026-12-08T14-16-56_balance) and the epoch's i0 as
the integrator pre-load. Like the two PC programs they stand for, they have NO 28 Hz notch by default: PARAMS do not
carry ctrl.notch_f and remote_ctrl.PidController builds its PidParams without it (the notch is the Pi's own PID's, and
py/remote_neuro.py's); notch=True adds it (the Pi's local PID, and what the learned controllers' shield applies).
py/test_ml.py checks them against the scalar remote_ctrl.PidController (and predict.predictor.PredictiveController
where that module is present) sample for sample.
"""

from __future__ import annotations

import math

import numpy as np
from scipy.linalg import expm

from .env import G, Obs
from .shield import notch_coeffs

# The Pi's PARAMS (2026-12-08, commit 071c893 on the Pi): pole placement wc 2 w0, zeta 0.7, p 0.5 w0 on plant.w0 4.97 /
# plant.bJ 0.054; Stage 0.9 limits; Stage 3b cart loop 0.6 / 1.4 / 0.2; the 28.2 Hz notch.
RIG_PRM = {"ts": 0.002, "kp": 62.7840, "ki": 97.5114, "kd": 6.4922, "a_max": 7.0, "v_max": 0.42, "v_taper": 0.25,
           "i_max": 1.0, "i_delay": 0.0, "theta_ref": 0.0, "vel_fc": 14.0, "cart_kx": 0.6, "cart_kv": 1.4,
           "cart_theta_max": math.radians(4), "cart_ki": 0.2, "cart_i_max": math.radians(2),
           "notch_f": 28.2, "notch_q": 2.0}
# The cart loop retuned for the Stage 0.9 limits in this simulation (the fair baseline of docs/ml_controllers.md §6;
# NOT a change of the rig's config): a grid over cart_kx 0.6..3.0 x cart_kv 1.0..4.0 with the predictor, validation
# sets (seeds 3001/3002, 256 hand-overs + 128 catches, 20 s), picked for survival, then the lower angle noise:
# kx 0.6 82 %/90 %, 1.2 97.7 %/98.4 %, 1.6 99.2 %/97.7 % (rms x 25 mm, 0.40 deg), 2.0 99.2 %/97.7 % (22 mm, 0.44 deg),
# 2.5 98.8 %/97.7 % (19 mm, 0.48 deg) at kv 1.4; kv 1.0 holds fewer, kv 1.8 is busier (28 Hz band +40 %), kv >= 2.5 fails.
RETUNED = {"cart_kx": 1.6, "cart_kv": 1.4}


def zoh(w0: float, bJ: float, ts: float, kappa: float = 1.0) -> tuple[np.ndarray, np.ndarray]:
    """Exact ZOH discretisation over ts of z' = A z + B a, z = (theta, theta', x, x'), small-angle model."""
    m = np.zeros((5, 5))
    m[0, 1] = 1.0
    m[1, 0], m[1, 1], m[1, 4] = w0 * w0, -bJ, -kappa * w0 * w0 / G
    m[2, 3] = 1.0
    m[3, 4] = 1.0
    e = expm(m * ts)
    return e[:4, :4], e[:4, 4]


class Predictor:
    """z(k+N) = Phi^N z(k) + sum_j Phi^(j-1) Gamma a(k-j) over the replies in flight (predict.predictor, vectorised).
    hist[j] = the reply sent j+1 samples ago (newest first)."""

    def __init__(self, K: int, w0: float = 4.97, bJ: float = 0.054, ts: float = 0.002, nmax: int = 7):
        phi, gam = zoh(w0, bJ, ts)
        self.phis = np.stack([np.linalg.matrix_power(phi, n) for n in range(nmax + 1)])     # (nmax+1, 4, 4)
        self.psi = np.stack([np.linalg.matrix_power(phi, j) @ gam for j in range(nmax)])     # (nmax, 4)
        self.nmax = nmax
        self.hist = np.zeros((nmax, K))

    def reset(self, idx) -> None:
        self.hist[:, idx] = 0.0

    def predict(self, z: np.ndarray, n: np.ndarray) -> np.ndarray:
        """z (K, 4) -> (K, 4) at the tick the next reply acts (n = delay per engagement)."""
        out = np.einsum("kij,kj->ki", self.phis[n], z)
        mask = (np.arange(1, self.nmax + 1)[:, None] <= n[None, :])
        return out + np.einsum("jk,ji->ki", np.where(mask, self.hist, 0.0), self.psi)

    def push(self, a: np.ndarray) -> None:
        self.hist = np.roll(self.hist, 1, axis=0)
        self.hist[0] = a


class PidController:
    """remote_ctrl.PidController (predict=False) or remote_pred's PredictiveController (predict=True) for K engagements."""

    def __init__(self, K: int, prm: dict = RIG_PRM, predict: bool = False, w0: float = 4.97, bJ: float = 0.054,
                 notch: bool = False):
        self.p = dict(prm)
        self.K = K
        self.pred = Predictor(K, w0, bJ, prm["ts"]) if predict else None
        self.nc = (notch_coeffs(prm["notch_f"], prm["notch_q"], prm["ts"]) if notch and prm.get("notch_f", 0) > 0
                   else None)
        z = lambda: np.zeros(K)                                                # noqa: E731
        self.integral, self.x_int, self.t_eng = z(), z(), z()
        self.nh = np.zeros((4, K))
        self.primed = np.zeros(K, bool)

    def reset(self, idx, i0) -> None:
        self.integral[idx] = i0
        self.x_int[idx] = 0.0
        self.t_eng[idx] = 0.0
        self.primed[idx] = False
        if self.pred is not None:
            self.pred.reset(idx)

    def act(self, obs: Obs) -> np.ndarray:
        if obs.fresh.any():
            idx = np.flatnonzero(obs.fresh)
            self.reset(idx, obs.i0[idx])
        th, om, x, v = obs.theta, obs.omega, obs.x, obs.v
        if self.pred is not None:
            th, om, x, v = self.pred.predict(np.stack([th, om, x, v], axis=-1), obs.delay).T
        a = self.cascade(th, om, x, v)
        if self.pred is not None:
            self.pred.push(a)
        return a

    def cascade(self, th, om, x, v) -> np.ndarray:
        p, dt = self.p, self.p["ts"]
        raw = (-p["cart_kx"] * x - p["cart_kv"] * v - p["cart_ki"] * self.x_int) / G
        ref = np.clip(raw, -p["cart_theta_max"], p["cart_theta_max"])
        clamped = ref != raw
        e = th - (p["theta_ref"] + ref)
        u = p["kp"] * e + p["ki"] * self.integral + p["kd"] * om
        if self.nc is not None:
            q = ~self.primed
            if q.any():
                self.nh[:, q] = u[q]
                self.primed[q] = True
            b0, b1, b2, a1, a2 = self.nc
            x1, x2, y1, y2 = self.nh
            y = b0 * u + b1 * x1 + b2 * x2 - a1 * y1 - a2 * y2
            self.nh = np.stack([u, x1, y, y1])
            u = y
        w = p["v_taper"] * p["v_max"]
        hi = p["a_max"] * np.clip((p["v_max"] - v) / w, 0.0, 1.0)
        lo = -p["a_max"] * np.clip((p["v_max"] + v) / w, 0.0, 1.0)
        a = np.minimum(hi, np.maximum(lo, u))
        if p["ki"] != 0.0:
            run = self.t_eng >= p["i_delay"]
            pushes_out = (a != u) & (e * (u - a) > 0)
            integral = np.where(run & ~pushes_out, self.integral + e * dt, self.integral)
            if p["i_max"] > 0:
                lim = p["i_max"] / abs(p["ki"])
                integral = np.clip(integral, -lim, lim)
            self.integral = integral
        self.t_eng = self.t_eng + dt
        if p["cart_ki"] != 0.0:
            lim = G * p["cart_i_max"] / p["cart_ki"]
            self.x_int = np.clip(np.where(clamped, self.x_int, self.x_int + x * dt), -lim, lim)
        return a
