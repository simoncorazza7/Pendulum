"""What a learned policy sees: features built from the samples the PC received and the replies it sent, the same code in
training (K engagements) and in the PC programs (K = 1).

Per engagement, updated every tick (update() with the new sample, then push() with the reply sent):
   0-3   the sample: theta, omega (the Pi's), x, v
   4-7   the state predicted at the tick the next reply acts: the small-angle ZOH model over the replies in flight
         (baselines.Predictor = py/remote_pred.py's predictor; nominal plant.w0 / plant.bJ)
   8-12  finite-difference rates of the measured angle over 1, 2, 4, 8 and 16 ticks (another view of theta', not lagged
         by the Pi's 14 Hz filter; the history before the engagement is extrapolated with the first sample's omega)
  13-14  bias estimates, tau 0.5 s and 2 s: the drift identity a/g - theta + theta''/w0^2 averaged (the upright-reference
         error plus the slow disturbance, as a lean; docs/offset_estimator.md), with EMA(theta'') = (omega - EMA(omega))/tau
   15    a leaky integral of x (tau 30 s): what the cart integral of Stage 3b integrates
   16    time since the engagement, saturating at 2 s (the catch, then balance)
   17    the command delay N / 7 (PARAMS delay_ticks)
   18    the policy's previous output u (what is still being sent); 0 with u_prev=False (the DAgger student: next to
         an expert's labels, which change little from tick to tick, the previous output would predict the label too well
         and the student would learn to copy itself, the 'copycat' failure of imitation learning)
Scales keep every feature near [-1, 1]; the policy files also carry a running normaliser.
"""

from __future__ import annotations

import math

import numpy as np

from .baselines import Predictor
from .env import G

N_FEAT = 19
TH_S, OM_S, X_S, V_S = 0.1, 1.0, 0.15, 0.42      # rad, rad/s, m, m/s
B_S = 5 * 2 * math.pi / 2400                    # rad: 5 counts
LAGS = (1, 2, 4, 8, 16)                         # ticks
TAUS = (0.5, 2.0)                               # s
XI_TAU = 30.0                                   # s


class Features:
    def __init__(self, K: int, w0: float = 4.97, bJ: float = 0.054, ts: float = 0.002, u_prev: bool = True):
        self.K, self.ts, self.w0 = K, ts, w0
        self.use_u_prev = u_prev
        self.pred = Predictor(K, w0, bJ, ts)
        self.H = max(LAGS) + 1
        self.th_hist = np.zeros((self.H, K))           # measured angle, newest first
        self.eb = np.zeros((len(TAUS), K))             # EMA of a_app/g - theta
        self.eo = np.zeros((len(TAUS), K))             # EMA of omega
        self.xi = np.zeros(K)
        self.k = np.zeros(K)
        self.u_prev = np.zeros(K)
        self.f = np.zeros((K, N_FEAT))

    def reset(self, idx, theta, omega) -> None:
        self.pred.reset(idx)
        lag = np.arange(self.H)[:, None]
        self.th_hist[:, idx] = theta[None, :] - lag * self.ts * omega[None, :]
        self.eb[:, idx] = 0.0
        self.eo[:, idx] = omega[None, :]
        self.xi[idx] = 0.0
        self.k[idx] = 0
        self.u_prev[idx] = 0.0

    def update(self, obs) -> np.ndarray:
        """The features for this sample (call once per tick, before the reply). Returns (K, N_FEAT) (a view: copy to keep)."""
        if obs.fresh.any():
            i = np.flatnonzero(obs.fresh)
            self.reset(i, obs.theta[i], obs.omega[i])
        th, om, x, v, n = obs.theta, obs.omega, obs.x, obs.v, obs.delay
        # the command applied in this tick: the reply sent N samples ago (0 before the first one is due)
        a_app = np.take_along_axis(self.pred.hist, np.clip(n - 1, 0, self.pred.nmax - 1)[None, :], 0)[0]
        a_app = np.where(n > 0, a_app, 0.0)
        self.th_hist = np.roll(self.th_hist, 1, axis=0)
        self.th_hist[0] = th
        f = self.f
        f[:, 0], f[:, 1], f[:, 2], f[:, 3] = th / TH_S, om / OM_S, x / X_S, v / V_S
        zp = self.pred.predict(np.stack([th, om, x, v], axis=-1), n)
        f[:, 4], f[:, 5], f[:, 6], f[:, 7] = zp[:, 0] / TH_S, zp[:, 1] / OM_S, zp[:, 2] / X_S, zp[:, 3] / V_S
        for j, lag in enumerate(LAGS):
            f[:, 8 + j] = (th - self.th_hist[lag]) / (lag * self.ts) / OM_S
        w2 = self.w0 ** 2
        for j, tau in enumerate(TAUS):
            r = self.ts / tau
            self.eb[j] += r * (a_app / G - th - self.eb[j])
            self.eo[j] += r * (om - self.eo[j])
            f[:, 13 + j] = (self.eb[j] + (om - self.eo[j]) / (w2 * tau)) / B_S
        self.xi += self.ts * (x - self.xi / XI_TAU)
        f[:, 15] = self.xi / 1.0
        f[:, 16] = np.minimum(self.k * self.ts, 2.0) / 2.0
        f[:, 17] = n / 7.0
        f[:, 18] = self.u_prev if self.use_u_prev else 0.0
        self.k += 1
        return f

    def push(self, reply: np.ndarray, u: np.ndarray | None = None, decided: np.ndarray | None = None) -> None:
        """After the reply of this tick is sent; u: the policy's output (normalised, as commanded) where it decided this
        tick (all engagements, or those in the mask `decided`)."""
        self.pred.push(reply)
        if u is not None:
            self.u_prev = np.array(u, float) if decided is None else np.where(decided, u, self.u_prev)
