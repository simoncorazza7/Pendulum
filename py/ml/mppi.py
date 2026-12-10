"""Algorithm 2, part 2: model-predictive path integral control (MPPI) on the model learned from the rig's logs.

Model-based reinforcement learning: the dynamics come from data (ml/model.py), the behaviour from planning with them on
line, so the PC's compute goes into the run time: hundreds of simulated futures every 10 ms.

  estimate   an extended Kalman filter on the learned model, every sample: (theta, theta', d) from the quantised angle
             and the commands the Pi applied; d is one constant angular acceleration that stands for the upright-
             reference error and the slow disturbances together (the drift the PID needs its integrator for)
  delay      the estimate is carried over the replies in flight to the tick the next reply acts (as py/remote_pred.py)
  plan       every M = 5 ticks: S rollouts of the learned model over H knots of 10 ms (0.3 s), each a smooth random
             perturbation of the last plan's feed-forward on top of an LQR feedback (the rollouts of an unstable plant
             stay informative only with feedback); cost: angle, rate, cart, speed, command, its changes, the soft limit
             with the braking distance (+ margin), the abort angle, and the LQR cost-to-go at the end; the new
             feed-forward is the exp(-cost / lambda)-weighted mean, lambda set per plan for an effective sample size of
             10 % of S. The plan made at knot k is used from knot k + 1 (one knot of latency: on the rig the planner
             has those 10 ms to finish)
  reply      every sample: the plan's feed-forward + the LQR feedback on the predicted state, then shield.Shield

MppiController is the deployable controller (K engagements; K = 1 in py/remote_mppi.py). MppiTeacher plans the same
way from the simulator's true state, plant and disturbance with a bigger budget: the expert of ml/dagger.py.
"""

from __future__ import annotations

import json
import math
from dataclasses import dataclass

import numpy as np
from scipy.linalg import solve_continuous_are

from .env import G, Q, Obs, Spec
from .shield import V_MAX, V_TAPER, Shield

A_MAX = 7.0                                   # m/s^2 (balance.a_max)


@dataclass(frozen=True)
class MppiConfig:
    M: int = 5                 # ticks per knot (and per re-plan)
    H: int = 30                # knots: 0.3 s
    S: int = 256               # rollouts per plan
    iters: int = 1             # MPPI iterations per plan (warm-started from the shifted last plan)
    sigma: float = 1.0         # m/s^2, perturbation of the feed-forward per knot
    smooth: float = 0.7        # AR(1) coefficient of the perturbation along the horizon
    ess: float = 0.1           # effective sample size (share of S) the temperature is set for
    substeps: int = 1          # integration steps per knot in the rollouts (semi-implicit Euler, 10 ms)
    # cost scales (also the LQR's weights): theta, theta', x, v, a; the change of a per knot
    th_s: float = 0.05         # rad
    om_s: float = 1.0          # rad/s
    x_s: float = 0.05          # m
    v_s: float = 0.2           # m/s
    a_s: float = 1.0           # m/s^2
    da_s: float = 3.0          # m/s^2 per knot
    margin: float = 0.01       # m kept clear of the soft limit (beyond the supervisor's own braking distance)
    w_lim: float = 3e4         # cost per m inside the margin (per knot)
    w_fail: float = 300.0      # cost per knot past the soft limit or the abort angle
    th_fail: float = 0.30      # rad
    # estimator
    sig_y: float = 1.0         # counts, angle measurement noise (quantisation + the 28 Hz ripple)
    q_om: float = 0.05         # (rad/s^2)^2 s, white angular acceleration noise (2.0 gave a 2.6x busier command, 12-09)
    q_d: float = 0.05          # (rad/s^2)^2 / s, random walk of d
    d0: float = 0.25           # rad/s^2, prior std of d at a new engagement
    om0: float = 0.3           # rad/s, prior std of theta' at a new engagement (the Pi's omega lags at a hand-over)
    seed: int = 0


TEACHER = MppiConfig(S=1024, H=40, iters=2, sigma=1.5)


@dataclass
class Model:
    """theta'' = w0^2 sin th - kc a cos th - bJ th' - c sgn(th') + d (fields may be per-engagement arrays)."""
    w0: object = 4.97
    kc: object = 4.97 ** 2 / G
    bJ: object = 0.054
    c: object = 0.168
    tau: float = 0.0005         # s, latency of the cart's acceleration within a tick

    @classmethod
    def load(cls, path: str) -> "Model":
        with open(path, encoding="utf-8") as f:
            p = json.load(f)["params"]
        return cls(p["w0"], p["kc"], p["bJ"], max(p["c"], 0.0), p["tau"])

    def acc(self, th, om, a, d):
        return self.w0 ** 2 * np.sin(th) - self.kc * a * np.cos(th) - self.bJ * om - self.c * np.tanh(om / 0.01) + d


def lqr(m: Model, cfg: MppiConfig) -> tuple[np.ndarray, np.ndarray]:
    """a = -K z, z = (theta - theta_eq, theta', x, v); P: the continuous-time cost-to-go z' P z (same weights)."""
    w0, kc, bJ = float(np.mean(m.w0)), float(np.mean(m.kc)), float(np.mean(m.bJ))
    A = np.array([[0, 1, 0, 0], [w0 * w0, -bJ, 0, 0], [0, 0, 0, 1], [0, 0, 0, 0]], float)
    B = np.array([[0.0], [-kc], [0.0], [1.0]])
    Qw = np.diag([1 / cfg.th_s ** 2, 1 / cfg.om_s ** 2, 1 / cfg.x_s ** 2, 1 / cfg.v_s ** 2])
    R = np.array([[1 / cfg.a_s ** 2]])
    P = solve_continuous_are(A, B, Qw, R)
    return np.linalg.solve(R, B.T @ P)[0], P


def taper(a, v):
    """The shield's limits: +-a_max, the authority taper toward +-v_max."""
    w = V_TAPER * V_MAX
    hi = A_MAX * np.clip((V_MAX - v) / w, 0.0, 1.0)
    lo = -A_MAX * np.clip((V_MAX + v) / w, 0.0, 1.0)
    return np.minimum(hi, np.maximum(lo, a))


class Planner:
    """The MPPI core for B engagements at once (all arrays (B, ...)); Model fields scalars or (B, 1) arrays."""

    def __init__(self, cfg: MppiConfig, m: Model, spec: Spec = Spec()):
        self.cfg, self.m, self.spec = cfg, m, spec
        self.Kfb, self.P = lqr(m, cfg)
        self.rng = np.random.default_rng(cfg.seed)
        self.dt = cfg.M * spec.ts

    def feedback(self, th, om, x, v, th_eq):
        k = self.Kfb
        return -(k[0] * (th - th_eq) + k[1] * om + k[2] * x + k[3] * v)

    def noise(self, B: int) -> np.ndarray:
        c = self.cfg
        e = self.rng.standard_normal((B, c.S, c.H)).astype(np.float32)
        for j in range(1, c.H):
            e[:, :, j] = c.smooth * e[:, :, j - 1] + math.sqrt(1 - c.smooth ** 2) * e[:, :, j]
        e *= c.sigma
        e[:, 0, :] = 0.0                                           # one rollout is the warm plan itself
        return e

    def plan(self, z0: np.ndarray, d: np.ndarray, u: np.ndarray, a_prev: np.ndarray, m: Model | None = None):
        """z0 (B, 4) at the tick knot 0 starts to act, d (B,), u (B, H) the warm feed-forward. Returns the new u and
        the costs' summary (min, the weighted mean). float32; sin/cos as polynomials on |theta| <= 0.8 rad (error
        < 4e-4; a rollout past the abort angle is already lost), sgn(theta') clipped linear, semi-implicit Euler."""
        c, sp = self.cfg, self.spec
        m = m or self.m
        B, S = len(z0), c.S
        f32 = np.float32
        col = lambda q: np.asarray(q, f32).reshape(-1, 1) if np.ndim(q) else f32(q)   # noqa: E731
        w2, kc, bJ, cf = col(m.w0) ** 2, col(m.kc), col(m.bJ), col(m.c)
        dd = d[:, None].astype(f32)
        th_eq = -dd / w2                                           # the upright the disturbance moves
        k0, k1, k2, k3 = (f32(k) for k in self.Kfb)
        fb0 = k0 * th_eq
        h = f32(self.dt / c.substeps)
        dt = f32(self.dt)
        qth, qom, qx, qv = (f32(self.dt / s_ ** 2) for s_ in (c.th_s, c.om_s, c.x_s, c.v_s))
        qa, qda = f32(self.dt / c.a_s ** 2), f32(self.dt / c.da_s ** 2)
        tw = f32(A_MAX / (V_TAPER * V_MAX))
        xm, mg = f32(sp.x_max), f32(c.margin)
        kb, kr, kc0 = f32(1 / (2 * sp.a_brake)), f32(sp.t_react), f32(sp.brake_margin)
        wl, wf, thf = f32(c.w_lim), f32(c.w_fail), f32(c.th_fail)
        Pm = self.P.astype(f32)
        for _ in range(c.iters):
            eps = self.noise(B)
            th = np.repeat(z0[:, 0:1].astype(f32), S, 1)
            om = np.repeat(z0[:, 1:2].astype(f32), S, 1)
            x = np.repeat(z0[:, 2:3].astype(f32), S, 1)
            v = np.repeat(z0[:, 3:4].astype(f32), S, 1)
            ap = np.repeat(a_prev[:, None].astype(f32), S, 1)
            C = np.zeros((B, S), f32)
            uf = u.astype(f32)
            for j in range(c.H):
                a = (uf[:, j:j + 1] + fb0) + eps[:, :, j] - (k0 * th + k1 * om + k2 * x + k3 * v)
                hi = np.clip((f32(V_MAX) - v) * tw, 0, f32(A_MAX))
                lo = np.clip((f32(V_MAX) + v) * tw, 0, f32(A_MAX))
                a = np.minimum(hi, np.maximum(-lo, a))
                for _ in range(c.substeps):
                    tc = np.clip(th, -0.8, 0.8)
                    t2 = tc * tc
                    sn = tc * (1 + t2 * (t2 * f32(1 / 120) - f32(1 / 6)))
                    cs = 1 + t2 * (t2 * f32(1 / 24) - f32(0.5))
                    acc = w2 * sn - kc * a * cs - bJ * om - cf * np.clip(om * f32(100.0), -1, 1) + dd
                    om = om + acc * h
                    th = th + om * h
                    v = v + a * h
                    x = x + v * h
                e = th - th_eq
                C += qth * e * e + qom * om * om + qx * x * x + qv * v * v + qa * a * a + qda * (a - ap) ** 2
                if j % 2 == 1 or j == c.H - 1:                     # the limits every other knot (<= 8 mm of travel)
                    av = np.abs(v)
                    stop = av * av * kb + av * kr + kc0
                    sp_ = np.where(v > 0, stop, 0)
                    gap = xm - np.maximum(x + sp_, (stop - sp_) - x)
                    C += wl * np.maximum(mg - gap, 0) + wf * ((gap < 0) | (np.abs(th) > thf))
                ap = a
            zt = np.stack([th - th_eq, om, x, v], -1)
            C += np.einsum("bsi,ij,bsj->bs", zt, Pm, zt)
            wts = self.weights(C.astype(float))
            u = u + np.einsum("bs,bsh->bh", wts, eps.astype(float))
        return u, C.min(1), np.sum(wts * C, 1)

    def weights(self, C: np.ndarray) -> np.ndarray:
        """exp(-(C - min) / lambda), lambda per row by bisection so that ESS = ess * S."""
        c = self.cfg
        Cn = C - C.min(1, keepdims=True)
        spread = np.maximum(np.median(Cn, 1, keepdims=True), 1e-9)
        lo, hi = np.full_like(spread, -10.0), np.full_like(spread, 3.0)       # log10(lambda / spread)
        target = c.ess * C.shape[1]
        for _ in range(14):
            mid = 0.5 * (lo + hi)
            w = np.exp(-Cn / (spread * 10.0 ** mid))
            ess = w.sum(1, keepdims=True) ** 2 / np.sum(w * w, 1, keepdims=True)
            lo, hi = np.where(ess < target, mid, lo), np.where(ess < target, hi, mid)
        w = np.exp(-Cn / (spread * 10.0 ** hi))
        return w / w.sum(1, keepdims=True)


def predict(m: Model, z: np.ndarray, d: np.ndarray, cmds: np.ndarray, ts: float, sub: int = 2) -> np.ndarray:
    """z (B, 4) carried over the ticks with the commands cmds (n, B) applied in turn (the model, small time steps)."""
    th, om, x, v = (z[:, i].copy() for i in range(4))
    h = ts / sub
    for a in cmds:
        for _ in range(sub):
            acc = m.acc(th, om, a, d)
            th = th + om * h + 0.5 * acc * h * h
            om = om + acc * h
            x = x + v * h + 0.5 * a * h * h
            v = v + a * h
    return np.stack([th, om, x, v], -1)


class Ekf:
    """(theta, theta', d) for K engagements: the learned model, the commands applied, the quantised angle."""

    def __init__(self, K: int, m: Model, cfg: MppiConfig, ts: float = 0.002):
        self.m, self.cfg, self.ts = m, cfg, ts
        self.th, self.om, self.d = np.zeros(K), np.zeros(K), np.zeros(K)
        self.P = np.zeros((K, 3, 3))
        self.R = (cfg.sig_y * Q) ** 2

    def reset(self, idx, th, om) -> None:
        c = self.cfg
        self.th[idx], self.om[idx], self.d[idx] = th, om, 0.0
        self.P[idx] = np.diag([self.R, c.om0 ** 2, c.d0 ** 2])

    def update(self, y: np.ndarray) -> None:
        P = self.P
        s = P[:, 0, 0] + self.R
        k = P[:, :, 0] / s[:, None]                                       # (K, 3)
        e = y - self.th
        self.th += k[:, 0] * e
        self.om += k[:, 1] * e
        self.d += k[:, 2] * e
        self.P = P - k[:, :, None] * P[:, 0:1, :]

    def predict(self, a: np.ndarray) -> None:
        m, ts, c = self.m, self.ts, self.cfg
        th0 = self.th
        z = predict(m, np.stack([self.th, self.om, np.zeros_like(a), np.zeros_like(a)], -1), self.d, a[None, :], ts)
        self.th, self.om = z[:, 0], z[:, 1]
        F = np.zeros_like(self.P)
        F[:, 0, 0], F[:, 0, 1] = 1.0, ts
        F[:, 1, 0] = ts * (np.asarray(m.w0) ** 2 * np.cos(th0) + np.asarray(m.kc) * a * np.sin(th0))
        F[:, 1, 1], F[:, 1, 2] = 1.0 - ts * np.asarray(m.bJ), ts
        F[:, 2, 2] = 1.0
        self.P = np.einsum("kij,kjl,kml->kim", F, self.P, F)
        self.P[:, 1, 1] += c.q_om * ts
        self.P[:, 2, 2] += c.q_d * ts


class _Base:
    """What the deployable controller and the teacher share: the reply history, the plan, the knot clock."""

    def __init__(self, K: int, cfg: MppiConfig, m: Model, spec: Spec):
        self.K, self.cfg, self.m, self.spec = K, cfg, m, spec
        self.planner = Planner(cfg, m, spec)
        self.nmax = 8
        self.hist = np.zeros((self.nmax, K))                    # replies sent, newest first (hist[j]: j + 1 samples ago)
        self.u = np.zeros((K, cfg.H))                           # the plan for the coming window (made at the last knot)
        self.ff = np.zeros(K)                                   # feed-forward of the current window
        self.a_prev = np.zeros(K)                               # the last command of the last window (for da)
        self.shield = Shield(K)
        self.last_cost = np.zeros(K)

    def _reset(self, idx) -> None:
        self.hist[:, idx] = 0.0
        self.u[idx] = 0.0
        self.ff[idx] = 0.0
        self.a_prev[idx] = 0.0
        self.shield.reset(idx)

    def in_flight(self, n: np.ndarray) -> np.ndarray:
        """(nmax, K): the commands acting in the next ticks (oldest reply first; 0 past each engagement's delay)."""
        idx = n[None, :] - 1 - np.arange(self.nmax)[:, None]   # tick k + j applies the reply sent n - j samples ago
        return np.where(idx >= 0, self.hist[np.clip(idx, 0, self.nmax - 1), np.arange(self.K)[None, :]], 0.0)

    def step(self, obs: Obs, z: np.ndarray, d: np.ndarray, m: Model) -> np.ndarray:
        """z (K, 4) the state at this sample, d (K,): the reply for every engagement."""
        sp, c = self.spec, self.cfg
        n = obs.delay.astype(int)
        cmds = self.in_flight(n)
        za = np.empty_like(z)
        for nv in np.unique(n):                                  # carry over the commands in flight (per delay)
            i = np.flatnonzero(n == nv)
            mi = _take(m, i)
            za[i] = predict(mi, z[i], d[i], cmds[:nv, i], sp.ts)
        th_eq = -d / np.asarray(m.w0) ** 2
        knot = (obs.k % c.M) == 0
        if knot.any():
            i = np.flatnonzero(knot)
            mi = _take(m, i)
            self.u[i] = self._collect(i)                         # the plan for this window (asked for one knot ago)
            self.ff[i] = self.u[i, 0]                            # this window's feed-forward
            # the start of the next window: the closed loop over this one (feed-forward + feedback, the model)
            zs = za[i].copy()
            h = sp.ts
            for _ in range(c.M):
                a = taper(self.ff[i] + self.planner.feedback(zs[:, 0], zs[:, 1], zs[:, 2], zs[:, 3], th_eq[i]), zs[:, 3])
                zs = predict(mi, zs, d[i], a[None, :], h, sub=1)
            warm = np.concatenate([self.u[i, 1:], self.u[i, -1:]], 1)
            self._request(i, zs, d[i], warm, self.a_prev[i], mi)
        a = self.ff + self.planner.feedback(za[:, 0], za[:, 1], za[:, 2], za[:, 3], th_eq)
        self.raw = a                                             # before the shield (the DAgger label)
        reply = self.shield.apply(a, obs.v)
        self.a_prev = np.where(knot, reply, self.a_prev)
        self.hist = np.roll(self.hist, 1, 0)
        self.hist[0] = reply
        return reply


    def _collect(self, i: np.ndarray) -> np.ndarray:
        """The plan for the window starting now. Here the one asked for at the last knot is always back (it was made
        then); ml/remote.AsyncMppi takes it from its planner process, or shifts the last plan when it is late."""
        return self.u[i]

    def _request(self, i, zs, d, warm, a_prev, m) -> None:
        """Plan the next window from zs (its start state)."""
        self.u[i], _, self.last_cost[i] = self.planner.plan(zs, d, warm, a_prev, m)


def _take(m: Model, i) -> Model:
    f = lambda v: v[i] if np.ndim(v) else v                     # noqa: E731
    return Model(f(m.w0), f(m.kc), f(m.bJ), f(m.c), m.tau)


class MppiController(_Base):
    """The deployable controller: EKF estimate, learned model."""

    def __init__(self, K: int, m: Model, cfg: MppiConfig = MppiConfig(), spec: Spec = Spec()):
        super().__init__(K, cfg, m, spec)
        self.ekf = Ekf(K, m, cfg, spec.ts)

    def act(self, obs: Obs) -> np.ndarray:
        if obs.fresh.any():
            i = np.flatnonzero(obs.fresh)
            self._reset(i)
            self.ekf.reset(i, obs.theta[i], obs.omega[i])
        else:
            self.ekf.update(obs.theta)
        z = np.stack([self.ekf.th, self.ekf.om, obs.x, obs.v], -1)
        reply = self.step(obs, z, self.ekf.d.copy(), self.m)
        # the EKF to the next sample with the command the Pi applies in this tick (the reply sent `delay` samples ago)
        n = obs.delay.astype(int)
        applied = np.where(n >= 1, self.hist[np.clip(n, 0, self.nmax - 1), np.arange(self.K)], self.hist[0])
        applied = np.where(obs.k >= n, applied, 0.0)
        self.ekf.predict(applied)
        return reply


class MppiTeacher(_Base):
    """The privileged expert: the simulator's true state, plant parameters and disturbance (constant over the horizon),
    no estimator. hist must be the replies actually sent (the student's): pass them to act()."""

    def __init__(self, sim, cfg: MppiConfig = TEACHER):
        p = sim.p
        m = Model(p["w0"].copy(), (p["kappa"] * p["w0"] ** 2 / G).copy(), p["bJ"].copy(), p["coulomb"].copy(), 0.0005)
        super().__init__(sim.K, cfg, m, sim.spec)
        self.sim = sim

    def refresh(self, idx) -> None:
        """New engagements at idx (after sim.restart): their true parameters."""
        p = self.sim.p
        self.m.w0[idx], self.m.bJ[idx], self.m.c[idx] = p["w0"][idx], p["bJ"][idx], p["coulomb"][idx]
        self.m.kc[idx] = p["kappa"][idx] * p["w0"][idx] ** 2 / G
        self._reset(idx)

    def act(self, obs: Obs, hist: np.ndarray | None = None) -> np.ndarray:
        if obs.fresh.any():
            self.refresh(np.flatnonzero(obs.fresh))
        if hist is not None:
            self.hist = hist.copy()
        s = self.sim
        z = np.stack([s.th, s.thd, s.x, s.v], -1)
        return self.step(obs, z, s.dist.copy(), self.m)
