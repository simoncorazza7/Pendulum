"""The rig's REMOTE balance path as a vectorised simulator: K engagements at once, one call per 2 ms tick.

What the PC sees and what it controls are exactly what the UDP protocol carries (docs/remote.md):
  - every tick k the Pi sends SAMPLE k: theta (encoder angle with the upright trim, i.e. the TRUE angle quantised and
    shifted by the unknown upright-reference error), omega (the Pi's BD+LP2 estimate at ctrl.est_fc), x and v (the
    Axis's own position and speed: exact integrals of the commanded acceleration), the engagement's i0;
  - the PC answers each sample with a command; the Pi applies the reply to sample k in tick k + N (remote.delay_ticks,
    constant), clamped to +-a_max; before the first controller sample's reply is due it applies 0; a late reply makes
    it hold the previous command (here: random stalls of 1-3 ticks);
  - the Pi ends the engagement at |theta| > theta_abort or at the soft limit with the braking distance (sup.*).
The plant is py/neuro/rig.py's (pendel.plant: theta'' = w0^2 sin th - k (w0^2/g) a cos th - (b/J) th' - c sgn th',
x'' = a after the Axis cap; 4 semi-implicit substeps per tick), with three additions that the rig has and rig.py
leaves out, each switchable: the 0.5 ms compute delay of the step thread (the first substep still applies the
previous command), the 28 Hz drive-side ripple on the counts (arrival/sim.py's Ripple), and a slow walk of the
upright reference within a run (2026-12-08: "the offset moves between program starts and even between runs").
`kappa` scales the acceleration coupling (the identified w0 and the real lever arm need not agree exactly).

Start states: swing-up hand-overs as the rig delivers them since the coast (logs 2026-11-20 .. 12-08: |theta| 7.2-9.3
deg moving toward upright at 0.75-1.24 rad/s, |x| < 65 mm, |v| < 185 mm/s) and hand catches (sup.theta_engage_deg 4,
sup.omega_engage 0.5). Limits are the config of 2026-12-08 (Stage 0.9 at 70 %): a_max 7 m/s^2, a_brake 7 m/s^2;
balance.v_max 0.42 m/s is NOT enforced by the Pi on a remote command (balance.cpp clamps only +-a_max), so every PC
controller applies it itself (shield.py), as pendel.control.pid_step does.

Nothing here talks to the Pi. NumPy only.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field, replace

import numpy as np

G = 9.81                                   # m/s^2
CPR = 2400                                 # counts/rev (encoder.counts_per_rev)
Q = 2 * math.pi / CPR                      # rad per count


@dataclass(frozen=True)
class Spec:
    """The Pi side (config/pendctl.conf of 2026-12-08) and the simulation's own resolution."""
    ts: float = 0.002                      # s, loop.ts
    substeps: int = 4                      # plant integration steps per tick
    a_max: float = 7.0                     # m/s^2, the Pi's clamp of every reply (balance.a_max)
    axis_a: float = 400000 / (2 * 13333)   # m/s^2, Axis acceleration cap (axis.max_accel)
    axis_v: float = 120000 / (2 * 13333)   # m/s, Axis speed cap (axis.max_speed)
    x_max: float = 0.15                    # m, soft limits about the centre (sup.x_max)
    a_brake: float = 7.0                   # m/s^2 (sup.a_brake)
    t_react: float = 0.006                 # s (sup.t_react)
    brake_margin: float = 0.01             # m (sup.brake_margin)
    theta_abort: float = math.radians(22)  # rad (sup.theta_abort_deg)
    est_fc: float = 14.0                   # Hz, the Pi's velocity estimator (ctrl.est_fc)
    compute_delay: bool = True             # the step thread applies a new command ~0.5 ms into the tick
    extra_lag: float = 0.0                 # s, a further actuation lag no controller knows of (stress test only)
    w0_cfg: float = 4.97                   # rad/s, plant.w0 as the Pi has it (i0 = omega / w0_cfg^2 at a hand-over)

    @property
    def lag(self) -> float:
        """s from the tick's start until its command acts on the cart."""
        return (self.ts / self.substeps if self.compute_delay else 0.0) + self.extra_lag


@dataclass(frozen=True)
class Draw:
    """Ranges every engagement draws its own values from (uniform unless said otherwise)."""
    p_handover: float = 0.7                 # share of swing-up hand-overs; the rest are hand catches
    ho_theta_f_deg: tuple = (7.5, 10.0)     # |theta_f| (the LP2 angle, ~16 ms old) when the gate passed (swingup.theta_sw 10)
    ho_omega: tuple = (0.6, 1.4)            # |theta'| at a hand-over (rad/s), toward upright
    ho_x: float = 0.07                      # +- m
    ho_v: float = 0.2                       # m/s, largest |v| accepted
    gate_v_sw: float = 0.07                 # m/s, |v + g/w0 (theta_f + theta'/w0)| < v_sw (swingup.v_sw)
    gate_u_sw_deg: float = 5.0              # |theta_f + theta'/w0| < u_sw (swingup.u_sw_deg)
    gate_lag: float = 0.016                 # s, theta_f's age: the committed gate (Pi at 071c893) predicts from it
    hc_theta_deg: float = 3.5               # +- deg at a hand catch
    hc_omega: float = 0.4                   # +- rad/s
    hc_x: float = 0.03                      # +- m
    hc_v: float = 0.03                      # +- m/s
    hc_hard: float = 0.0                    # share of the hand catches drawn from the hard corner (training only): falling
                                            # fast (theta, theta' half to full range, one sign) with the cart already on
                                            # the side it must run to; ~8 % of the uniform catches, where PPO failed
    ref_counts: float = 2.5                 # +- counts of upright-reference error (seen: 0 .. ~2 between runs)
    ref_walk: tuple = (0.0, 0.15)           # counts/sqrt(s), random walk of the reference within a run
    w0: tuple = (4.85, 5.10)                # rad/s (plant.w0 4.97 +- ~3 %)
    bJ: tuple = (0.03, 0.08)                # 1/s (plant.bJ 0.054)
    coulomb: tuple = (0.08, 0.25)           # rad/s^2 (plant.coulomb 0.168)
    kappa: tuple = (0.96, 1.04)             # acceleration coupling relative to w0^2/g
    delay: tuple = ((4, 0.7), (5, 0.1), (6, 0.1), (7, 0.1))   # (ticks, probability); remote.delay_ticks 4
    stall_rate: tuple = (0.0, 1.0)          # 1/s, late replies (the Pi holds the previous command)
    stall_ticks: tuple = (1, 3)             # inclusive, ticks held per late reply
    ripple: tuple = (0.0, 1.2)              # counts, peak of the 28 Hz ripple while the cart works (0.9 matches the rig)
    ripple_hz: tuple = (27.8, 28.6)         # Hz
    dist: tuple = (0.0, 0.2)                # rad/s^2, stationary std of a slow disturbance on theta'' (Ornstein-Uhlenbeck)
    dist_tau: tuple = (0.5, 2.0)            # s, its correlation time


# The disturbance is calibrated on the rig's PID balances (scratch study 2026-12-09, 11 local 30 s balances of 12-05..12-08:
# rms x 39-62 mm, sd of the measured angle 0.31-0.48 deg, 8 of 11 swing-ups held at 2 m/s^2 / 0.3 m/s): in this model the
# local PID gives rms x 45 mm, 0.33 deg and 63 % held at 0.10 rad/s^2 (41 mm, 0.29 deg, 70 % at 0.08; 49 mm, 0.35 deg,
# 53 % at 0.12). Without it the simulated sway is half the rig's (28 mm, 0.19 deg). Its size equals the upright reference
# wandering by ~1.5 counts on a 1 s time scale, about the pivot's Coulomb band (+-2.6 counts): stick-slip, a wandering
# offset and whatever else drives the rig's sway.
TRAIN = Draw()
TEST = Draw(dist=(0.06, 0.14), dist_tau=(1.0, 1.0))            # the test sets are fixed draws with their own seeds
TEST_HANDOVER = replace(TEST, p_handover=1.0)
TEST_CATCH = replace(TEST, p_handover=0.0)
HANDOVER = Draw(p_handover=1.0)
CATCH = Draw(p_handover=0.0)
NOMINAL = Draw(ref_counts=0.0, ref_walk=(0.0, 0.0), w0=(4.97, 4.97), bJ=(0.054, 0.054), coulomb=(0.168, 0.168),
               kappa=(1.0, 1.0), delay=((4, 1.0),), stall_rate=(0.0, 0.0), ripple=(0.0, 0.0), dist=(0.0, 0.0))


def handovers(rng: np.random.Generator, K: int, d: Draw = TRAIN, w0: float = 4.97) -> tuple:
    """K swing-up hand-over states (theta, theta', x, v) that pass the Pi's hand-over gate (SwingUpRuntime): the swing
    comes toward upright, theta_f (the angle ~16 ms earlier) has just come inside theta_sw, |u| = |theta_f +
    theta'/w0| < u_sw and the predicted cart speed after the catch |v + g/w0 u| < v_sw. Rejection sampling."""
    out = np.zeros((4, K))
    todo = np.arange(K)
    while len(todo):
        n = len(todo)
        side = np.where(rng.random(n) < 0.5, -1.0, 1.0)
        thf = side * np.radians(rng.uniform(*d.ho_theta_f_deg, n))
        om = -side * rng.uniform(*d.ho_omega, n)
        th = thf + om * d.gate_lag
        uf = thf + om / w0
        v = rng.uniform(-d.gate_v_sw, d.gate_v_sw, n) - G / w0 * uf
        ok = (np.abs(uf) < math.radians(d.gate_u_sw_deg)) & (np.abs(v) <= d.ho_v)
        out[:, todo[ok]] = np.stack([th[ok], om[ok], rng.uniform(-d.ho_x, d.ho_x, int(ok.sum())), v[ok]])
        todo = todo[~ok]
    return tuple(out)


def draw(rng: np.random.Generator, K: int, d: Draw = TRAIN) -> dict:
    """K engagements: plant, sensor, link and start state. Arrays of shape (K,)."""
    u = lambda lo, hi: rng.uniform(lo, hi, K)                                      # noqa: E731
    ho = rng.random(K) < d.p_handover
    hth, hom, hx, hv = handovers(rng, K, d)
    th = np.where(ho, hth, np.radians(u(-d.hc_theta_deg, d.hc_theta_deg)))
    thd = np.where(ho, hom, u(-d.hc_omega, d.hc_omega))
    x = np.where(ho, hx, u(-d.hc_x, d.hc_x))
    v = np.where(ho, hv, u(-d.hc_v, d.hc_v))
    ticks = np.array([t for t, _ in d.delay])
    prob = np.array([p for _, p in d.delay], float)
    delay = rng.choice(ticks, K, p=prob / prob.sum())
    out = {"handover": ho, "th0": th, "thd0": thd, "x0": x, "v0": v,
            "ref": u(-d.ref_counts, d.ref_counts) * Q, "ref_walk": u(*d.ref_walk) * Q,
            "w0": u(*d.w0), "bJ": u(*d.bJ), "coulomb": u(*d.coulomb), "kappa": u(*d.kappa),
            "phase": u(0.0, 1.0), "delay": delay.astype(int),
            "stall_rate": u(*d.stall_rate), "ripple": u(*d.ripple), "ripple_hz": u(*d.ripple_hz),
            "ripple_ph": u(0.0, 2 * math.pi), "dist": u(*d.dist), "dist_tau": u(*d.dist_tau)}
    if d.hc_hard > 0:                       # drawn after everything else: the rest of the draw stays as it was
        hard = ~ho & (rng.random(K) < d.hc_hard)
        sg = np.where(rng.random(K) < 0.5, -1.0, 1.0)
        out["th0"] = np.where(hard, sg * np.radians(u(0.5, 1.0) * d.hc_theta_deg), th)
        out["thd0"] = np.where(hard, sg * u(0.5, 1.0) * d.hc_omega, thd)
        out["x0"] = np.where(hard, sg * u(-0.3, 1.0) * d.hc_x, x)
    return out


def take(ics: dict, idx) -> dict:
    """The engagements idx of a draw."""
    return {k: (np.asarray(v)[idx] if np.ndim(v) else v) for k, v in ics.items()}


def bdlp2(ts: float, fc: float) -> tuple:
    """pendel.estimators.BdLp2's low-pass: (b0, b1, b2, a1, a2) (bilinear, prewarped Butterworth)."""
    k = math.tan(math.pi * fc * ts)
    n = 1 / (1 + math.sqrt(2) * k + k * k)
    b0 = k * k * n
    return b0, 2 * b0, b0, 2 * (k * k - 1) * n, (1 - math.sqrt(2) * k + k * k) * n


def brake_stop(v, spec: Spec):
    """The supervisor's stopping distance (core::stopDistance; the Axis cap never binds below 2.4 m/s at 7 m/s^2)."""
    return v * v / (2 * spec.a_brake) + np.abs(v) * spec.t_react + spec.brake_margin


@dataclass
class Obs:
    """SAMPLE k as the PC receives it, per engagement. fresh: the first sample of an engagement (the PC resets its
    controller on the new epoch); i0: the Pi's integrator pre-load for the engagement (theta'/w0^2 at a hand-over);
    delay: remote.delay_ticks (from PARAMS); k: samples since the engagement started (0 for a fresh one)."""
    theta: np.ndarray
    omega: np.ndarray
    x: np.ndarray
    v: np.ndarray
    fresh: np.ndarray
    i0: np.ndarray
    delay: np.ndarray
    k: np.ndarray


@dataclass
class Stats:
    """Per engagement, accumulated while it runs (finalised at its end)."""
    t: np.ndarray            # s survived
    reason: np.ndarray       # 0 running / reached t_max, 1 theta_abort, 2 soft limit
    th2: np.ndarray          # sum theta^2 after t_settle (true angle)
    x2: np.ndarray           # sum x^2 after t_settle
    n_settle: np.ndarray     # ticks counted after t_settle
    xmax: np.ndarray         # max |x| (whole engagement)
    abs_a: np.ndarray        # sum |a applied|
    tv_a: np.ndarray         # sum |a_k - a_k-1| (total variation of the applied command)
    b28: np.ndarray          # sum of the squared 28 Hz band of the applied command
    thm1: np.ndarray         # sum of the measured angle (the PC's theta) after t_settle
    thm2: np.ndarray         # sum of its square
    om2: np.ndarray          # sum of the Pi's omega^2 after t_settle
    n: np.ndarray            # ticks
    held: np.ndarray         # ticks held by a late reply


class RigSim:
    """K remote engagements. Usage per tick: obs = sim.obs; reply = controller(obs); sim.tick(reply).

    tick() applies the reply of this sample (into the delay line), runs the plant one tick, checks the Pi's aborts
    and produces the next sample in sim.obs. Ended engagements are frozen (alive False) unless auto_reset, which
    starts a new engagement there at once (a fresh sample; their stats go to self.done_stats first).
    """

    def __init__(self, ics: dict, spec: Spec = Spec(), t_max: float = 30.0, t_settle: float = 2.0,
                 auto_reset: Draw | None = None, seed: int = 0, ripple: bool = True, ref_walk: bool = True):
        self.spec, self.t_max, self.t_settle = spec, t_max, t_settle
        self.auto = auto_reset
        self.rng = np.random.default_rng(seed)
        self.use_ripple, self.use_walk = ripple, ref_walk
        self.p = {k: np.array(v, copy=True) if np.ndim(v) else v for k, v in ics.items()}
        self.K = len(self.p["th0"])
        self.D = 8                                                          # delay line length (delays up to 7)
        if int(np.max(self.p["delay"])) >= self.D:
            raise ValueError("delay above 7 ticks")
        self.co = bdlp2(spec.ts, spec.est_fc)
        w = 2 * math.pi * 28.2 * spec.ts                                    # 28 Hz band-pass (RBJ, Q 2) for the metric
        al = math.sin(w) / (2 * 2.0)
        self.bp = (al / (1 + al), 0.0, -al / (1 + al), -2 * math.cos(w) / (1 + al), (1 - al) / (1 + al))
        K = self.K
        z = lambda: np.zeros(K)                                             # noqa: E731
        self.th, self.thd, self.x, self.v = z(), z(), z(), z()
        self.ref = z()
        self.buf = np.zeros((self.D, K))
        self.k = np.zeros(K, int)
        self.a_app = z()                                                    # command applied in the last tick
        # substep s of a tick applies the command of `lag_idx[s]` ticks ago (0 = this tick's; the lag of spec.lag)
        h = spec.ts / spec.substeps
        self.lag_idx = [max(0, math.ceil((spec.lag - s * h) / spec.ts - 1e-9)) for s in range(spec.substeps)]
        self.app_hist = np.zeros((max(self.lag_idx) + 1, K))              # commands applied, newest first
        self.hold = np.zeros(K, int)
        self.abar, self.rt = z(), z()                                       # ripple activity low-pass, ripple clock
        self.dist = z()                                                     # rad/s^2, the slow disturbance on theta''
        self.cnt_prev = z()
        self.e = np.zeros((4, K))                                           # estimator x1, x2, y1, y2
        self.bpz = np.zeros((4, K))                                         # 28 Hz band-pass state of the metric
        self.alive = np.ones(K, bool)
        self.stats = Stats(*(z() for _ in range(14)))
        self.done_stats: list[dict] = []
        self.obs = None
        self._start(np.arange(K))

    # --- engagements -------------------------------------------------------------------------------------------------
    def _start(self, idx: np.ndarray) -> None:
        p, sp = self.p, self.spec
        self.th[idx], self.thd[idx] = p["th0"][idx], p["thd0"][idx]
        self.x[idx], self.v[idx] = p["x0"][idx], p["v0"][idx]
        self.ref[idx] = p["ref"][idx]
        self.buf[:, idx] = 0.0
        self.k[idx] = 0
        self.a_app[idx] = 0.0
        self.app_hist[:, idx] = 0.0
        self.hold[idx] = 0
        self.abar[idx] = 0.0
        self.rt[idx] = 0.0
        self.dist[idx] = p["dist"][idx] * self.rng.standard_normal(len(idx))   # stationary from the start
        rip = self._ripple_counts(idx)
        self.cnt_prev[idx] = np.floor((self.th[idx] - self.thd[idx] * sp.ts) / Q + p["phase"][idx] + rip)
        for j in range(4):
            self.e[j, idx] = self.thd[idx]                                  # the Pi's estimator runs all the time: warm
        self.bpz[:, idx] = 0.0
        self.alive[idx] = True
        for f in self.stats.__dataclass_fields__:
            getattr(self.stats, f)[idx] = 0.0
        if self.obs is None:
            self.obs = Obs(*(np.zeros(self.K) for _ in range(4)), np.zeros(self.K, bool), np.zeros(self.K),
                           p["delay"].copy(), np.zeros(self.K, int))
        self._measure(idx, fresh=True)

    def _ripple_counts(self, idx):
        if not self.use_ripple:
            return 0.0
        p = self.p
        act = np.clip((self.abar[idx] - 0.35) / 0.45, 0.0, 1.0)
        return p["ripple"][idx] * act * np.sin(2 * math.pi * p["ripple_hz"][idx] * self.rt[idx] + p["ripple_ph"][idx])

    def _measure(self, idx, fresh: bool) -> None:
        """The sample of the current state: counts, the Pi's estimator, the angle with the trim."""
        p, sp, o = self.p, self.spec, self.obs
        cnt = np.floor(self.th[idx] / Q + p["phase"][idx] + self._ripple_counts(idx))
        xin = (cnt - self.cnt_prev[idx]) * Q / sp.ts
        self.cnt_prev[idx] = cnt
        b0, b1, b2, a1, a2 = self.co
        x1, x2, y1, y2 = self.e[:, idx]
        y = b0 * xin + b1 * x1 + b2 * x2 - a1 * y1 - a2 * y2
        self.e[:, idx] = np.stack([xin, x1, y, y1])
        o.theta[idx] = (cnt - p["phase"][idx] + 0.5) * Q - self.ref[idx]
        o.omega[idx] = y
        o.x[idx], o.v[idx] = self.x[idx], self.v[idx]
        o.fresh[idx] = fresh
        o.k[idx] = self.k[idx]
        if fresh:
            ho = p["handover"][idx]
            o.i0[idx] = np.where(ho, y / sp.w0_cfg ** 2, 0.0)              # the Pi's pre-load (swing-up hand-over)
            o.delay[idx] = p["delay"][idx]

    # --- one tick ----------------------------------------------------------------------------------------------------
    def tick(self, reply: np.ndarray) -> np.ndarray:
        """Apply the PC's reply to the current sample; advance one tick. Returns the engagements that ended in this tick."""
        sp, p = self.spec, self.p
        K = self.K
        cols = np.arange(K)
        a = np.asarray(reply, float)
        if a.shape != (K,):
            raise ValueError(f"reply shape {a.shape}, want ({K},)")
        a = np.where(np.isfinite(a), a, 0.0)
        self.buf[self.k % self.D, cols] = a
        d = p["delay"]
        due = self.buf[(self.k - d) % self.D, cols]
        new = np.where(self.k >= d, due, 0.0)                               # nothing in flight before the first reply
        if np.any(p["stall_rate"] > 0):
            start = (self.hold == 0) & (self.rng.random(K) < p["stall_rate"] * sp.ts) & (self.k >= d)
            self.hold = np.where(start, self.rng.integers(1, 4, K), self.hold)
            held = self.hold > 0
            new = np.where(held, self.a_app, new)
            self.stats.held += held & self.alive
            self.hold = np.maximum(self.hold - 1, 0)
        new = np.clip(new, -sp.a_max, sp.a_max)                             # the Pi's clamp of every reply
        prev = self.a_app
        # plant: 4 semi-implicit substeps; with the compute delay the first one still applies the previous command
        # (spec.lag: each substep applies the command of lag_idx[s] ticks ago)
        h = sp.ts / sp.substeps
        th, thd, x, v = self.th, self.thd, self.x, self.v
        w2 = p["w0"] ** 2
        kc = p["kappa"] * w2 / G
        bJ, cf = p["bJ"], p["coulomb"]
        ah = np.concatenate([new[None, :], self.app_hist[:-1]], 0) if len(self.app_hist) > 1 else new[None, :]
        for s in range(sp.substeps):
            a_s = ah[self.lag_idx[s]]
            cap = sp.axis_a * np.maximum(0.0, 1.0 - np.abs(v) / sp.axis_v)
            a_r = np.minimum(cap, np.maximum(-cap, a_s))
            acc = w2 * np.sin(th) - kc * a_r * np.cos(th) - bJ * thd - cf * np.sign(thd) + self.dist
            th = th + thd * h + 0.5 * acc * h * h
            thd = thd + acc * h
            x = x + v * h + 0.5 * a_r * h * h
            v = v + a_r * h
        al = self.alive
        self.th, self.thd = np.where(al, th, self.th), np.where(al, thd, self.thd)
        self.x, self.v = np.where(al, x, self.x), np.where(al, v, self.v)
        self.a_app = np.where(al, new, self.a_app)
        self.app_hist = np.where(al, ah, self.app_hist) if len(self.app_hist) > 1 else self.app_hist
        # stats of this tick
        st = self.stats
        st.n += al
        st.abs_a += np.where(al, np.abs(new), 0.0)
        st.tv_a += np.where(al & (self.k > 0), np.abs(new - prev), 0.0)
        b0, _, b2, a1, a2 = self.bp
        x1, x2, y1, y2 = self.bpz
        yb = b0 * new + b2 * x2 - a1 * y1 - a2 * y2
        self.bpz = np.stack([new, x1, yb, y1])
        st.b28 += np.where(al, yb * yb, 0.0)
        settled = al & ((self.k + 1) * sp.ts >= self.t_settle)
        st.th2 += np.where(settled, self.th ** 2, 0.0)
        st.x2 += np.where(settled, self.x ** 2, 0.0)
        st.n_settle += settled
        st.xmax = np.maximum(st.xmax, np.where(al, np.abs(self.x), 0.0))
        # ripple activity, reference walk, clock
        if self.use_ripple:
            self.abar += (sp.ts / 0.3) * (np.abs(new) - self.abar)
            self.rt += sp.ts
        if self.use_walk and np.any(p["ref_walk"] > 0):
            self.ref += p["ref_walk"] * math.sqrt(sp.ts) * self.rng.standard_normal(K) * al
        if np.any(p["dist"] > 0):
            r = sp.ts / p["dist_tau"]
            self.dist += -r * self.dist + p["dist"] * np.sqrt(2 * r) * self.rng.standard_normal(K)
        self.k += 1
        # the Pi's aborts
        stop = brake_stop(self.v, sp)
        fail_th = np.abs(self.th) > sp.theta_abort
        fail_x = ((np.abs(self.x) >= sp.x_max) | ((self.v > 0) & (self.x + stop >= sp.x_max))
                  | ((self.v < 0) & (self.x - stop <= -sp.x_max)))
        timeout = self.k * sp.ts >= self.t_max - 1e-9
        ended = al & (fail_th | fail_x | timeout)
        st.reason = np.where(ended & fail_th, 1.0, np.where(ended & fail_x & ~fail_th, 2.0, st.reason))
        st.t = np.where(al, self.k * sp.ts, st.t)
        self.alive = al & ~ended
        self.ended = ended
        self.failed = ended & (fail_th | fail_x)
        # the next sample (also for frozen engagements, harmlessly)
        live = np.flatnonzero(self.alive)
        self._measure(live, fresh=False)
        st.thm1 += np.where(settled & self.alive, self.obs.theta, 0.0)
        st.thm2 += np.where(settled & self.alive, self.obs.theta ** 2, 0.0)
        st.om2 += np.where(settled & self.alive, self.obs.omega ** 2, 0.0)
        if self.auto is not None and ended.any():
            idx = np.flatnonzero(ended)
            self.done_stats.append(self.summary(idx))
            new_p = draw(self.rng, len(idx), self.auto)
            for key, val in new_p.items():
                self.p[key][idx] = val
            self._start(idx)
        return ended

    def restart(self, idx, d: Draw) -> None:
        """New engagements (fresh draws from d) in place of the engagements idx."""
        idx = np.asarray(idx)
        if not len(idx):
            return
        new_p = draw(self.rng, len(idx), d)
        for key, val in new_p.items():
            if np.ndim(self.p[key]):
                self.p[key][idx] = val
        self._start(idx)

    # --- results -----------------------------------------------------------------------------------------------------
    def summary(self, idx=None) -> dict:
        """Per-engagement results (arrays) for the engagements idx (all by default)."""
        st = self.stats
        idx = np.arange(self.K) if idx is None else np.asarray(idx)
        n = np.maximum(st.n[idx], 1)
        ns = np.maximum(st.n_settle[idx], 1)
        T = np.maximum(st.t[idx], self.spec.ts)
        return {"t": st.t[idx].copy(), "reason": st.reason[idx].copy(),
                "survived": (st.t[idx] >= self.t_max - 1e-9) & (st.reason[idx] == 0),
                "rms_th_deg": np.degrees(np.sqrt(st.th2[idx] / ns)), "rms_x": np.sqrt(st.x2[idx] / ns),
                "settled": st.n_settle[idx] > 0, "xmax": st.xmax[idx].copy(), "mean_abs_a": st.abs_a[idx] / n,
                "tv_a": st.tv_a[idx] / T, "a28": np.sqrt(st.b28[idx] / n), "held": st.held[idx].copy(),
                "handover": np.asarray(self.p["handover"])[idx].copy(), "delay": np.asarray(self.p["delay"])[idx].copy(),
                "ref_counts": np.asarray(self.p["ref"])[idx] / Q,
                "sd_thm_deg": np.degrees(np.sqrt(np.maximum(st.thm2[idx] / ns - (st.thm1[idx] / ns) ** 2, 0.0))),
                "mean_thm_counts": st.thm1[idx] / ns / Q, "rms_om": np.sqrt(st.om2[idx] / ns)}


def run(controller, ics: dict, spec: Spec = Spec(), t_max: float = 30.0, trace: int | None = None, **kw) -> dict:
    """Closed loop of a controller (act(obs) -> replies, with its own resets on obs.fresh) over the engagements of a
    draw, each until it ends or t_max. Returns RigSim.summary() (+ 'trace' of engagement `trace`: t, theta, x, v,
    a_app, reply)."""
    sim = RigSim(ics, spec, t_max=t_max, **kw)
    n = int(round(t_max / spec.ts))
    rec = {"t": [], "theta": [], "x": [], "v": [], "a_app": [], "reply": [], "theta_meas": []} if trace is not None else None
    for _ in range(n):
        reply = controller.act(sim.obs)
        if rec is not None:
            j = trace
            rec["theta_meas"].append(sim.obs.theta[j])
            rec["reply"].append(reply[j])
        sim.tick(reply)
        if rec is not None:
            rec["t"].append(sim.k[j] * spec.ts)
            rec["theta"].append(sim.th[j])
            rec["x"].append(sim.x[j])
            rec["v"].append(sim.v[j])
            rec["a_app"].append(sim.a_app[j])
        if not sim.alive.any():
            break
    out = sim.summary()
    if rec is not None:
        out["trace"] = {k: np.array(v) for k, v in rec.items()}
    return out


def table_row(name: str, r: dict) -> str:
    """One markdown row of the standard result columns."""
    K = len(r["t"])
    surv = r["survived"]
    lost2 = ~surv & (r["t"] < 2.0)
    soft = r["reason"] == 2
    ok = surv if surv.any() else np.ones(K, bool)
    med = lambda a: float(np.median(a[ok])) if ok.any() else float("nan")   # noqa: E731
    return (f"| {name} | {int(surv.sum())} / {K} ({100 * surv.mean():.0f} %) | {int(lost2.sum())} | {int(soft.sum())} | "
            f"{med(r['rms_th_deg']):.2f} | {1e3 * med(r['rms_x']):.0f} | {1e3 * med(r['xmax']):.0f} | "
            f"{med(r['mean_abs_a']):.2f} | {med(r['tv_a']):.1f} | {med(r['a28']):.3f} |")


TABLE_HEAD = ("| controller | survived | lost < 2 s | soft limit | rms θ (°) | rms x (mm) | max |x| (mm) | mean |a| (m/s²) "
              "| Σ|Δa| / s (m/s² per s) | 28 Hz band of a (m/s² rms) |\n|---|---|---|---|---|---|---|---|---|---|")
