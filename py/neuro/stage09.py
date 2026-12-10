"""ENS3 networks at the Stage 0.9 limits (a_max 7 m/s^2, v_max 0.42 m/s, brakes 7 m/s^2), on the remote path as
py/ml/env.py simulates it. A separate method beside py/neuro/rig.py (which stays the model of the 2 m/s^2 / 0.3 m/s
networks, rig4_*): nothing in rig.py, net.py, ens3.py or py/remote_neuro.py changes.

What is new against the deployed rig4_budget_seeded network (docs/neuro_sim.md section 8):
  - the command is a = 7 m/s^2 * u and goes through the Pi PID's own output chain (ml/shield.py: the 28.2 Hz notch,
    the v_max 0.42 m/s taper, +-7), as every learned controller of docs/ml_controllers.md does;
  - the network acts from the first sample of an engagement, swing-up hand-overs included (|theta| up to 10 deg at
    up to 1.4 rad/s): no PID catch;
  - optional 5th input: a clipped integral of the cart position, reset at each engagement, the network's equivalent of
    the PID's cart integral (the 12-08 14:00 rig runs ended at the soft limit on an upright offset the network had no
    integral against);
  - evolved on ml/env.py's engagements: 70 % hand-overs, a +-2.5-count upright-reference error that also walks, the
    slow disturbance, late replies, delays 4-7, the 28 Hz ripple on the counts, the 0.5 ms compute delay.

Inputs (n_in 4 or 5), all from the SAMPLE packet the PC receives:
  x / 0.15 m, theta / 12 deg, v / 0.42 m/s, omega / 12 deg, [clip(integral of x dt / 0.1 m s, +-1)]
One network update every `every` samples (1: 500 Hz, 5: 100 Hz as the rig4 networks), the command held in between;
the shield runs every sample. NumPy only; nothing here talks to the Pi.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

from ml.env import RigSim, Spec
from ml.shield import Shield

from .net import Batch, Genome

X_SCALE = 0.15                 # m (sup.x_max)
TH_SCALE = math.pi / 15        # rad (12 deg), angle and omega
V_SCALE = 0.42                 # m/s (balance.v_max)
I_SCALE = 0.1                  # m s, cart integral
A_SCALE = 7.0                  # m/s^2 per unit of u (balance.a_max)


class NetPolicy:
    """P networks x K engagements as one ml.env controller over P*K columns (column p*K + k: network p, engagement k).
    act(obs) -> replies; resets activities, integral and shield on obs.fresh."""

    def __init__(self, genomes: list, K: int, every: int = 1, a_scale: float = A_SCALE, shield: bool = True):
        self.batch = Batch(genomes)
        self.P, self.K, self.every = self.batch.P, K, every
        if self.batch.n_in not in (4, 5):
            raise ValueError("a Stage 0.9 network has 4 or 5 inputs")
        self.n_in = self.batch.n_in
        self.a_scale = a_scale
        N = self.P * K
        self.act_ = self.batch.reset(K)
        self.integ = np.zeros(N)
        self.u = np.zeros(N)
        self.shield = Shield(N) if shield else None
        self.ts = 0.002

    def act(self, obs) -> np.ndarray:
        P, K = self.P, self.K
        if obs.fresh.any():
            idx = np.flatnonzero(obs.fresh)
            pi, ki = idx // K, idx % K
            self.act_[pi, ki, :] = 0.0
            self.integ[idx] = 0.0
            self.u[idx] = 0.0
            if self.shield is not None:
                self.shield.reset(idx)
        self.integ = np.clip(self.integ + obs.x * self.ts, -I_SCALE, I_SCALE)
        dec = (obs.k % self.every) == 0
        if dec.any():
            feats = [obs.x / X_SCALE, obs.theta / TH_SCALE, obs.v / V_SCALE, obs.omega / TH_SCALE]
            if self.n_in == 5:
                feats.append(self.integ / I_SCALE)
            inp = np.stack(feats, axis=-1).reshape(P, K, self.n_in)
            new = self.batch.step(self.act_, inp)
            d = dec.reshape(P, K)
            self.act_ = np.where(d[..., None], new, self.act_)
            self.u = np.where(dec, self.batch.command(self.act_).reshape(-1), self.u)
        a = self.a_scale * self.u
        return self.shield.apply(a, obs.v) if self.shield is not None else np.clip(a, -7.0, 7.0)


class TiledRng:
    """Common random numbers: a draw of size P*Kb is Kb numbers tiled P times, so every network meets the same late
    replies, reference walk and disturbance on the same engagement. Other sizes pass through."""

    def __init__(self, seed: int, P: int, Kb: int):
        self.r = np.random.default_rng(seed)
        self.P, self.Kb = P, Kb

    def _t(self, f, n, *a):
        if n == self.P * self.Kb:
            return np.tile(f(*a, self.Kb), self.P)
        return f(*a, n)

    def random(self, n):
        return self._t(self.r.random, n)

    def standard_normal(self, n):
        return self._t(self.r.standard_normal, n)

    def integers(self, lo, hi, n):
        return self._t(lambda k: self.r.integers(lo, hi, k), n)


def tile(ics: dict, P: int) -> dict:
    return {k: (np.tile(np.asarray(v), P) if np.ndim(v) else v) for k, v in ics.items()}


@dataclass(frozen=True)
class Costs:
    n: float = 0.005            # per neuron (outputs + hidden)
    s: float = 0.001            # per synapse
    a: float = 0.5              # per m/s^2 of mean |a| above a_budget
    a_budget: float = 0.25      # the retuned PID's mean |a| on the test hand-overs (docs/ml_controllers.md section 6)
    tv: float = 0.005           # per m/s^2 per s of command total variation above tv_budget
    tv_budget: float = 16.0     # the retuned PID's 15.4


def rollout(genomes: list, ics: dict, seed: int, t_max: float, every: int, spec: Spec = Spec()) -> dict:
    """Every network on every engagement of ics (common random numbers). Returns (P, K) arrays: perf (the paper's
    performance with the rig's limits, as rig.run: mean over t_max of 0.5 (1 - |theta|/theta_abort) + 0.5 (1 - |x|/x_max)
    while alive, so 1 is perfect and a fall at t costs the rest), survived, t, mean_abs_a, tv_a, rms_x, rms_th_deg."""
    P, Kb = len(genomes), len(ics["th0"])
    sim = RigSim(tile(ics, P), spec, t_max=t_max)
    sim.rng = TiledRng(seed, P, Kb)
    # _start drew the first disturbance with the untiled generator: redo it with the tiled one
    sim.dist[:] = sim.p["dist"] * sim.rng.standard_normal(P * Kb)
    pol = NetPolicy(genomes, Kb, every)
    perf = np.zeros(P * Kb)
    n = int(round(t_max / spec.ts))
    for _ in range(n):
        al = sim.alive.copy()
        sim.tick(pol.act(sim.obs))
        ok = al & sim.alive
        perf += np.where(ok, 0.5 * (1 - np.abs(sim.th) / spec.theta_abort) + 0.5 * (1 - np.abs(sim.x) / spec.x_max), 0.0)
        if not sim.alive.any():
            break
    s = sim.summary()
    out = {"perf": perf / n}
    for k in ("survived", "t", "mean_abs_a", "tv_a", "rms_x", "rms_th_deg", "a28", "reason"):
        out[k] = np.asarray(s[k], float)
    return {k: v.reshape(P, Kb) for k, v in out.items()}


def fitness(genomes: list, r: dict, c: Costs) -> np.ndarray:
    nn = np.array([g.n_neurons() for g in genomes], float)
    ns = np.array([g.n_synapses() for g in genomes], float)
    A, TV = r["mean_abs_a"].mean(1), r["tv_a"].mean(1)
    return (r["perf"].mean(1) - c.n * nn - c.s * ns - c.a * np.maximum(0.0, A - c.a_budget)
            - c.tv * np.maximum(0.0, TV - c.tv_budget))


def from_rig4(g: Genome, n_in: int = 4) -> Genome:
    """A rig4 network (a = 2 u, v / 0.3) re-expressed for a = 7 u and v / 0.42 with the same small-signal command:
    every input weight and the output bias times 2/7, the speed weight also times 0.42/0.3; recurrent weights stay
    (in the linear range they act on the already scaled activity). n_in 5 adds the integral input, unconnected."""
    if g.n_in != 4 or g.cls != "t":
        raise ValueError("needs a 4-input class-t rig network")
    out = g.n_in                                     # unit 4, the output
    k = 2.0 / 7.0
    w = {}
    for (i, j), v in g.w.items():
        if j < 4:
            v = v * k * (0.42 / 0.3 if j == 2 else 1.0)
        w[(i, j)] = v
    bias = {i: (v * k if i == out else v) for i, v in g.bias.items()}
    h = list(g.hidden)
    if n_in == 5:                                    # inputs 0..4, the output becomes unit 5, hidden ids shift by one
        sh = lambda u: u if u < 4 else u + 1         # noqa: E731
        w = {(sh(i), sh(j)): v for (i, j), v in w.items()}
        bias = {sh(i): v for i, v in bias.items()}
        h = [sh(u) for u in h]
    ng = Genome(n_in, "t", h, bias, w, {"from": "rig4 rescaled"})
    ng.check()
    return ng
