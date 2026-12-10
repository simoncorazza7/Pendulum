"""Algorithm 1: proximal policy optimisation (PPO) in a domain-randomised simulation of the remote path.

Model-free deep reinforcement learning. The policy never sees a model of the rig: it learns from millions of simulated
engagements (ml/env.py) in which every engagement draws its own plant, sensor, link and start state (env.TRAIN), so
what it learns has to work for all of them. It runs on the PC as the remote controller (py/remote_ppo.py). The PC's
compute goes into the training: rollout workers on all cores, the update on BLAS threads.

  actor   features.Features (19 numbers from the samples received and the replies sent) -> MLP 128-128 tanh -> u;
          command a = 7 clip(u, -1, 1) every M = 5 ticks (100 Hz), held in between, then shield.Shield (notch,
          v_max taper, +-7 m/s^2): policy.PolicyController
  critic  the same features plus the simulator's privileged state (true angle and rate, cart, the disturbance, the
          upright-reference error, the plant's parameters, the delay, the replies in flight) -> MLP 256-256 -> value.
          An asymmetric actor-critic: the critic exists only in training, so it may know what the rig never tells the PC.
  reward  per decision: an alive bonus shaped by the true angle, the cart position and speed, the angular rate and the
          command, minus a smoothness term; a failure (the Pi's theta abort or soft limit with braking distance) ends
          the engagement with a penalty
  PPO     clipped surrogate, GAE(lambda), advantage normalisation, adaptive learning rate on the KL divergence (the rule
          of RSL-RL), time-outs bootstrapped, running observation normalisers (frozen into the policy file).

Usage (from py/):  python -m ml.ppo train --out ml/runs/ppo_a [--iters 300 --workers 6]
                   python -m ml.ppo train --out ml/runs/ppo_b --init ml/runs/ppo_a/state.json --p_handover 0.5 ...
                   python -m ml.ppo eval ml/policies/ppo.json
Continuing a run (--init): --std_init restarts the exploration noise, --p_hard draws that share of the hand catches
from the hard corner (env.Draw.hc_hard). The runs behind ml/policies/ppo.json: docs/ml_controllers.md section 3.
"""

from __future__ import annotations

import argparse
import csv
import json
import math
import multiprocessing as mp
import os
import time
from concurrent.futures import ThreadPoolExecutor
from dataclasses import asdict, dataclass, replace

import numpy as np

from .env import TEST_CATCH, TEST_HANDOVER, TRAIN, RigSim, Spec, brake_stop, draw, run
from .features import B_S, N_FEAT, OM_S, TH_S, V_S, X_S, Features
from .nn import MLP, Adam, Normaliser, save
from .policy import PolicyController
from .shield import Shield

LOG2PI = math.log(2 * math.pi)
A_SCALE = 7.0                                       # m/s^2 per unit of u (balance.a_max)
N_PRIV = 24


@dataclass
class Config:
    # rollouts
    K: int = 1024                  # engagements per worker
    workers: int = 6               # rollout processes (0: in this process)
    M: int = 5                     # ticks per decision (100 Hz)
    T: int = 64                    # decisions per worker per iteration
    ep_len: tuple = (4.0, 20.0)    # s: training engagements are cut after U(lo, hi) (bootstrapped, not a failure)
    p_handover: float = 0.7        # share of swing-up hand-overs among the training engagements (env.TRAIN's)
    p_hard: float = 0.0            # share of the hand catches from the hard corner (env.Draw.hc_hard)
    # reward (per decision; alive * shaped - smoothness; a failure adds -fail and ends the engagement)
    alive: float = 0.05
    s_th: float = 0.2              # rad
    s_x: float = 0.15              # m
    s_v: float = 0.42              # m/s
    s_om: float = 2.0              # rad/s
    w_th: float = 1.0
    w_x: float = 1.0
    w_v: float = 0.2
    w_om: float = 0.05
    w_a: float = 0.05
    w_du: float = 0.2              # (u - u_prev)^2, per decision
    w_tv: float = 0.0              # |u - u_prev|, per decision (the total variation of the command: sparse changes)
    fail: float = 2.0
    # PPO
    gamma: float = 0.995           # per decision: a 2 s horizon
    lam: float = 0.95
    clip: float = 0.2
    epochs: int = 5
    minibatch: int = 16384
    lr: float = 3e-4               # actor, adapted to the KL target
    lr_critic: float = 5e-4
    chunks: int = 4                # threads per network in the update
    kl_target: float = 0.01
    ent: float = 0.0
    log_std0: float = math.log(0.15)
    actor_hidden: tuple = (128, 128)
    critic_hidden: tuple = (256, 256)
    iters: int = 300
    eval_every: int = 10
    eval_n: tuple = (256, 128)     # validation hand-overs and catches (TEST ranges, seeds 3001 / 3002; the test sets
    eval_t: float = 20.0           # of evaluate.py are 1001 / 1002)
    seed: int = 0
    init: str = ""                 # a state.json to continue from (fine-tuning)
    std_init: float = 0.0          # > 0: restart the exploration std at this value when continuing (else keep it)


def privileged(sim: RigSim, feats: Features) -> np.ndarray:
    """(K, N_PRIV): what only the simulator knows (scaled to ~[-1, 1])."""
    p, sp = sim.p, sim.spec
    stop = brake_stop(sim.v, sp)
    margin = np.minimum(sp.x_max - sim.x - np.where(sim.v > 0, stop, 0.0), sp.x_max + sim.x - np.where(sim.v < 0, stop, 0.0))
    cols = [sim.th / TH_S, sim.thd / OM_S, sim.x / X_S, sim.v / V_S, sim.dist / 0.2, sim.ref / B_S,
            (p["w0"] - 4.97) / 0.15, (p["bJ"] - 0.055) / 0.025, (p["coulomb"] - 0.165) / 0.085, (p["kappa"] - 1.0) / 0.04,
            p["delay"] / 7.0, sim.a_app / A_SCALE, (sim.hold > 0).astype(float), p["stall_rate"], p["ripple"],
            margin / sp.x_max, np.minimum(sim.k * sp.ts, 2.0) / 2.0]
    return np.concatenate([np.stack(cols, 1), feats.pred.hist.T / A_SCALE], 1)


def tick_reward(sim: RigSim, c: Config) -> np.ndarray:
    cost = (c.w_th * (sim.th / c.s_th) ** 2 + c.w_x * (sim.x / c.s_x) ** 2 + c.w_v * (sim.v / c.s_v) ** 2
            + c.w_om * (sim.thd / c.s_om) ** 2 + c.w_a * (sim.a_app / A_SCALE) ** 2)
    return np.maximum(0.0, 1.0 - cost)


def make_mlp(W, b) -> MLP:
    m = MLP.__new__(MLP)
    m.W, m.b = list(W), list(b)
    m.sizes = [W[0].shape[0]] + [w.shape[1] for w in W]
    return m


# --- rollouts ----------------------------------------------------------------------------------------------------------
class Rollout:
    """cfg.K training engagements that run on across iterations; run() collects T decisions of each."""

    def __init__(self, cfg: Config, seed: int):
        self.cfg = cfg
        self.rng = np.random.default_rng(seed)
        K = cfg.K
        self.draws = replace(TRAIN, p_handover=cfg.p_handover, hc_hard=cfg.p_hard)
        self.sim = RigSim(draw(self.rng, K, self.draws), Spec(), t_max=1e9, seed=seed + 7919)
        self.feats = Features(K)
        self.shield = Shield(K)
        self.dec = np.zeros(K, int)
        self.len = self._lengths(K)
        self.f = self.feats.update(self.sim.obs).copy()
        self.priv = privileged(self.sim, self.feats)

    def _lengths(self, n: int) -> np.ndarray:
        lo, hi = self.cfg.ep_len
        return np.round(self.rng.uniform(lo, hi, n) / (self.cfg.M * self.sim.spec.ts)).astype(int)

    def run(self, W, b, mean, var, log_std: float, T: int) -> dict:
        cfg, sim, K = self.cfg, self.sim, self.cfg.K
        actor = make_mlp(W, b)
        std = math.exp(log_std)
        sd = np.sqrt(var + 1e-8)
        out = {k: np.zeros((T, K), np.float32) for k in ("u", "logp", "mu", "r")}
        out["f"] = np.zeros((T, K, N_FEAT), np.float32)
        out["priv"] = np.zeros((T, K, N_PRIV), np.float32)
        out["done"] = np.zeros((T, K), bool)
        out["timeout"] = np.zeros((T, K), bool)
        ends = []
        for t in range(T):
            x = np.clip((self.f - mean) / sd, -10.0, 10.0)
            mu = actor.forward(x)[:, 0].astype(float)
            u = mu + std * self.rng.standard_normal(K)
            logp = -0.5 * ((u - mu) / std) ** 2 - log_std - 0.5 * LOG2PI
            uc = np.clip(u, -1.0, 1.0)
            u_prev = self.feats.u_prev.copy()
            a_cmd = A_SCALE * uc
            r = np.zeros(K)
            failed = np.zeros(K, bool)
            for m in range(cfg.M):
                if m:
                    self.feats.update(sim.obs)
                reply = self.shield.apply(a_cmd, sim.obs.v)
                self.feats.push(reply, uc if m == 0 else None)
                al = sim.alive.copy()
                sim.tick(reply)
                r += np.where(al, tick_reward(sim, cfg), 0.0)
                failed |= sim.failed
            du = uc - u_prev
            r = cfg.alive * (r / cfg.M - cfg.w_du * du * du - cfg.w_tv * np.abs(du)) - cfg.fail * failed
            self.dec += 1
            timeout = ~failed & (self.dec >= self.len)
            done = failed | timeout
            out["f"][t], out["priv"][t] = self.f, self.priv
            out["u"][t], out["logp"][t], out["mu"][t], out["r"][t] = u, logp, mu, r
            out["done"][t], out["timeout"][t] = done, timeout
            idx = np.flatnonzero(done)
            if len(idx):
                ends.append(np.stack([self.dec[idx] * cfg.M * sim.spec.ts, sim.stats.reason[idx] * failed[idx],
                                      sim.p["handover"][idx].astype(float)], 1))
                sim.restart(idx, self.draws)
                self.shield.reset(idx)
                self.dec[idx] = 0
                self.len[idx] = self._lengths(len(idx))
            self.f = self.feats.update(sim.obs).copy()
            self.priv = privileged(sim, self.feats)
        out["f_last"], out["priv_last"] = self.f.astype(np.float32), self.priv.astype(np.float32)
        out["ends"] = np.concatenate(ends) if ends else np.zeros((0, 3))
        return out


def _worker(conn, cfg: Config, seed: int) -> None:
    ro = Rollout(cfg, seed)
    while True:
        msg = conn.recv()
        if msg[0] == "stop":
            break
        conn.send(ro.run(*msg[1:]))


class Pool:
    """Rollout workers in their own processes (each single-threaded BLAS); workers = 0 runs one Rollout here."""

    def __init__(self, cfg: Config, seed: int):
        self.local = None
        self.conns, self.procs = [], []
        if cfg.workers == 0:
            self.local = Rollout(cfg, seed)
            return
        ctx = mp.get_context("spawn")
        keep = {k: os.environ.get(k) for k in ("OPENBLAS_NUM_THREADS", "OMP_NUM_THREADS", "MKL_NUM_THREADS")}
        for k in keep:
            os.environ[k] = "1"
        try:
            for i in range(cfg.workers):
                a, b = ctx.Pipe()
                p = ctx.Process(target=_worker, args=(b, cfg, seed + 1000 * (i + 1)), daemon=True)
                p.start()
                self.conns.append(a)
                self.procs.append(p)
        finally:
            for k, v in keep.items():
                if v is None:
                    os.environ.pop(k, None)
                else:
                    os.environ[k] = v

    def run(self, actor: MLP, norm: Normaliser, log_std: float, T: int) -> dict:
        args = ([w.astype(np.float64) for w in actor.W], [b.astype(np.float64) for b in actor.b], norm.mean, norm.var,
                float(log_std), T)
        if self.local is not None:
            return self.local.run(*args)
        for c in self.conns:
            c.send(("run", *args))
        parts = [c.recv() for c in self.conns]
        out = {}
        for k in parts[0]:
            axis = 0 if k in ("f_last", "priv_last", "ends") else 1
            out[k] = np.concatenate([p[k] for p in parts], axis=axis)
        return out

    def close(self) -> None:
        for c in self.conns:
            try:
                c.send(("stop",))
            except (BrokenPipeError, OSError):
                pass
        for p in self.procs:
            p.join(timeout=5)


# --- the learner -------------------------------------------------------------------------------------------------------
def gae(r, v, v_last, done, gamma, lam):
    T = r.shape[0]
    adv = np.zeros_like(r)
    last = np.zeros_like(v_last)
    for t in range(T - 1, -1, -1):
        nxt = v[t + 1] if t + 1 < T else v_last
        nd = 1.0 - done[t]
        delta = r[t] + gamma * nxt * nd - v[t]
        last = delta + gamma * lam * nd * last
        adv[t] = last
    return adv


class PPO:
    def __init__(self, cfg: Config):
        self.cfg = cfg
        rng = np.random.default_rng(cfg.seed)
        self.actor = MLP([N_FEAT, *cfg.actor_hidden, 1], rng, out_gain=0.01).astype(np.float32)
        self.critic = MLP([N_FEAT + N_PRIV, *cfg.critic_hidden, 1], rng, out_gain=1.0).astype(np.float32)
        self.log_std = np.array([cfg.log_std0], np.float32)
        self.opt_a = Adam(self.actor.params() + [self.log_std], lr=cfg.lr, max_norm=1.0)
        self.opt_c = Adam(self.critic.params(), lr=cfg.lr_critic, max_norm=1.0)
        self.norm_a = Normaliser(N_FEAT)
        self.norm_c = Normaliser(N_FEAT + N_PRIV)
        self.lr = cfg.lr
        self.rng = rng
        self.ex = ThreadPoolExecutor(2 * cfg.chunks)

    def value(self, f, priv) -> np.ndarray:
        x = self.norm_c(np.concatenate([f, priv], -1).reshape(-1, N_FEAT + N_PRIV)).astype(np.float32)
        out = np.concatenate([self.critic.forward(x[i:i + 65536])[:, 0] for i in range(0, len(x), 65536)])
        return out.reshape(f.shape[:-1])

    # one minibatch's gradients, in chunks on threads (NumPy releases the GIL in BLAS and in its elementwise loops,
    # which run single-threaded and dominate here: 4 chunks make an epoch ~2x faster on the i7-1355U)
    def _actor_grads(self, x, u, lp_old, mu_old, a, n, ls, std_old):
        mu, hs = self.actor.forward(x, keep=True)
        mu = mu[:, 0]
        std = math.exp(ls)
        z = (u - mu) / std
        ratio = np.exp(-0.5 * z * z - ls - 0.5 * LOG2PI - lp_old)
        s1 = ratio * a
        s2 = np.clip(ratio, 1 - self.cfg.clip, 1 + self.cfg.clip) * a
        active = s1 <= s2
        g_lp = -(active * ratio * a) / n
        gW, gb = self.actor.backward(hs, (g_lp * z / std).astype(np.float32)[:, None])
        kl = np.sum(ls - math.log(std_old) + (std_old ** 2 + (mu_old - mu) ** 2) / (2 * std * std) - 0.5)
        return gW, gb, float(np.sum(g_lp * (z * z - 1.0))), float(kl), int((~active).sum())

    def _critic_grads(self, x, ret, n):
        v, hs = self.critic.forward(x, keep=True)
        e = v[:, 0] - ret
        gW, gb = self.critic.backward(hs, (e / n).astype(np.float32)[:, None])
        return gW, gb, float(np.sum(e * e))

    @staticmethod
    def _sum(parts, L):
        return [sum(p[0][i] for p in parts) for i in range(L)] + [sum(p[1][i] for p in parts) for i in range(L)]

    def update(self, d: dict) -> dict:
        c = self.cfg
        T, K = d["r"].shape
        v = self.value(d["f"], d["priv"])
        v_last = self.value(d["f_last"], d["priv_last"])
        r = d["r"] + c.gamma * v * d["timeout"]                 # time-outs: bootstrap (RSL-RL's approximation)
        adv = gae(r, v, v_last, d["done"].astype(np.float32), c.gamma, c.lam)
        ret = adv + v
        N = T * K
        xa = self.norm_a(d["f"].reshape(N, N_FEAT)).astype(np.float32)
        xc = self.norm_c(np.concatenate([d["f"], d["priv"]], -1).reshape(N, -1)).astype(np.float32)
        u, lp_old, mu_old = d["u"].reshape(N), d["logp"].reshape(N), d["mu"].reshape(N)
        adv, ret = adv.reshape(N), ret.reshape(N)
        std_old = math.exp(float(self.log_std[0]))              # the rollout's (log_std changes only in the update)
        kls, vls, clipf = [], [], []
        La, Lc = len(self.actor.W), len(self.critic.W)
        ex, nch = self.ex, self.cfg.chunks
        for _ in range(c.epochs):
            perm = self.rng.permutation(N)
            for i in range(0, N, c.minibatch):
                mb = perm[i:i + c.minibatch]
                n = len(mb)
                a = adv[mb]
                a = (a - a.mean()) / (a.std() + 1e-8)
                ls = float(self.log_std[0])
                cs = np.array_split(np.arange(n), nch)
                fa = [ex.submit(self._actor_grads, xa[mb[j]], u[mb[j]], lp_old[mb[j]], mu_old[mb[j]], a[j], n, ls, std_old)
                      for j in cs]
                fc = [ex.submit(self._critic_grads, xc[mb[j]], ret[mb[j]], n) for j in cs]
                pa = [f.result() for f in fa]
                pc = [f.result() for f in fc]
                kl = sum(p[3] for p in pa) / n
                kls.append(kl)
                clipf.append(sum(p[4] for p in pa) / n)
                vls.append(sum(p[2] for p in pc) / n)
                if kl > 2.0 * c.kl_target:                     # RSL-RL's adaptive learning rate (actor)
                    self.lr = max(1e-5, self.lr / 1.5)
                elif kl < 0.5 * c.kl_target:
                    self.lr = min(1e-2, self.lr * 1.5)
                self.opt_a.lr = self.lr
                g_ls = sum(p[2] for p in pa) - c.ent
                self.opt_a.step(self._sum(pa, La) + [np.array([g_ls], np.float32)])
                self.opt_c.step(self._sum(pc, Lc))
        np.clip(self.log_std, math.log(0.02), math.log(0.5), out=self.log_std)
        # the normalisers learn from this batch for the next rollout (this update used the rollout's statistics)
        self.norm_a.update(d["f"].reshape(N, N_FEAT).astype(float))
        self.norm_c.update(np.concatenate([d["f"], d["priv"]], -1).reshape(N, -1).astype(float))
        ev = 1.0 - float(np.var(ret - v.reshape(N))) / (float(np.var(ret)) + 1e-12)
        return {"kl": float(np.mean(kls)), "v_loss": float(np.mean(vls)), "clip_frac": float(np.mean(clipf)),
                "expl_var": ev, "lr": self.lr, "std": math.exp(float(self.log_std[0]))}

    def policy(self, meta: dict | None = None) -> dict:
        a = MLP.from_dict({"sizes": self.actor.sizes, "W": [w.astype(float).tolist() for w in self.actor.W],
                           "b": [b.astype(float).tolist() for b in self.actor.b]})
        return {"kind": "ppo", "actor": a.to_dict(), "norm": self.norm_a.to_dict(), "M": self.cfg.M, "a_scale": A_SCALE,
                "a_lim": 7.0, "w0": 4.97, "bJ": 0.054, "meta": meta or {}}

    def state(self) -> dict:
        return {"actor": self.actor.to_dict(), "critic": self.critic.to_dict(), "log_std": float(self.log_std[0]),
                "norm_a": self.norm_a.to_dict(), "norm_c": self.norm_c.to_dict(), "lr": self.lr}

    def load_state(self, d: dict) -> None:
        """Continue from state() (the optimisers start afresh; the learning rate adapts within a few iterations)."""
        self.actor = MLP.from_dict(d["actor"]).astype(np.float32)
        self.critic = MLP.from_dict(d["critic"]).astype(np.float32)
        self.log_std = np.array([math.log(self.cfg.std_init) if self.cfg.std_init > 0 else d["log_std"]], np.float32)
        self.norm_a, self.norm_c = Normaliser.from_dict(d["norm_a"]), Normaliser.from_dict(d["norm_c"])
        self.lr = min(float(d["lr"]), self.cfg.lr)
        self.opt_a = Adam(self.actor.params() + [self.log_std], lr=self.lr, max_norm=1.0)
        self.opt_c = Adam(self.critic.params(), lr=self.cfg.lr_critic, max_norm=1.0)


# --- evaluation --------------------------------------------------------------------------------------------------------
def validation_sets(n_ho: int, n_ca: int) -> list:
    return [("hand-over", draw(np.random.default_rng(3001), n_ho, TEST_HANDOVER), 3001),
            ("catch", draw(np.random.default_rng(3002), n_ca, TEST_CATCH), 3002)]


def evaluate(pol: dict, sets: list, t_max: float) -> dict:
    out = {}
    for name, ics, seed in sets:
        r = run(PolicyController(len(ics["th0"]), pol), ics, Spec(), t_max=t_max, seed=seed)
        out[name] = r
    return out


def score(res: dict) -> float:
    return 0.7 * float(res["hand-over"]["survived"].mean()) + 0.3 * float(res["catch"]["survived"].mean())


# --- training ----------------------------------------------------------------------------------------------------------
def train(cfg: Config, out_dir: str) -> None:
    os.makedirs(out_dir, exist_ok=True)
    with open(os.path.join(out_dir, "config.json"), "w", encoding="utf-8") as f:
        json.dump(asdict(cfg), f, indent=1)
    ppo = PPO(cfg)
    if cfg.init:
        from .nn import load
        ppo.load_state(load(cfg.init))
    pool = Pool(cfg, cfg.seed + 17)
    sets = validation_sets(*cfg.eval_n)
    log = open(os.path.join(out_dir, "train.csv"), "w", newline="", encoding="utf-8")
    wr = None
    best = -1.0
    t0 = time.time()
    samples = 0
    try:
        for it in range(1, cfg.iters + 1):
            t1 = time.time()
            d = pool.run(ppo.actor, ppo.norm_a, float(ppo.log_std[0]), cfg.T)
            t2 = time.time()
            st = ppo.update(d)
            t3 = time.time()
            samples += d["r"].size
            ends = d["ends"]
            fails = ends[:, 1] > 0 if len(ends) else np.zeros(0, bool)
            row = {"iter": it, "time_s": round(t3 - t0, 1), "decisions": samples, "sim_hours": round(samples * cfg.M * 0.002 / 3600, 2),
                   "reward": float(d["r"].mean()), "ended": len(ends), "failed": int(fails.sum()),
                   "fail_early": int((fails & (ends[:, 0] < 2.0)).sum()) if len(ends) else 0,
                   "soft_limit": int((ends[:, 1] == 2).sum()) if len(ends) else 0,
                   "rollout_s": round(t2 - t1, 2), "update_s": round(t3 - t2, 2), **{k: round(v, 5) for k, v in st.items()}}
            if cfg.eval_every and (it % cfg.eval_every == 0 or it == cfg.iters):
                meta = {"iter": it, "decisions": samples, "config": asdict(cfg)}
                pol = ppo.policy(meta)
                res = evaluate(pol, sets, cfg.eval_t)
                sc = score(res)
                row["val_ho"] = round(float(res["hand-over"]["survived"].mean()), 4)
                row["val_catch"] = round(float(res["catch"]["survived"].mean()), 4)
                ok = res["hand-over"]["survived"]
                row["val_rms_x_mm"] = round(1e3 * float(np.median(res["hand-over"]["rms_x"][ok])), 1) if ok.any() else None
                row["val_tv"] = round(float(np.median(res["hand-over"]["tv_a"][ok])), 1) if ok.any() else None
                row["val_a28"] = round(float(np.median(res["hand-over"]["a28"][ok])), 4) if ok.any() else None
                save(os.path.join(out_dir, "last.json"), **pol)
                save(os.path.join(out_dir, "state.json"), **ppo.state())
                if sc > best:
                    best = sc
                    pol["meta"]["val"] = {"hand-over": row["val_ho"], "catch": row["val_catch"]}
                    save(os.path.join(out_dir, "best.json"), **pol)
            if wr is None:
                keys = list(row) + [k for k in ("val_ho", "val_catch", "val_rms_x_mm", "val_tv", "val_a28") if k not in row]
                wr = csv.DictWriter(log, fieldnames=keys)
                wr.writeheader()
            wr.writerow(row)
            log.flush()
            msg = (f"it {it:4d} {row['time_s']:7.0f}s  r {row['reward']:.4f}  ended {row['ended']:5d} failed {row['failed']:5d} "
                   f"(<2s {row['fail_early']:4d}, soft {row['soft_limit']:4d})  kl {st['kl']:.4f} lr {st['lr']:.1e} "
                   f"std {st['std']:.3f} ev {st['expl_var']:.3f}  [{row['rollout_s']:.1f}+{row['update_s']:.1f}s]")
            if "val_ho" in row:
                msg += (f"  VAL ho {row['val_ho']:.3f} catch {row['val_catch']:.3f} rms_x {row['val_rms_x_mm']} "
                        f"tv {row['val_tv']} a28 {row['val_a28']}")
            print(msg, flush=True)
    finally:
        pool.close()
        log.close()


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    sub = ap.add_subparsers(dest="cmd", required=True)
    tr = sub.add_parser("train")
    tr.add_argument("--out", required=True)
    tr.add_argument("--init", default="", help="a state.json to continue from")
    for f, v in asdict(Config()).items():
        if isinstance(v, (int, float)) and not isinstance(v, bool):
            tr.add_argument("--" + f, type=type(v), default=v)
    ev = sub.add_parser("eval")
    ev.add_argument("policy")
    ev.add_argument("--t", type=float, default=30.0)
    a = ap.parse_args()
    if a.cmd == "train":
        cfg = Config(**{k: getattr(a, k) for k in asdict(Config()) if hasattr(a, k)})
        train(cfg, a.out)
    else:
        from .nn import load
        pol = load(a.policy)
        res = evaluate(pol, validation_sets(256, 128), a.t)
        for k, r in res.items():
            print(k, f"survived {r['survived'].mean():.3f}")


if __name__ == "__main__":
    main()
