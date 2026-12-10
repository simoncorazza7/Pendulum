"""Algorithm 3: imitation learning by DAgger: a privileged MPPI expert distilled into a fast network.

The expert (mppi.MppiTeacher) could never run on the rig: it plans from the simulator's TRUE state, plant parameters
and disturbance, with 512 rollouts every 10 ms (slower than real time here). The student is a small network on the
same 19 features as the PPO actor (features.Features, without the previous-output feature) that answers every sample
(M = 1) in ~20 us; on the PC it deploys through policy.PolicyController (py/remote_dagger.py), and it is small enough
to port to the Pi later.

DAgger (Ross, Gordon & Bagnell 2011): iteration 0 lets the expert drive and records (features, expert command); from
then on the student drives (the expert only in a share beta = 0.5^i of the engagements, half of the rest with a little
noise on the command), the expert labels the states the STUDENT visits, the data are aggregated and the student is
refit. Plain behaviour cloning only sees the expert's own states and fails where the student drifts away from them;
DAgger collects exactly those states. The PC's compute goes into the expert: workers on all cores, each planning for
its engagements.

Usage (from py/):  python -m ml.dagger train --out ml/runs/dagger_a [--iters 8 --workers 6]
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

from .env import TRAIN, RigSim, Spec, draw
from .features import N_FEAT, Features
from .mppi import TEACHER, MppiTeacher
from .nn import MLP, Adam, Normaliser, save
from .ppo import evaluate, make_mlp, score, validation_sets
from .shield import Shield

A_SCALE = 7.0                                    # m/s^2 per unit of the student's output


@dataclass
class Config:
    workers: int = 6
    K: int = 48                  # engagements per worker per iteration
    t_ep: float = 10.0           # s per engagement
    iters: int = 8
    beta0: float = 1.0           # share of expert-driven engagements at iteration 0 (halves every iteration)
    every: int = 2               # record one tick in `every`
    noise: float = 0.3           # m/s^2 on the executed command in half the student-driven engagements
    hidden: tuple = (128, 128)
    steps: int = 2500            # gradient steps per iteration (on the aggregate)
    minibatch: int = 4096
    lr: float = 1e-3
    teacher_S: int = 512
    teacher_H: int = 30
    eval_n: tuple = (256, 128)
    eval_t: float = 20.0
    seed: int = 0


def collect(args) -> dict:
    """One worker's engagements of one DAgger iteration: (features, expert label) of the states visited."""
    cfg, it, wid, W, b, mean, var, beta = args
    rng = np.random.default_rng([cfg.seed, it, wid])
    K = cfg.K
    sim = RigSim(draw(rng, K, TRAIN), Spec(), t_max=cfg.t_ep, seed=int(rng.integers(1 << 30)))
    feats = Features(K, u_prev=False)
    teacher = MppiTeacher(sim, replace(TEACHER, S=cfg.teacher_S, H=cfg.teacher_H, seed=int(rng.integers(1 << 30))))
    student = make_mlp(W, b) if W is not None else None
    sd = np.sqrt(var + 1e-8) if W is not None else None
    shield = Shield(K)
    by_teacher = rng.random(K) < beta
    noisy = ~by_teacher & (rng.random(K) < 0.5)
    hist = np.zeros((teacher.nmax, K))
    X, Y = [], []
    phase = int(rng.integers(cfg.every))
    for t in range(int(round(cfg.t_ep / sim.spec.ts))):
        obs = sim.obs
        f = feats.update(obs)
        teacher.act(obs, hist)
        raw = teacher.raw.copy()
        if student is not None:
            us = np.clip(student.forward(np.clip((f - mean) / sd, -10, 10))[:, 0], -1.0, 1.0)
            cmd = np.where(by_teacher, raw, A_SCALE * us + noisy * cfg.noise * rng.standard_normal(K))
        else:
            cmd = raw
        reply = shield.apply(cmd, obs.v)
        feats.push(reply)
        hist = np.roll(hist, 1, 0)
        hist[0] = reply
        if t % cfg.every == phase:
            al = sim.alive
            X.append(f[al].astype(np.float32))
            Y.append(np.clip(raw[al] / A_SCALE, -1.0, 1.0).astype(np.float32))
        sim.tick(reply)
        if not sim.alive.any():
            break
    st = sim.summary()
    return {"X": np.concatenate(X), "Y": np.concatenate(Y), "surv_teacher": st["survived"][by_teacher].tolist(),
            "surv_student": st["survived"][~by_teacher].tolist()}


class Student:
    def __init__(self, cfg: Config):
        self.cfg = cfg
        self.rng = np.random.default_rng(cfg.seed + 1)
        self.net = MLP([N_FEAT, *cfg.hidden, 1], self.rng, out_gain=0.1).astype(np.float32)
        self.opt = Adam(self.net.params(), lr=cfg.lr, max_norm=1.0)
        self.norm = Normaliser(N_FEAT)
        self.ex = ThreadPoolExecutor(4)

    def _grads(self, x, y, n):
        out, hs = self.net.forward(x, keep=True)
        e = out[:, 0] - y
        gW, gb = self.net.backward(hs, (e / n).astype(np.float32)[:, None])
        return gW, gb, float(np.sum(e * e))

    def fit(self, X: np.ndarray, Y: np.ndarray) -> float:
        """cfg.steps Adam steps on minibatches drawn from the aggregate (the normaliser refit on all of it first)."""
        c = self.cfg
        self.norm = Normaliser(N_FEAT)
        self.norm.update(X.astype(float))
        Z = self.norm(X).astype(np.float32)
        L = len(self.net.W)
        losses = []
        for s in range(c.steps):
            self.opt.lr = c.lr * (0.1 + 0.9 * (1 - s / c.steps))
            mb = self.rng.integers(0, len(Z), c.minibatch)
            parts = list(self.ex.map(lambda j: self._grads(Z[mb[j]], Y[mb[j]], len(mb)),
                                     np.array_split(np.arange(len(mb)), 4)))
            g = [sum(p[0][i] for p in parts) for i in range(L)] + [sum(p[1][i] for p in parts) for i in range(L)]
            self.opt.step(g)
            losses.append(sum(p[2] for p in parts) / len(mb))
        return float(np.mean(losses[-100:]))

    def policy(self, meta: dict) -> dict:
        a = {"sizes": self.net.sizes, "W": [w.astype(float).tolist() for w in self.net.W],
             "b": [b.astype(float).tolist() for b in self.net.b]}
        return {"kind": "dagger", "actor": a, "norm": self.norm.to_dict(), "M": 1, "a_scale": A_SCALE, "a_lim": 7.0,
                "w0": 4.97, "bJ": 0.054, "u_prev": False, "meta": meta}


def train(cfg: Config, out_dir: str) -> None:
    os.makedirs(out_dir, exist_ok=True)
    with open(os.path.join(out_dir, "config.json"), "w", encoding="utf-8") as f:
        json.dump(asdict(cfg), f, indent=1)
    keep = {k: os.environ.get(k) for k in ("OPENBLAS_NUM_THREADS", "OMP_NUM_THREADS", "MKL_NUM_THREADS")}
    for k in keep:
        os.environ[k] = "1"
    try:
        pool = mp.get_context("spawn").Pool(cfg.workers)
    finally:
        for k, v in keep.items():
            if v is None:
                os.environ.pop(k, None)
            else:
                os.environ[k] = v
    st = Student(cfg)
    sets = validation_sets(*cfg.eval_n)
    Xs, Ys = [], []
    best = -1.0
    log = open(os.path.join(out_dir, "train.csv"), "w", newline="", encoding="utf-8")
    wr = None
    t0 = time.time()
    try:
        for it in range(cfg.iters):
            beta = cfg.beta0 * 0.5 ** it
            W = [w.astype(float) for w in st.net.W] if it else None
            b = [x.astype(float) for x in st.net.b] if it else None
            t1 = time.time()
            res = pool.map(collect, [(cfg, it, w, W, b, st.norm.mean, st.norm.var, beta) for w in range(cfg.workers)])
            t2 = time.time()
            Xs += [r["X"] for r in res]
            Ys += [r["Y"] for r in res]
            X, Y = np.concatenate(Xs), np.concatenate(Ys)
            loss = st.fit(X, Y)
            t3 = time.time()
            s_t = sum((r["surv_teacher"] for r in res), [])
            s_s = sum((r["surv_student"] for r in res), [])
            pol = st.policy({"iter": it, "samples": int(len(X)), "config": asdict(cfg)})
            ev = evaluate(pol, sets, cfg.eval_t)
            sc = score(ev)
            row = {"iter": it, "time_s": round(t3 - t0), "beta": beta, "samples": int(len(X)), "loss": round(loss, 6),
                   "rmse_m_s2": round(A_SCALE * math.sqrt(loss), 3),
                   "expert_survival": round(float(np.mean(s_t)), 3) if s_t else None,
                   "student_survival": round(float(np.mean(s_s)), 3) if s_s else None,
                   "val_ho": round(float(ev["hand-over"]["survived"].mean()), 4),
                   "val_catch": round(float(ev["catch"]["survived"].mean()), 4),
                   "collect_s": round(t2 - t1), "fit_s": round(t3 - t2)}
            save(os.path.join(out_dir, "last.json"), **pol)
            if sc > best:
                best = sc
                pol["meta"]["val"] = {"hand-over": row["val_ho"], "catch": row["val_catch"]}
                save(os.path.join(out_dir, "best.json"), **pol)
            if wr is None:
                wr = csv.DictWriter(log, fieldnames=list(row))
                wr.writeheader()
            wr.writerow(row)
            log.flush()
            print(" ".join(f"{k} {v}" for k, v in row.items()), flush=True)
    finally:
        pool.close()
        pool.join()
        log.close()


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    sub = ap.add_subparsers(dest="cmd", required=True)
    tr = sub.add_parser("train")
    tr.add_argument("--out", required=True)
    for f, v in asdict(Config()).items():
        if isinstance(v, (int, float)) and not isinstance(v, bool):
            tr.add_argument("--" + f, type=type(v), default=v)
    a = ap.parse_args()
    cfg = Config(**{k: getattr(a, k) for k in asdict(Config()) if hasattr(a, k)})
    train(cfg, a.out)


if __name__ == "__main__":
    main()
