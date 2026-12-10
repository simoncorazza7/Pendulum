"""ENS3 at the Stage 0.9 limits (PC only, simulation; nothing here talks to the Pi). Method: py/neuro/stage09.py.

    .venv/Scripts/python py/neuro09_evolve.py [--inputs 4|5] [--every 1] [--start NET.json] [--gens 500] [--k 16]
                                              [--workers 3] [--seed 1] [--out DIR]

Each generation draws --k fresh engagements from ml.env.TRAIN (70 % swing-up hand-overs, 30 % hand catches, the
reference error, its walk, the slow disturbance, late replies, delays 4-7), runs every network on all of them for 10 s
with common random numbers, and scores
    f = perf - 0.005 neurons - 0.001 synapses - 0.5 max(0, mean|a| - 0.25) - 0.005 max(0, sum|da|/s - 16)
(perf: rig.run's performance per second, 1 = upright and centred for the whole run). --start: a rig4 network (4
inputs, a = 2 u) is rescaled first (stage09.from_rig4); a Stage 0.9 network is used as it is.
Writes <out>/log.csv, elite_<gen>.json every --save-every generations, best.json (of the elites of the last 40 %, the
one that holds most of the validation sets: ml.env seeds 3001 / 3002, --val hand-overs + catches (128 + 64), 20 s,
ties by rms x) and summary.json. The test sets (seeds 1001 / 1002) are left for py/neuro09_eval.py.
"""

from __future__ import annotations

import argparse
import csv
import datetime
import json
import multiprocessing as mp
import os
import pathlib
import sys
import time
from dataclasses import asdict, replace

HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

import numpy as np  # noqa: E402

from ml import env  # noqa: E402
from neuro import ens3  # noqa: E402
from neuro import stage09 as s9  # noqa: E402
from neuro.net import Genome  # noqa: E402


def job(args):
    gd, ics, seed, t_max, every = args
    return s9.rollout([Genome.from_dict(d) for d in gd], ics, seed, t_max, every)


def validate(g: Genome, every: int, t_max: float = 20.0, n_ho: int = 128, n_ca: int = 64) -> dict:
    out = {}
    for name, seed, n, d in (("HO", 3001, n_ho, env.HANDOVER), ("CA", 3002, n_ca, env.CATCH)):
        r = env.run(s9.NetPolicy([g], n, every), env.draw(np.random.default_rng(seed), n, d), t_max=t_max, seed=7)
        out[name] = int(r["survived"].sum())
        out[name + "_rms_x_mm"] = round(1e3 * float(np.median(r["rms_x"][r["survived"]])), 1) if r["survived"].any() else None
        out[name + "_soft"] = int((r["reason"] == 2).sum())
    return out


def pool(workers: int):
    for k in ("OPENBLAS_NUM_THREADS", "OMP_NUM_THREADS", "MKL_NUM_THREADS"):
        os.environ[k] = "1"
    return mp.get_context("spawn").Pool(workers)


def main() -> int:
    sys.stdout.reconfigure(encoding="utf-8")
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--inputs", type=int, choices=[4, 5], default=5)
    ap.add_argument("--every", type=int, default=1, help="samples per network update (1: 500 Hz, 5: 100 Hz)")
    ap.add_argument("--start", default="", help="start from copies of this network (default: empty, as the paper)")
    ap.add_argument("--gens", type=int, default=500)
    ap.add_argument("--pop", type=int, default=50)
    ap.add_argument("--k", type=int, default=16, help="engagements per generation")
    ap.add_argument("--t", type=float, default=10.0, help="s per engagement in training")
    ap.add_argument("--workers", type=int, default=3)
    ap.add_argument("--hc-hard", type=float, default=0.0,
                    help="share of the hand catches drawn from the hard corner (ml.env.Draw.hc_hard; PPO's ppo_c used 0.5)")
    ap.add_argument("--val", type=int, nargs=2, default=(128, 64), help="validation hand-overs and catches (20 s)")
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--save-every", type=int, default=10)
    ap.add_argument("--print-every", type=int, default=10)
    ap.add_argument("--out", default="")
    a = ap.parse_args()

    rng = np.random.default_rng(a.seed)
    prm = ens3.Ens3Params(pop=a.pop)
    costs = s9.Costs()
    start = None
    if a.start:
        g0 = Genome.load(a.start)
        if g0.meta.get("stage09"):
            if g0.n_in != a.inputs:
                raise SystemExit(f"--start has {g0.n_in} inputs, this run {a.inputs}")
        else:
            g0 = s9.from_rig4(g0, a.inputs)
        g0.meta = {}
        start = [g0] * prm.pop
    stamp = datetime.datetime.now().strftime("%Y-%m-%dT%H-%M-%S")
    tag = f"{a.inputs}in-e{a.every}" + ("-seeded" if a.start else "") + f"-s{a.seed}"
    out = pathlib.Path(a.out) if a.out else HERE.parent / "logs" / f"{stamp}_neuro09-{tag}"
    out.mkdir(parents=True, exist_ok=True)
    train = replace(env.TRAIN, hc_hard=a.hc_hard)
    meta = {"inputs": a.inputs, "every": a.every, "gens": a.gens, "pop": a.pop, "k": a.k, "t": a.t, "seed": a.seed,
            "start": a.start or None, "ens3": asdict(prm), "costs": asdict(costs), "draw": f"ml.env.TRAIN, hc_hard {a.hc_hard}", "val": list(a.val)}
    (out / "run.json").write_text(json.dumps(meta, indent=1), encoding="utf-8")
    log = open(out / "log.csv", "w", newline="", encoding="utf-8")
    wr = csv.writer(log)
    wr.writerow(["gen", "n", "f_best", "f_mean", "perf_best", "surv_best", "abs_a_best", "tv_best", "Nn_best", "Ns_best",
                 "sec"])
    elites = []
    t0 = time.time()
    P = pool(a.workers)

    def evaluate(popl, gen):
        ics = env.draw(rng, a.k, train)
        seed = int(rng.integers(2 ** 31))
        n = len(popl)
        parts = np.array_split(np.arange(n), a.workers)
        args = [([popl[i].to_dict() for i in p], ics, seed, a.t, a.every) for p in parts if len(p)]
        res = P.map(job, args)
        r = {k: np.concatenate([x[k] for x in res]) for k in res[0]}
        return s9.fitness(popl, r, costs), r

    def on_generation(gen, popl, fit, r):
        b = int(np.argmax(fit))
        g = popl[b]
        row = [gen, len(popl), f"{fit[b]:.4f}", f"{fit.mean():.4f}", f"{r['perf'][b].mean():.4f}",
               f"{r['survived'][b].mean():.3f}", f"{r['mean_abs_a'][b].mean():.3f}", f"{r['tv_a'][b].mean():.1f}",
               g.n_neurons(), g.n_synapses(), round(time.time() - t0)]
        wr.writerow(row)
        if gen % a.save_every == 0 or gen == a.gens - 1:
            e = g.copy()
            e.meta = {"stage09": True, "gen": gen, "seed": a.seed, "every": a.every, "fitness": float(fit[b])}
            p = out / f"elite_{gen:05d}.json"
            e.save(p)
            elites.append((gen, p))
        if gen % a.print_every == 0 or gen == a.gens - 1:
            log.flush()
            print(f"gen {gen:4d} n {len(popl):3d} f {fit[b]:.3f} (mean {fit.mean():.3f}) surv {r['survived'][b].mean():.2f} "
                  f"|a| {r['mean_abs_a'][b].mean():.2f} tv {r['tv_a'][b].mean():5.1f} N {g.n_neurons()} S {g.n_synapses()} "
                  f"[{time.time() - t0:.0f} s]", flush=True)

    try:
        ens3.evolve(evaluate, a.inputs, "t", prm, a.gens, rng, on_generation, start=start)
    finally:
        log.close()
    cands = [(gen, p) for gen, p in elites if gen >= 0.6 * a.gens] or elites[-5:]
    va = P.map(_val, [(str(p), a.every, *a.val) for _, p in cands])
    P.close()
    scored = []
    for (gen, p), v in zip(cands, va):
        print(f"  validate elite {gen}: {v}", flush=True)
        scored.append(((v["HO"] + v["CA"], -(v["HO_rms_x_mm"] or 1e3)), gen, p, v))
    _, gen, p, v = max(scored, key=lambda s: s[0])
    best = Genome.load(p)
    best.meta.update({"picked_from_gen": gen, "validation": v, "source_run": str(out.relative_to(HERE.parent))
                      if out.is_relative_to(HERE.parent) else str(out)})
    best.save(out / "best.json")
    summary = {"best_gen": gen, "validation": v, "neurons": best.n_neurons(), "synapses": best.n_synapses(),
               "rows": best.rows(), "seconds": round(time.time() - t0)}
    (out / "summary.json").write_text(json.dumps(summary, indent=1), encoding="utf-8")
    print(f"best: elite of gen {gen}, {v}")
    for line in best.rows():
        print("  " + line)
    print(f"-> {out}")
    return 0


def _val(args):
    p, every, n_ho, n_ca = args
    return validate(Genome.load(p), every, n_ho=n_ho, n_ca=n_ca)


if __name__ == "__main__":
    sys.exit(main())
