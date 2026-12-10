"""Stage 0.9 networks (py/neuro/stage09.py) on the test sets and stress tests of docs/ml_controllers.md section 6, paired
with the controllers already evaluated there (PC only, simulation).

    .venv/Scripts/python py/neuro09_eval.py NET.json [NET2.json ...] [--workers 8] [--stress] [--t 30]

The engagements AND the random streams are those of ml.evaluate (the same draws, chunks of 50, the same seed per
chunk), so every row pairs engagement for engagement with py/ml/runs/eval_*.json: the table shows, for each network,
+held where the other lost / -lost where the other held, against the rig's PID (cart_kx 0.6), the PID at today's
config (cart_kx 2.5, remote_ctrl.py) and the best PID (predictor, cart_kx 1.6). The other controllers' rows are read
from those files. Writes py/ml/runs/eval_neuro09_<time>.json.
"""

from __future__ import annotations

import argparse
import json
import multiprocessing as mp
import os
import pathlib
import sys
import time

HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

import numpy as np  # noqa: E402

from ml import evaluate as ev  # noqa: E402
from ml.env import TABLE_HEAD, TEST_CATCH, TEST_HANDOVER, Spec, draw, run, table_row  # noqa: E402
from neuro import stage09 as s9  # noqa: E402
from neuro.net import Genome  # noqa: E402

RUNS = HERE / "ml" / "runs"
OTHERS = {  # controller -> file holding its results (all conditions)
    "pid": "eval_2026-12-09T22-26-15.json", "pid_rt@2.5": "eval_2026-12-10T10-26-45.json",
    "pred_rt": "eval_2026-12-09T22-26-15.json", "ppo": "eval_2026-12-09T22-26-15.json",
    "mppi": "eval_2026-12-09T22-26-15.json", "dagger": "eval_2026-12-09T22-26-15.json"}
LABEL = {"pid": "PID, rig gains 12-08 (kx 0.6)", "pid_rt@2.5": "PID, config now (kx 2.5)",
         "pred_rt": "PID + predictor, kx 1.6", "ppo": "PPO", "mppi": "MPPI", "dagger": "DAgger"}


def job(args):
    cond, name, path, set_name, ics, spec, t_max, seed = args
    g = Genome.load(path)
    every = int(g.meta.get("every", 1))
    r = run(s9.NetPolicy([g], len(ics["th0"]), every), ics, spec, t_max=t_max, seed=seed)
    return cond, name, set_name, seed, r


def load_others() -> dict:
    out = {}
    for c, f in OTHERS.items():
        p = RUNS / f
        if not p.exists():
            continue
        d = json.loads(p.read_text())["results"]
        for k, v in d.items():
            cond, set_name, ctrl = k.split("|")
            if ctrl == c:
                r = {kk: np.asarray(vv, float) for kk, vv in v.items()}
                r["survived"] = r["survived"] > 0.5
                out[(cond, set_name, c)] = r
    return out


def main() -> int:
    if hasattr(sys.stdout, "reconfigure"):
        sys.stdout.reconfigure(encoding="utf-8")
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("nets", nargs="+")
    ap.add_argument("--workers", type=int, default=8)
    ap.add_argument("--t", type=float, default=30.0)
    ap.add_argument("--stress", action="store_true")
    a = ap.parse_args()
    nets = {pathlib.Path(p).parent.name + "/" + pathlib.Path(p).stem: str(pathlib.Path(p).resolve()) for p in a.nets}
    conds = {"nominal": (Spec(), [("hand-overs", draw(np.random.default_rng(1001), 500, TEST_HANDOVER), 1001),
                                  ("catches", draw(np.random.default_rng(1002), 300, TEST_CATCH), 1002)])}
    if a.stress:
        conds.update(ev.stress_sets(200, 100))
    jobs = [(cond, name, path, set_name, part, spec, a.t, s)
            for cond, (spec, sets) in conds.items() for set_name, ics, seed in sets
            for part, s in ev.chunks(ics, seed) for name, path in nets.items()]
    for k in ("OPENBLAS_NUM_THREADS", "OMP_NUM_THREADS", "MKL_NUM_THREADS"):
        os.environ[k] = "1"
    t0 = time.time()
    res: dict = {}
    with mp.get_context("spawn").Pool(a.workers) as pool:
        for cond, name, set_name, seed, r in pool.imap_unordered(job, jobs):
            res.setdefault((cond, set_name, name), []).append((seed, r))
    merged = {k: ev.merge(v) for k, v in res.items()}
    others = load_others()
    out = {"nets": nets, "args": vars(a), "results": {f"{c}|{s}|{n}": {k: np.round(np.asarray(r[k], float), 6).tolist()
                                                                       for k in ev.KEEP} for (c, s, n), r in merged.items()}}
    path = RUNS / time.strftime("eval_neuro09_%Y-%m-%dT%H-%M-%S.json")
    path.write_text(json.dumps(out))
    for cond in conds:
        for set_name in ("hand-overs", "catches"):
            print(f"\n### {cond}, {set_name} ({a.t:g} s)\n")
            print(TABLE_HEAD.replace("| controller |", "| controller | vs rig PID | vs PID kx 2.5 | vs best PID |")
                  .replace("|---|", "|---|---|---|---|", 1))
            rows = [(LABEL[c], others[(cond, set_name, c)]) for c in OTHERS if (cond, set_name, c) in others]
            rows += [(n, merged[(cond, set_name, n)]) for n in nets]
            for lab, r in rows:
                vs = [ev.paired(r, others[(cond, set_name, b)]) if (cond, set_name, b) in others and lab != LABEL[b]
                      else "" for b in ("pid", "pid_rt@2.5", "pred_rt")]
                row = table_row(lab, r)
                print(row.replace(f"| {lab} |", f"| {lab} | " + " | ".join(vs) + " |", 1))
    print(f"\n[{time.time() - t0:.0f} s] wrote {path}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
