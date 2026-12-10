"""The comparison: the rig's remote PID, the PID with the delay predictor and the three learned controllers on the same
simulated engagements (ml/env.py), plus stress tests outside what the learned controllers were trained or tuned on.

Test sets (fixed draws, never used in training or for choosing a policy; validation used seeds 3001 / 3002):
  hand-overs  env.TEST_HANDOVER, seed 1001: swing-up hand-overs as the rig's gate passes them
  catches     env.TEST_CATCH, seed 1002: hand catches within 3.5 deg / 0.4 rad/s
30 s each (the swing-up's balance_max on the rig). Every controller meets the same engagements AND the same random
streams (late replies, reference walk, disturbance), so the differences are paired: the table lists, for each
controller, the engagements it held that the PID lost and the other way round (+held / -lost), against the rig's PID
and against the PID with predictor and the cart loop retuned for the Stage 0.9 limits (baselines.RETUNED).

Stress tests (200 hand-overs + 100 catches each, seeds 1101.., the same for every controller):
  lag +2 ms       an actuation lag of 2.5 ms in place of 0.5 ms that no controller knows of (the actuator runs of
                  2026-12-08 allow ~0.75-2.5 ms; ml/model.py)
  delay 7         every engagement at remote.delay_ticks 7 (training: 4 mostly, 5-7 at 10 % each)
  disturbance     the slow disturbance at 0.18-0.25 rad/s^2 std (training: up to 0.2; test sets 0.06-0.14)
  plant +-5 %     w0 4.72-5.22 rad/s and the acceleration coupling 0.92-1.08 (training: 4.85-5.10, 0.96-1.04)

--teacher adds the privileged expert DAgger imitates (dagger.Config's 512 rollouts x 0.3 s, 2 iterations; the nominal
test sets only: it is ~50x slower than a network).

Usage (from py/):  python -m ml.evaluate [--workers 6] [--n 500 300] [--t 30] [--stress] [--only pid,ppo] [--teacher]
Writes the tables to stdout and every engagement's result to ml/runs/eval_<time>.json.
"""

from __future__ import annotations

import argparse
import json
import multiprocessing as mp
import os
import pathlib
import sys
import time
from dataclasses import replace

import numpy as np

from .env import TABLE_HEAD, TEST, TEST_CATCH, TEST_HANDOVER, RigSim, Spec, draw, run, table_row, take

HERE = pathlib.Path(__file__).resolve().parent
POL = HERE / "policies"
NAMES = {"pid": "PID (remote_ctrl)", "pred": "PID + predictor (remote_pred)", "pid_notch": "PID + 28 Hz notch",
         "pid_rt": "PID, cart loop retuned", "pred_rt": "PID + predictor, cart loop retuned",
         "ppo": "PPO policy", "mppi": "MPPI, learned model", "dagger": "DAgger student", "mppi_cfg": "MPPI, config model",
         "teacher": "MPPI expert (privileged, sim only)"}
COST = {"teacher": 60.0, "mppi": 12.0, "mppi_cfg": 12.0, "ppo": 1.0, "dagger": 1.0, "pid": 0.5, "pred": 0.6,
        "pid_notch": 0.5, "pid_rt": 0.5, "pred_rt": 0.6}
CHUNK = 50                                     # engagements per job
KEEP = ("survived", "t", "reason", "rms_th_deg", "rms_x", "xmax", "mean_abs_a", "tv_a", "a28", "sd_thm_deg", "delay")


def stress_sets(n_ho: int, n_ca: int) -> dict:
    """name -> (spec, [(set name, draw, seed)])."""
    dl7 = replace(TEST, delay=((7, 1.0),))
    dist = replace(TEST, dist=(0.18, 0.25))
    plant = replace(TEST, w0=(4.72, 5.22), kappa=(0.92, 1.08))
    out = {}
    for j, (name, d, spec) in enumerate((("lag +2 ms", TEST, Spec(extra_lag=0.002)), ("delay 7", dl7, Spec()),
                                         ("disturbance", dist, Spec()), ("plant +-5 %", plant, Spec()))):
        s = 1101 + 10 * j
        out[name] = (spec, [("hand-overs", draw(np.random.default_rng(s), n_ho, replace(d, p_handover=1.0)), s),
                            ("catches", draw(np.random.default_rng(s + 1), n_ca, replace(d, p_handover=0.0)), s + 1)])
    return out


def label(name: str) -> str:
    """A controller's name in the tables. pid_rt@1.2 / pred_rt@1.2: the retuned loop with cart_kx 1.2 in place of
    baselines.RETUNED's (cart_kv and the rest as RETUNED)."""
    base, _, kx = name.partition("@")
    return NAMES[base] + (f", cart_kx {kx}" if kx else "")


def make(name: str, K: int):
    from .baselines import RETUNED, RIG_PRM, PidController
    from .mppi import Model, MppiConfig, MppiController
    from .policy import PolicyController
    name, _, kx = name.partition("@")
    rt = dict(RETUNED, cart_kx=float(kx)) if kx else RETUNED
    if name == "pid":
        return PidController(K)
    if name == "pred":
        return PidController(K, predict=True)
    if name == "pid_notch":
        return PidController(K, notch=True)
    if name == "pid_rt":
        return PidController(K, dict(RIG_PRM, **rt))
    if name == "pred_rt":
        return PidController(K, dict(RIG_PRM, **rt), predict=True)
    if name == "ppo":
        return PolicyController(K, str(POL / "ppo.json"))
    if name == "dagger":
        return PolicyController(K, str(POL / "dagger.json"))
    if name == "mppi":
        return MppiController(K, Model.load(str(POL / "model.json")), MppiConfig())
    if name == "mppi_cfg":
        return MppiController(K, Model(), MppiConfig())
    raise ValueError(name)


def run_teacher(ics: dict, spec: Spec, t_max: float, seed: int) -> dict:
    """The expert as DAgger used it (dagger.Config's teacher_S / teacher_H), driving alone."""
    from .dagger import Config as DaggerConfig
    from .mppi import TEACHER, MppiTeacher
    dc = DaggerConfig()
    sim = RigSim(ics, spec, t_max=t_max, seed=seed)
    te = MppiTeacher(sim, replace(TEACHER, S=dc.teacher_S, H=dc.teacher_H, seed=seed))
    for _ in range(int(round(t_max / spec.ts))):
        sim.tick(te.act(sim.obs))
        if not sim.alive.any():
            break
    return sim.summary()


def job(args) -> tuple:
    cond, ctrl, set_name, ics, spec, t_max, seed = args
    t = time.time()
    K = len(ics["th0"])
    r = run_teacher(ics, spec, t_max, seed) if ctrl == "teacher" else run(make(ctrl, K), ics, spec, t_max=t_max, seed=seed)
    return cond, ctrl, set_name, seed, r, time.time() - t


def chunks(ics: dict, seed: int) -> list:
    K = len(ics["th0"])
    return [(take(ics, np.arange(i, min(i + CHUNK, K))), seed * 1000 + i // CHUNK) for i in range(0, K, CHUNK)]


def merge(parts: list) -> dict:
    parts = sorted(parts, key=lambda p: p[0])
    return {k: np.concatenate([p[1][k] for p in parts]) for k in parts[0][1]}


def paired(a: dict, b: dict) -> str:
    """Engagements held by a and lost by b / lost by a and held by b."""
    sa, sb = a["survived"], b["survived"]
    return f"+{int((sa & ~sb).sum())} / -{int((~sa & sb).sum())}"


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--workers", type=int, default=6)
    ap.add_argument("--n", type=int, nargs=2, default=(500, 300), help="hand-overs and catches in the test sets")
    ap.add_argument("--t", type=float, default=30.0, help="s per engagement")
    ap.add_argument("--stress", action="store_true", help="also the stress tests")
    ap.add_argument("--stress-n", type=int, nargs=2, default=(200, 100))
    ap.add_argument("--only", default="pid,pred,pred_rt,ppo,mppi,dagger",
                    help="controllers (pid, pred, pid_notch, pid_rt, pred_rt, ppo, mppi, dagger, mppi_cfg; "
                         "pid_rt@KX, pred_rt@KX: the retuned loop with cart_kx KX)")
    ap.add_argument("--teacher", action="store_true", help="also the privileged MPPI expert (slow)")
    ap.add_argument("--no-nominal", action="store_true", help="only the stress tests")
    a = ap.parse_args()
    ctrls = [c for c in a.only.split(",") if c]
    for c in ctrls:
        base, _, kx = c.partition("@")
        if base not in NAMES or base == "teacher" or (kx and base not in ("pid_rt", "pred_rt")):
            raise SystemExit(f"unknown controller {c!r}")
        try:
            if kx and not 0.0 < float(kx) < 10.0:
                raise ValueError
        except ValueError:
            raise SystemExit(f"{c!r}: cart_kx after @ must be a number in (0, 10) 1/s^2") from None
    for c, f in (("ppo", "ppo.json"), ("dagger", "dagger.json"), ("mppi", "model.json")):
        if c in ctrls and not (POL / f).exists():
            raise SystemExit(f"{POL / f} missing (train it first: docs/ml_controllers.md)")
    if a.teacher:
        ctrls.append("teacher")
    conds = {}
    if not a.no_nominal:
        conds["nominal"] = (Spec(), [("hand-overs", draw(np.random.default_rng(1001), a.n[0], TEST_HANDOVER), 1001),
                                     ("catches", draw(np.random.default_rng(1002), a.n[1], TEST_CATCH), 1002)])
    if a.stress:
        conds.update(stress_sets(*a.stress_n))
    jobs = []
    for cond, (spec, sets) in conds.items():
        for set_name, ics, seed in sets:
            for part, s in chunks(ics, seed):
                for c in ctrls:
                    if c != "teacher" or cond == "nominal":
                        jobs.append((cond, c, set_name, part, spec, a.t, s))
    jobs.sort(key=lambda j: -COST[j[1].partition("@")[0]])      # the slow ones first
    print(f"{len(jobs)} jobs on {a.workers} processes: {', '.join(label(c) for c in ctrls)}; "
          f"{', '.join(conds)}", flush=True)
    keep = {k: os.environ.get(k) for k in ("OPENBLAS_NUM_THREADS", "OMP_NUM_THREADS", "MKL_NUM_THREADS")}
    for k in keep:
        os.environ[k] = "1"
    try:
        pool = mp.get_context("spawn").Pool(a.workers)
    finally:
        for k, v in keep.items():
            if v is None:
                os.environ.pop(k, None)
            else:
                os.environ[k] = v
    t0 = time.time()
    res: dict = {}
    secs: dict = {}
    try:
        for i, (cond, c, set_name, seed, r, dt) in enumerate(pool.imap_unordered(job, jobs)):
            res.setdefault((cond, set_name, c), []).append((seed, r))
            secs[c] = secs.get(c, 0.0) + dt
            if (i + 1) % max(1, len(jobs) // 20) == 0:
                print(f"  {i + 1}/{len(jobs)} jobs  [{time.time() - t0:.0f} s]", flush=True)
    finally:
        pool.close()
        pool.join()
    merged = {k: merge(v) for k, v in res.items()}
    out = {"args": vars(a), "cpu_s": {c: round(s) for c, s in secs.items()},
           "results": {f"{cond}|{set_name}|{c}": {k: np.round(np.asarray(r[k], float), 6).tolist() for k in KEEP}
                       for (cond, set_name, c), r in merged.items()}}
    path = HERE / "runs" / time.strftime("eval_%Y-%m-%dT%H-%M-%S.json")
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(out))                # first: the results are kept whatever the printing does
    if hasattr(sys.stdout, "reconfigure"):
        sys.stdout.reconfigure(errors="replace")    # a cp1252 console prints the table's θ as '?' instead of failing
    for cond, (spec, sets) in conds.items():
        print(f"\n### {cond}" + (f" (extra actuation lag {spec.extra_lag * 1e3:g} ms)" if spec.extra_lag else ""))
        for set_name, ics, _ in sets:
            print(f"\n{set_name} ({len(ics['th0'])}, {a.t:g} s)\n")
            print(TABLE_HEAD.replace("| controller |", "| controller | vs PID | vs retuned |")
                  .replace("|---|", "|---|---|---|", 1))
            base = merged.get((cond, set_name, "pid"))
            best = merged.get((cond, set_name, "pred_rt"))
            for c in ctrls:
                if (cond, set_name, c) not in merged:
                    continue
                r = merged[(cond, set_name, c)]
                row = table_row(label(c), r)
                vs = paired(r, base) if base is not None and c != "pid" else ""
                vs2 = paired(r, best) if best is not None and c != "pred_rt" else ""
                print(row.replace(f"| {label(c)} |", f"| {label(c)} | {vs} | {vs2} |", 1))
    print("\nseconds per controller, its jobs' wall time summed (all conditions):", out["cpu_s"])
    print(f"wrote {path}")


if __name__ == "__main__":
    main()
