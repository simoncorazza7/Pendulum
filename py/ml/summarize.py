"""Compact tables from one or more ml/runs/eval_*.json (ml/evaluate.py): survival per controller and condition, paired
exact McNemar tests against the PID with the rig's gains and against the retuned PID with predictor, and the medians
that matter on the rig (angle, cart travel, command activity, the 28 Hz band) over the engagements every controller
held. Files evaluated on the same sets and seeds combine (a later file adds its controllers); a controller found in two
files must have the same results in both, or the files do not pair and nothing is printed.

Usage (from py/):  python -m ml.summarize ml/runs/eval_2026-12-09T22-26-15.json ml/runs/eval_2026-12-09T22-15-44.json
The numbers of docs/ml_controllers.md section 6 come from that call (ml/runs/eval_summary.md).
"""

from __future__ import annotations

import json
import sys

import numpy as np
from scipy.stats import binomtest

NAMES = {"pid": "PID (rig gains)", "pred": "PID + predictor", "pred_rt": "PID + predictor, cart loop retuned",
         "pid_rt": "PID, cart loop retuned", "pid_notch": "PID + 28 Hz notch", "ppo": "PPO", "mppi": "MPPI",
         "dagger": "DAgger", "teacher": "expert (privileged)"}
REFS = ("pid", "pred_rt")                       # the paired tests are against these two


def label(k: str) -> str:
    """pid_rt@1.2 (evaluate.label): the retuned loop with cart_kx 1.2."""
    base, _, kx = k.partition("@")
    return NAMES.get(base, base) + (f", cart_kx {kx}" if kx else "")


def mcnemar(a, b) -> tuple[int, int, float]:
    """(held where b lost, lost where b held, exact two-sided McNemar p) for two survival vectors over the same draws."""
    a, b = np.asarray(a, bool), np.asarray(b, bool)
    n01, n10 = int((a & ~b).sum()), int((~a & b).sum())
    p = binomtest(n01, n01 + n10, 0.5).pvalue if n01 + n10 else 1.0
    return n01, n10, p


def same(r: dict, s: dict) -> bool:
    """One controller's results in two files are the same (the files used the same sets, seeds and code)."""
    return r.keys() == s.keys() and all(
        list(r[q]) == list(s[q]) if q == "reason" else
        np.allclose(np.asarray(r[q], float), np.asarray(s[q], float), equal_nan=True) for q in r)


def load(paths: list[str]) -> tuple[dict, list, dict]:
    res, args, cpu = {}, [], {}
    for path in paths:
        with open(path, encoding="utf-8") as f:
            e = json.load(f)
        args.append(e["args"])
        cpu[path] = e["cpu_s"]            # per file: a controller in two files ran other conditions in each
        for k, v in e["results"].items():
            if k in res and not same(res[k], v):
                raise SystemExit(f"{path}: {k} differs from the earlier file: not the same sets or seeds, the files do not pair")
            res.setdefault(k, v)
    return res, args, cpu


def main(paths: list[str]) -> None:
    res, args, cpu = load(paths)
    keys = [k.split("|") for k in res]
    conds = list(dict.fromkeys(k[0] for k in keys))
    sets = list(dict.fromkeys(k[1] for k in keys))
    found = set(k[2] for k in keys)
    order = {k: i for i, k in enumerate(NAMES)}             # pid_rt@1.2 (evaluate.label) next to pid_rt
    ctrls = sorted(found, key=lambda k: (order.get(k.partition("@")[0], len(order)), k))
    print(f"# {', '.join(paths)}\nargs {args}")
    print("seconds per controller, its jobs' wall time summed (the JSON's cpu_s), per file:")
    for path, s in cpu.items():
        print(f"  {path}: {s}")
    print()
    cols = [(c, s) for c in conds for s in sets if any(f"{c}|{s}|{k}" in res for k in ctrls)]
    head = "| controller | " + " | ".join(f"{c} {s}" for c, s in cols) + " |\n|---|" + "---|" * len(cols)

    print("survival (% held)\n\n" + head)
    for k in ctrls:
        row = [f"{100 * np.mean(res[f'{c}|{s}|{k}']['survived']):.1f}" if f"{c}|{s}|{k}" in res else "" for c, s in cols]
        print(f"| {label(k)} | " + " | ".join(row) + " |")

    for ref in REFS:
        if ref not in found:
            continue
        print(f"\npaired vs {NAMES[ref]}: +held where it lost / -lost where it held (exact McNemar p)\n\n" + head)
        for k in ctrls:
            if k == ref:
                continue
            row = []
            for c, s in cols:
                r, b = res.get(f"{c}|{s}|{k}"), res.get(f"{c}|{s}|{ref}")
                if r is None or b is None:
                    row.append("")
                    continue
                n01, n10, p = mcnemar(r["survived"], b["survived"])
                row.append(f"+{n01}/-{n10} (p {p:.2g})")
            print(f"| {label(k)} | " + " | ".join(row) + " |")

    for c in conds:                             # like for like: only the engagements every controller listed held
        for s in sets:
            ks = [k for k in ctrls if f"{c}|{s}|{k}" in res]
            if not ks:
                continue
            held = np.logical_and.reduce([np.asarray(res[f"{c}|{s}|{k}"]["survived"], bool) for k in ks])
            print(f"\n{c} {s}: medians over the {int(held.sum())} engagements all {len(ks)} held\n")
            print("| controller | rms θ (°) | sd θ meas (°) | rms x (mm) | max abs x (mm) | mean abs a (m/s²) | Σ|Δa|/s "
                  "(m/s² per s) | 28 Hz (m/s² rms) |\n|---|---|---|---|---|---|---|---|")
            if not held.any():
                continue
            for k in ks:
                r = res[f"{c}|{s}|{k}"]
                med = lambda q: float(np.median(np.asarray(r[q], float)[held]))  # noqa: E731
                print(f"| {label(k)} | {med('rms_th_deg'):.3f} | {med('sd_thm_deg'):.3f} | {1e3 * med('rms_x'):.0f} | "
                      f"{1e3 * med('xmax'):.0f} | {med('mean_abs_a'):.2f} | {med('tv_a'):.1f} | {med('a28'):.3f} |")


if __name__ == "__main__":
    if len(sys.argv) < 2:
        raise SystemExit(__doc__)
    sys.stdout.reconfigure(encoding="utf-8")
    main(sys.argv[1:])
