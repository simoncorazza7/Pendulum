"""Checks of the Stage 0.9 networks (py/neuro/stage09.py) and their PC program (py/remote_neuro09.py). PC only, no
network traffic, nothing talks to the Pi.   .venv/Scripts/python py/test_neuro09.py   (./neuro09_remote.sh test)
"""

from __future__ import annotations

import io
import math
import pathlib
import sys
from contextlib import redirect_stderr, redirect_stdout

HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

import numpy as np  # noqa: E402

from ml import env  # noqa: E402
from ml.remote import Adapter  # noqa: E402
from neuro import stage09 as s9  # noqa: E402
from neuro.net import Batch, Genome  # noqa: E402

NETS = HERE / "neuro" / "nets"
RIG4 = NETS / "rig4_budget_seeded.json"
KEPT = sorted(NETS.glob("stage09_*.json"))
PRM = {"ts": 0.002, "a_max": 7.0, "v_max": 0.42, "delay_ticks": 4, "theta_ref": 0.0}
results = []


def check(name: str, ok: bool, detail: str = "") -> None:
    results.append(ok)
    print(f"{'PASS' if ok else 'FAIL'}  {name}  {detail}")


def random_net(n_in: int, rng, hidden: int = 2) -> Genome:
    g = Genome(n_in, "t")
    for _ in range(hidden):
        g.hidden.append(g.new_id())
    for i in g.targets:
        g.bias[i] = float(rng.normal(0, 0.3))
        for j in g.units:
            if rng.random() < 0.6:
                g.w[(i, j)] = float(rng.normal(0, 1.5))
    return g


def obs_stream(rng, K: int, n: int):
    for k in range(n):
        yield env.Obs(rng.normal(0, 0.03, K), rng.normal(0, 0.3, K), rng.normal(0, 0.05, K), rng.normal(0, 0.1, K),
                      np.full(K, k == 0), np.zeros(K), np.full(K, 4), np.full(K, k))


def main() -> int:
    sys.stdout.reconfigure(encoding="utf-8")
    rng = np.random.default_rng(1)

    # 1. the rescaled rig4 network commands the same small-signal acceleration (a = 7 u_new vs 2 u_old)
    g4 = Genome.load(RIG4)
    g7 = s9.from_rig4(g4)
    old, new = Batch([g4]), Batch([g7])
    worst = 0.0
    for _ in range(200):
        x, th, v, om = rng.normal(0, 0.02), rng.normal(0, 0.005), rng.normal(0, 0.05), rng.normal(0, 0.05)
        a_old = old.step(old.reset(1), np.array([x / 0.15, th / s9.TH_SCALE, v / 0.3, om / s9.TH_SCALE]))[0, 0, 4]
        a_new = new.step(new.reset(1), np.array([x / 0.15, th / s9.TH_SCALE, v / 0.42, om / s9.TH_SCALE]))[0, 0, 4]
        worst = max(worst, abs(2 * a_old - 7 * a_new))
    check("from_rig4: 7 x the new pre-activation = 2 x the old one", worst < 1e-12, f"max diff {worst:.1e} m/s^2")
    g75 = s9.from_rig4(g4, 5)
    check("from_rig4 with the integral input: same weights, unit ids shifted, input 4 unconnected",
          g75.n_in == 5 and not any(j == 4 for (_, j) in g75.w) and len(g75.w) == len(g7.w))

    # 2. P networks x K engagements in one NetPolicy = each network alone, for both update rates and input counts
    for n_in, every in ((4, 1), (5, 1), (5, 5)):
        gs = [random_net(n_in, rng) for _ in range(3)]
        K = 6
        joint = s9.NetPolicy(gs, K, every)
        alone = [s9.NetPolicy([g], K, every) for g in gs]
        d = 0.0
        for o in obs_stream(np.random.default_rng(2), K, 300):
            big = env.Obs(*(np.tile(f, 3) for f in (o.theta, o.omega, o.x, o.v, o.fresh, o.i0, o.delay, o.k)))
            a = joint.act(big).reshape(3, K)
            for p in range(3):
                d = max(d, float(np.abs(a[p] - alone[p].act(o)).max()))
        check(f"NetPolicy batch = networks alone ({n_in} inputs, every {every})", d == 0.0, f"max diff {d:.1e}")

    # 3. common random numbers: copies of one network on a tiled draw score the same, engagement for engagement
    ics = env.draw(np.random.default_rng(5), 8, env.TRAIN)
    r = s9.rollout([g7, g7, g7], ics, 11, 3.0, 1)
    same = all(np.array_equal(r[k][0], r[k][p]) for k in ("perf", "t", "tv_a") for p in (1, 2))
    check("rollout: every network meets the same disturbance, walk and late replies", same,
          f"perf {np.round(r['perf'][0], 3)}")

    # 4. the PC program's path (Adapter, K = 1) answers exactly what the vectorised policy answers in the simulator
    for g in [g7] + [Genome.load(p) for p in KEPT]:
        every = int(g.meta.get("every", 1))
        ics1 = env.take(env.draw(np.random.default_rng(9), 1, env.HANDOVER), [0])
        sim = env.RigSim(ics1, t_max=3.0, seed=3)
        vec = s9.NetPolicy([g], 1, every)
        ad = Adapter(PRM, s9.NetPolicy([g], 1, every), "test")
        d, n = 0.0, 0
        while sim.alive.any():
            o = sim.obs
            a = vec.act(o)
            b = ad.step(float(o.theta[0]), float(o.omega[0]), float(o.x[0]), float(o.v[0]))
            d = max(d, abs(float(a[0]) - b))
            n += 1
            sim.tick(a)
        check(f"Adapter (the PC program's path) = simulation, {g.meta.get('from', '') or 'kept net'} {g.n_in} inputs",
              d == 0.0 and n > 100, f"{n} samples, max diff {d:.1e}")

    # 5. the program refuses PARAMS the network was not evolved for, and a 2 m/s^2 network
    for bad, why in (({"a_max": 2.0}, "a_max 2"), ({"v_max": 0.3}, "v_max 0.3"), ({"ts": 0.001}, "ts 1 ms"),
                     ({"delay_ticks": 9}, "delay 9")):
        try:
            with redirect_stdout(io.StringIO()):
                Adapter(dict(PRM, **bad), s9.NetPolicy([g7], 1), "test")
            ok = False
        except SystemExit:
            ok = True
        check(f"refuses the Pi's {why}", ok)
    import remote_neuro09 as rn
    argv = sys.argv
    sys.argv = ["remote_neuro09.py", "--net", str(RIG4)]
    try:
        err = io.StringIO()
        with redirect_stderr(err), redirect_stdout(io.StringIO()):
            code = rn.main()
    finally:
        sys.argv = argv
    check("remote_neuro09 refuses a 2 m/s^2 rig4 network", code == 2 and "Stage 0.9" in err.getvalue())

    # 6. every kept network: loads, and holds its own short closed-loop sample (validation-like draws, not the test sets)
    check("py/neuro/nets: at least one Stage 0.9 network kept", len(KEPT) > 0, ", ".join(p.name for p in KEPT))
    for p in KEPT:
        g = Genome.load(p)
        every = int(g.meta.get("every", 1))
        ok_meta = bool(g.meta.get("stage09")) and g.n_in in (4, 5)
        ho = env.draw(np.random.default_rng(77), 40, env.HANDOVER)
        rr = env.run(s9.NetPolicy([g], 40, every), ho, t_max=10.0, seed=1)
        held = int(rr["survived"].sum())
        check(f"{p.name}: Stage 0.9 meta, holds >= 38 of 40 hand-overs for 10 s", ok_meta and held >= 38,
              f"{held} / 40, rms x {1e3 * np.median(rr['rms_x'][rr['survived']]):.0f} mm")

    # 7. the PC program over UDP against a fake Pi (py/test_ml.py's loopback harness): every reply equals the in-process
    #    controller on the same samples, ml.json written; a Pi at a_max 2 is refused before any command is computed
    import remote_ctrl as rc
    import test_ml as tm
    net = KEPT[0] if KEPT else None
    if net is not None:
        g = Genome.load(net)
        for n in (4, 7):
            out = tm.fake_pi("remote_neuro09.py", ["--net", str(net)], n=n, ticks=400)
            if "error" in out or not out["replies"]:
                check(f"remote_neuro09 over UDP (N={n}): loopback session ran", False,
                      out.get("error", "") + " | " + out["text"][-400:])
                continue
            d = tm.replay(out, lambda: s9.NetPolicy([g], 1, int(g.meta.get("every", 1))), tm.pi_params(delay_ticks=n))
            flags = all(fl == rc.REPLY_PARAMS_OK | rc.REPLY_COMPUTED for fl in out["flags"])
            ml = out["ml"] or {}
            check(f"remote_neuro09 over UDP (N={n}): every reply = the in-process controller; ml.json written",
                  d < 1e-12 and flags and out["rc"] == 0 and ml.get("controller") == "neuro09",
                  f"{len(out['replies'])} replies, max diff {d:.1e}, PC {ml.get('pc_us_per_sample', {}).get('p50_us')} us/sample")
        out = tm.fake_pi("remote_neuro09.py", ["--net", str(net)], n=4, ticks=50, prm_kw={"a_max": 2.0}, timeout=3.0)
        check("remote_neuro09 over UDP: refuses a Pi with a_max 2 m/s^2 (no command computed)",
              out["rc"] != 0 and "not running it" in out["text"].lower()
              and not any(fl & rc.REPLY_COMPUTED for fl in out["flags"]), f"exit {out['rc']}")

    n_ok = sum(results)
    print(f"\n{n_ok} / {len(results)} passed" + ("" if n_ok == len(results) else "  -- FAILURES"))
    return 0 if n_ok == len(results) else 1


if __name__ == "__main__":
    sys.exit(main())
